"""Shared building blocks for the voice evaluation (no side effects on import).

Everything here is measurement code: it does not decide anything, it only turns
audio into numbers so that eval.py can apply the selection rules.
"""
import json
import os
import re
import sys
import wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))            # imu-promo/tts
PROMO = os.path.dirname(HERE)                                 # imu-promo
WORKSPACE = os.path.dirname(PROMO)                            # default-workspace
LIBS = os.path.join(HERE, "libs")
# The models are several gigabytes and are shared by the films of this workspace: this
# project's own tts/models if it has one, otherwise the copy the planner film downloaded.
MODELS = os.path.join(HERE, "models")
if not os.path.isdir(os.path.join(MODELS, "kokoro-multi-lang-v1_1")):
    for other in ("planner-promo", "lidar-promo"):
        cand = os.path.join(WORKSPACE, other, "tts", "models")
        if os.path.isdir(os.path.join(cand, "kokoro-multi-lang-v1_1")):
            MODELS = cand
            break
PYLIBS = os.path.join(WORKSPACE, ".pylibs")                   # numpy/scipy of the dsh runtime
LIDAR_TTSLIBS = os.path.join(WORKSPACE, "lidar-promo", ".ttslibs")  # piper baseline deps (read-only)
LIDAR_MODELS = os.path.join(WORKSPACE, "lidar-promo", "tts-models")
SCRIPT = os.path.join(PROMO, "script.json")

ASR_DIR = os.path.join(MODELS, "sherpa-onnx-paraformer-zh-small-2024-03-09")
DNSMOS_PATH = os.path.join(MODELS, "sig_bak_ovr.onnx")
KOKORO_DIR = os.path.join(MODELS, "kokoro-multi-lang-v1_1")
FANCHEN_DIR = os.path.join(MODELS, "vits-zh-hf-fanchen-C")


def setup_paths(piper=False):
    """Make numpy/scipy, sherpa-onnx (and optionally the piper baseline) importable."""
    for p in (PYLIBS, LIBS, LIDAR_TTSLIBS if piper else None):
        if p and os.path.isdir(p) and p not in sys.path:
            sys.path.insert(0, p)


# --------------------------------------------------------------------------- text
CJK = r"\u4e00-\u9fff"


def normalize(s: str) -> str:
    """Lower-case, drop punctuation/whitespace; keep CJK, ascii letters and digits."""
    return re.sub(rf"[^0-9a-z{CJK}]", "", s.lower())


def has_latin(s: str) -> bool:
    return re.search(r"[A-Za-z]", s) is not None


def n_chars(s: str) -> int:
    return len(normalize(s))


def levenshtein(a: str, b: str) -> int:
    if a == b:
        return 0
    if not a:
        return len(b)
    if not b:
        return len(a)
    prev = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        cur = [i]
        for j, cb in enumerate(b, 1):
            cur.append(min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + (ca != cb)))
        prev = cur
    return prev[-1]


def cer(ref: str, hyp: str) -> float:
    r, h = normalize(ref), normalize(hyp)
    if not r:
        return 0.0
    return levenshtein(r, h) / len(r)


def load_script():
    with open(SCRIPT, encoding="utf-8") as f:
        return json.load(f)


def all_lines():
    """[(scene_id, idx_in_scene, zh, en)] in script order."""
    out = []
    for sc in load_script()["scenes"]:
        for i, ln in enumerate(sc["lines"]):
            out.append((sc["id"], i, ln["zh"], ln["en"]))
    return out


HARD_WORDS = ("七百二十倍", "九维")


def is_hard(zh: str) -> bool:
    return has_latin(zh) or any(w in zh for w in HARD_WORDS)


def eval_set():
    """First two lines of every scene (20) plus every 'hard' line, de-duplicated, in script order."""
    lines = all_lines()
    first_two = set()
    for sc in load_script()["scenes"]:
        for i in range(min(2, len(sc["lines"]))):
            first_two.add((sc["id"], i))
    out = []
    for sid, i, zh, en in lines:
        if (sid, i) in first_two or is_hard(zh):
            out.append({"scene": sid, "idx": i, "zh": zh, "en": en,
                        "first_two": (sid, i) in first_two, "has_latin": has_latin(zh)})
    return out


# --------------------------------------------------------------------------- audio
def write_wav(path, x, sr):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    x = np.asarray(x, np.float32)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(sr))
        w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())


def read_wav(path):
    with wave.open(path, "rb") as w:
        sr = w.getframerate()
        x = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(np.float32) / 32767
    if w.getnchannels() > 1:
        x = x.reshape(-1, w.getnchannels()).mean(1)
    return x, sr


def resample(x, sr_in, sr_out):
    """Polyphase resampling with gcd reduction (scipy)."""
    x = np.asarray(x, np.float32)
    if sr_in == sr_out:
        return x
    from scipy.signal import resample_poly
    from math import gcd
    g = gcd(int(sr_in), int(sr_out))
    return resample_poly(x, int(sr_out) // g, int(sr_in) // g).astype(np.float32)


def trim(x, sr, rel_thresh=0.01, margin_ms=20):
    """Speech bounds: first/last sample above rel_thresh*peak, plus a small margin."""
    x = np.asarray(x, np.float32)
    if len(x) == 0:
        return x
    peak = float(np.abs(x).max())
    if peak < 1e-6:
        return x[:0]
    idx = np.flatnonzero(np.abs(x) > rel_thresh * peak)
    m = int(sr * margin_ms / 1000)
    a = max(0, idx[0] - m)
    b = min(len(x), idx[-1] + m)
    return x[a:b]


def f0_stats(x, sr, fmin=60.0, fmax=500.0, frame_ms=40.0, hop_ms=10.0, voicing=0.5):
    """Autocorrelation pitch tracker. Returns dict with f0 mean (Hz) and mean/std of
    MIDI note numbers (semitones, A4=69) over voiced frames only, plus voiced fraction.
    Octave errors are suppressed by preferring the shortest lag whose peak is within
    15% of the strongest peak.
    """
    x = np.asarray(x, np.float32)
    frame = int(sr * frame_ms / 1000)
    hop = int(sr * hop_ms / 1000)
    if len(x) < frame:
        return {"f0_mean_hz": float("nan"), "semitone_mean": float("nan"), "semitone_std": float("nan"), "voiced_frac": 0.0, "n_voiced": 0}
    n = 1 + (len(x) - frame) // hop
    win = np.hanning(frame).astype(np.float32)
    nfft = 1 << int(np.ceil(np.log2(2 * frame)))
    lag_min = max(2, int(sr / fmax))
    lag_max = min(frame - 1, int(sr / fmin))
    f0 = np.full(n, np.nan)
    rms = np.zeros(n)
    for i in range(n):
        seg = x[i * hop:i * hop + frame]
        rms[i] = float(np.sqrt(np.mean(seg * seg)))
        if rms[i] < 1e-6:
            continue
        seg = (seg - seg.mean()) * win
        spec = np.fft.rfft(seg, nfft)
        ac = np.fft.irfft(np.abs(spec) ** 2)[:frame]
        if ac[0] <= 1e-12:
            continue
        ac = ac / ac[0]
        w = ac[lag_min:lag_max + 1]
        # local maxima
        peaks = np.flatnonzero((w[1:-1] > w[:-2]) & (w[1:-1] >= w[2:])) + 1
        if len(peaks) == 0:
            continue
        vals = w[peaks]
        best = vals.max()
        if best < voicing:
            continue
        cand = peaks[vals >= 0.85 * best]
        lag = lag_min + int(cand.min())
        if 1 <= lag < frame - 1:
            a, b, c = ac[lag - 1], ac[lag], ac[lag + 1]
            den = a - 2 * b + c
            if abs(den) > 1e-9:
                lag = lag + 0.5 * (a - c) / den
        f0[i] = sr / lag
    voiced = (~np.isnan(f0)) & (rms > 0.1 * np.percentile(rms, 95))
    nv = int(voiced.sum())
    if nv == 0:
        return {"f0_mean_hz": float("nan"), "semitone_mean": float("nan"), "semitone_std": float("nan"), "voiced_frac": 0.0, "n_voiced": 0}
    fv = f0[voiced]
    midi = 69.0 + 12.0 * np.log2(fv / 440.0)
    return {"f0_mean_hz": round(float(fv.mean()), 1), "semitone_mean": round(float(midi.mean()), 2),
            "semitone_std": round(float(midi.std()), 2), "voiced_frac": round(nv / n, 3), "n_voiced": nv}


# --------------------------------------------------------------------------- DNSMOS
class DNSMOS:
    """Microsoft DNSMOS (sig_bak_ovr.onnx): 16 kHz, fixed 9.01 s windows, outputs [SIG, BAK, OVRL].
    Longer audio is split into consecutive windows and averaged; shorter audio is zero-padded."""

    def __init__(self, path=DNSMOS_PATH, seg_seconds=9.01, sr=16000):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.inter_op_num_threads = 1
        so.intra_op_num_threads = 2
        self.sess = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
        self.in_name = self.sess.get_inputs()[0].name
        self.seg = int(round(seg_seconds * sr))
        self.sr = sr

    def score(self, x, sr):
        x16 = resample(x, sr, self.sr)
        if len(x16) == 0:
            return {"SIG": float("nan"), "BAK": float("nan"), "OVRL": float("nan"), "n_segments": 0}
        nseg = max(1, int(np.ceil(len(x16) / self.seg)))
        pad = nseg * self.seg - len(x16)
        if pad:
            x16 = np.concatenate([x16, np.zeros(pad, np.float32)])
        batch = x16.reshape(nseg, self.seg).astype(np.float32)
        out = self.sess.run(None, {self.in_name: batch})[0]  # (nseg, 3)
        sig, bak, ovr = out.mean(0)
        return {"SIG": round(float(sig), 3), "BAK": round(float(bak), 3), "OVRL": round(float(ovr), 3), "n_segments": int(nseg)}


# --------------------------------------------------------------------------- ASR
class ASR:
    """Independent recogniser for the round-trip check: sherpa-onnx paraformer-zh-small (int8)."""

    def __init__(self, d=ASR_DIR, threads=4):
        setup_paths()
        import sherpa_onnx
        model = os.path.join(d, "model.int8.onnx")
        if not os.path.exists(model):
            model = os.path.join(d, "model.onnx")
        self.rec = sherpa_onnx.OfflineRecognizer.from_paraformer(
            paraformer=model, tokens=os.path.join(d, "tokens.txt"),
            num_threads=threads, sample_rate=16000, feature_dim=80)

    def transcribe(self, x, sr):
        x16 = resample(x, sr, 16000).astype(np.float32)
        s = self.rec.create_stream()
        s.accept_waveform(16000, x16)
        self.rec.decode_stream(s)
        return s.result.text
