"""Voice backends used by eval.py. Every backend exposes:

    sr                      sample rate
    name                    candidate id
    synthesize(text, speed) -> np.float32 mono in [-1, 1]; speed > 1 is faster

All backends load the *deterministic* model variants produced by fix_seed.py
(`<stem>.det.onnx`) when present, so that the same text gives bit-identical audio.
"""
import os

from common import FANCHEN_DIR, KOKORO_DIR, LIDAR_MODELS, setup_paths

KOKORO_ZH = {  # sid -> name for the Chinese speakers of kokoro-multi-lang-v1_1 (docs: k2-fsa.github.io/sherpa/onnx/tts/all/Chinese-English/kokoro-multi-lang-v1_1.html)
    **{i: f"zf_{n:03d}" for i, n in zip(range(3, 58), [1, 2, 3, 4, 5, 6, 7, 8, 17, 18, 19, 21, 22, 23, 24, 26, 27, 28, 32, 36, 38, 39, 40, 42, 43, 44, 46, 47, 48, 49, 51, 59, 60, 67, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79, 83, 84, 85, 86, 87, 88, 90, 92, 93, 94, 99])},
    **{i: f"zm_{n:03d}" for i, n in zip(range(58, 103), [9, 10, 11, 12, 13, 14, 15, 16, 20, 25, 29, 30, 31, 33, 34, 35, 37, 41, 45, 50, 52, 53, 54, 55, 56, 57, 58, 61, 62, 63, 64, 65, 66, 68, 69, 80, 81, 82, 89, 91, 95, 96, 97, 98, 100])},
}
assert len(KOKORO_ZH) == 100


def _pick(d, stem, ext=".onnx"):
    det = os.path.join(d, stem + ".det" + ext)
    return det if os.path.exists(det) else os.path.join(d, stem + ext)


class _Sherpa:
    def __init__(self, threads):
        setup_paths()
        import sherpa_onnx
        self.C = sherpa_onnx
        self.threads = threads


class KokoroVoice(_Sherpa):
    def __init__(self, sid, threads=10, d=KOKORO_DIR):
        super().__init__(threads)
        C = self.C
        model = _pick(d, "model")
        cfg = C.OfflineTtsConfig(
            model=C.OfflineTtsModelConfig(
                kokoro=C.OfflineTtsKokoroModelConfig(
                    model=model,
                    voices=os.path.join(d, "voices.bin"),
                    tokens=os.path.join(d, "tokens.txt"),
                    lexicon=os.path.join(d, "lexicon-zh.txt") + "," + os.path.join(d, "lexicon-us-en.txt"),
                    data_dir=os.path.join(d, "espeak-ng-data"),
                    dict_dir=os.path.join(d, "dict"),
                    length_scale=1.0,
                ),
                num_threads=threads,
            ),
            rule_fsts=",".join(os.path.join(d, f) for f in ("date-zh.fst", "number-zh.fst", "phone-zh.fst")),
            max_num_sentences=1,
        )
        self.tts = C.OfflineTts(config=cfg)
        self.sr = int(self.tts.sample_rate)
        self.sid = int(sid)
        self.model_file = model

    @property
    def name(self):
        return f"kokoro-{KOKORO_ZH.get(self.sid, f'sid{self.sid}')}"

    def synthesize(self, text, speed=1.0):
        import numpy as np
        a = self.tts.generate(text, sid=self.sid, speed=float(speed))
        return np.asarray(a.samples, np.float32)


class FanchenVoice(_Sherpa):
    def __init__(self, sid, threads=10, d=FANCHEN_DIR):
        super().__init__(threads)
        C = self.C
        model = _pick(d, "vits-zh-hf-fanchen-C")
        cfg = C.OfflineTtsConfig(
            model=C.OfflineTtsModelConfig(
                vits=C.OfflineTtsVitsModelConfig(
                    model=model,
                    lexicon=os.path.join(d, "lexicon.txt"),
                    tokens=os.path.join(d, "tokens.txt"),
                    dict_dir=os.path.join(d, "dict"),
                    noise_scale=0.667,
                    noise_scale_w=0.8,
                    length_scale=1.0,
                ),
                num_threads=threads,
            ),
            rule_fsts=",".join(os.path.join(d, f) for f in ("date.fst", "number.fst", "phone.fst")),
            max_num_sentences=1,
        )
        self.tts = C.OfflineTts(config=cfg)
        self.sr = int(self.tts.sample_rate)
        self.sid = int(sid)
        self.model_file = model

    @property
    def name(self):
        return f"fanchenC-{self.sid:03d}"

    def synthesize(self, text, speed=1.0):
        import numpy as np
        a = self.tts.generate(text, sid=self.sid, speed=float(speed))
        return np.asarray(a.samples, np.float32)


class PiperVoice:
    """Baseline: the previous production voice (lidar-promo/tts_piper.py, zh_CN-xiao_ya-medium)."""

    def __init__(self, name="zh_CN-xiao_ya-medium", threads=4):
        setup_paths(piper=True)
        import importlib.util
        import onnxruntime as ort
        spec = importlib.util.spec_from_file_location("tts_piper", os.path.join(os.path.dirname(LIDAR_MODELS), "tts_piper.py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        self.mod = mod
        self.v = mod.PiperVoice(model_dir=LIDAR_MODELS, name=name)
        self.sr = int(mod.SR)
        self.voice_name = name
        # swap in the deterministic graph if fix_seed.py produced one next to our own models
        det = os.path.join(os.path.dirname(LIDAR_MODELS), "..", "planner-promo", "tts", "models", "piper", name + ".det.onnx")
        det = os.path.normpath(det)
        if os.path.exists(det):
            so = ort.SessionOptions()
            so.inter_op_num_threads = threads
            self.v.sess = ort.InferenceSession(det, so, providers=["CPUExecutionProvider"])
            self.v.inputs = [i.name for i in self.v.sess.get_inputs()]
            self.model_file = det
        else:
            self.model_file = self.v.model

    @property
    def name(self):
        return "piper-xiao_ya"

    def synthesize(self, text, speed=1.0):
        mod = self.mod
        ph = mod.text_to_phonemes(text)
        audio = self.v.synthesize(ph, speed=1.0 / max(speed, 0.1))  # piper: larger length_scale = slower
        return audio.astype("float32")


def load_voice(voice_id, threads=10):
    """voice_id: 'kokoro:<name|sid>' | 'fanchenC:<sid>' | 'piper'."""
    kind, _, rest = voice_id.partition(":")
    if kind == "kokoro":
        sid = int(rest) if rest.isdigit() else next(k for k, v in KOKORO_ZH.items() if v == rest)
        return KokoroVoice(sid, threads)
    if kind == "fanchenC":
        return FanchenVoice(int(rest), threads)
    if kind == "piper":
        return PiperVoice()
    raise ValueError(voice_id)
