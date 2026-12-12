"""The narrator of the film: a neural Chinese voice that runs on this machine and nowhere else.

    from tts_engine import Voice
    v = Voice()
    x = v.synthesize("搜索找路，优化成形，滚动时域应对意外。")     # float32 mono, -1..1, at v.sr

Why this voice
--------------
The film's previous narrator was a system text-to-speech engine: flat pitch, no phrasing.
This one is Kokoro (a 82-million-parameter model, Apache-2.0) through sherpa-onnx, on the
CPU, through ONNX Runtime. No sentence ever leaves the machine: there is no network call
anywhere in this file.

Which speaker
-------------
The model ships 100 Mandarin speakers. They were not chosen by ear (nobody here can listen)
but by measurement, in tts/eval.py: every speaker reads the same sentence, an independent
speech-recognition model transcribes it, and the transcription is compared with the text
syllable by syllable (so that homophones, which are the recogniser's problem and not the
speaker's, do not count as errors). The shortlist is then scored for audio quality (DNSMOS),
pitch stability and pace. The result of that search is DEFAULT_VOICE below.

Determinism
-----------
The model is loaded in a modified graph (model.det.onnx, produced by tts/fix_seed.py) in
which the random noise input is replaced by a fixed one, so the same text always gives the
same waveform and a re-render of the film re-creates the same narration.

Changing the voice
------------------
Set DEFAULT_VOICE to any 'kokoro:<name>' from the table in tts/engines.py (zf_001.. are
female, zm_009.. are male), or pass a name to Voice(...).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TTS_DIR = os.path.join(HERE, 'tts')
for _p in (TTS_DIR, os.path.join(TTS_DIR, 'libs'), os.path.join(os.path.dirname(HERE), '.pylibs')):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

# Model: https://github.com/k2-fsa/sherpa-onnx/releases/download/tts-models/kokoro-multi-lang-v1_1.tar.bz2
# (Kokoro, hexgrad/Kokoro-82M-v1.1-zh, Apache-2.0; runtime sherpa-onnx 2.0.3, Apache-2.0)
DEFAULT_VOICE = 'kokoro:zf_040'
DEFAULT_SPEED = 1.0


class Voice:
    """One speaker. synthesize() is pure: same text, same samples."""

    def __init__(self, voice: str = DEFAULT_VOICE, threads: int = 0):
        from engines import load_voice
        if not threads:
            threads = max(1, min(12, (os.cpu_count() or 4) // 2))
        self._v = load_voice(voice, threads)
        self.sr = int(self._v.sr)
        self.name = self._v.name

    def synthesize(self, text: str, speed: float = DEFAULT_SPEED):
        """float32 mono in [-1, 1]. speed > 1 speaks faster."""
        return self._v.synthesize(text, float(speed))


def write_wav(path, x, sr):
    import numpy as np
    import wave
    x = np.clip(np.asarray(x, np.float32), -1, 1)
    with wave.open(path, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(sr))
        w.writeframes((x * 32767).astype('<i2').tobytes())


if __name__ == '__main__':
    import time
    t0 = time.time()
    v = Voice()
    print(f'{v.name}: ready in {time.time() - t0:.1f} s, sample rate {v.sr}')
    out = []
    for line in ('惯性测量单元。', '陀螺仪测转动，加速度计测比力，剩下的交给滤波器。'):
        t0 = time.time()
        x = v.synthesize(line)
        print(f'  {len(x) / v.sr:.2f} s of speech in {time.time() - t0:.2f} s   {line}')
        out.append(x)
        out.append(__import__('numpy').zeros(int(0.3 * v.sr), 'float32'))
    os.makedirs(os.path.join(HERE, 'voice_samples'), exist_ok=True)
    path = os.path.join(HERE, 'voice_samples', '_engine_demo.wav')
    write_wav(path, __import__('numpy').concatenate(out), v.sr)
    print('wrote', os.path.relpath(path, HERE))
