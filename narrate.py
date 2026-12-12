"""Synthesize the narration: one take per line, measured, cached.

    python narrate.py            -> .narr/<scene>_<line>.wav and .narr/durs.json

The takes are measured, not estimated: the duration of each one is read back from the
waveform, so the timeline that timeline.py builds afterwards is the speech that will
actually be heard. Takes are cached by (scene, line, voice, speed), so a re-run after a
script change only synthesizes the lines that changed.

The voice runs on this machine (see tts_engine.py); nothing is sent anywhere.
"""
import json
import os
import sys
import time
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
for _p in (os.path.join(HERE, '.pylibs'), os.path.join(os.path.dirname(HERE), '.pylibs')):   # numpy/scipy of the dsh runtime
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import numpy as np  # noqa: E402

from tts_engine import DEFAULT_SPEED, DEFAULT_VOICE, Voice  # noqa: E402

SR = 44100
CACHE = os.path.join(HERE, '.narr')


def read_wav(path):
    with wave.open(path, 'rb') as w:
        n = w.getnframes()
        x = np.frombuffer(w.readframes(n), dtype='<i2').astype(np.float32) / 32768
        if w.getnchannels() > 1:
            x = x.reshape(-1, w.getnchannels()).mean(axis=1)
        return x, w.getframerate()


def write_wav(path, x, sr):
    with wave.open(path, 'wb') as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr)
        w.writeframes((np.clip(x, -1, 1) * 32767).astype('<i2').tobytes())


def main():
    script = json.load(open(os.path.join(HERE, 'script.json'), encoding='utf-8'))
    voice_name = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_VOICE
    speed = float(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_SPEED
    os.makedirs(CACHE, exist_ok=True)
    v = Voice(voice_name)
    print(f'voice: {v.name}  ({v.sr} Hz)   speed: {speed}', flush=True)

    durs, t0, made = {}, time.time(), 0
    total_chars = 0
    for sc in script['scenes']:
        key = sc['id']
        durs[key] = []
        for li, ln in enumerate(sc['lines']):
            tag = f'{key}_{li}'
            path = os.path.join(CACHE, tag + '.wav')
            if os.path.exists(path) and os.path.getsize(path) > 1024:
                x, sr = read_wav(path)
            else:
                t1 = time.time()
                x = v.synthesize(ln['zh'], speed)
                if len(x) == 0:
                    raise SystemExit(f'no audio for {tag}')
                write_wav(path, x, v.sr)
                made += 1
                print(f'  {tag:14s} {len(x) / v.sr:5.2f}s  {time.time() - t1:5.1f}s  {ln["zh"][:34]}', flush=True)
            # a short silence at the end so the line does not run into the next one
            pad = np.zeros(int(0.12 * SR), np.float32)
            write_wav(path, np.concatenate([x, pad]), SR)
            durs[key].append(round(len(x) / v.sr, 3))
            total_chars += sum(1 for ch in ln['zh'] if ch.strip() and ch not in '，。：；、？！,.;:?!')

    json.dump(durs, open(os.path.join(CACHE, 'durs.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    n = sum(len(v) for v in durs.values())
    speech = sum(sum(v) for v in durs.values())
    print(f'\n{n} lines, {speech:.1f} s of speech, {total_chars / speech:.2f} characters a second')
    print(f'{made} takes synthesized, {n - made} from the cache, in {time.time() - t0:.0f}s')
    print('wrote .narr/durs.json')


if __name__ == '__main__':
    main()
