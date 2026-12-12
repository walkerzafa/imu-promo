"""Lay the narration out on the film's timeline.

    python lay_narration.py        -> narration.wav (44.1 kHz stereo)

The takes are already synthesised in .narr/ (one file per line, named <scene>_<index>.wav)
and the times they belong at are in narration.json, which timeline.py built from the
measured durations. This places each take at its time and writes one stereo track.

The takes are mono and are spread slightly across the stereo field, so the voice does not
sit dead centre and the music keeps the middle.
"""
import json
import os
import wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SR = 44100


def main():
    meta = json.load(open(os.path.join(HERE, 'narration.json'), encoding='utf-8'))
    tmp = os.path.join(HERE, '.narr')
    total = meta['total']
    N = int((total + 2.0) * SR)
    track = np.zeros((2, N), np.float32)

    missing = 0
    for L in meta['lines']:
        p = os.path.join(tmp, f"{L['key']}_{L['idx']}.wav")
        if not os.path.exists(p):
            print(f"  missing take: {os.path.basename(p)}")
            missing += 1
            continue
        with wave.open(p, 'rb') as w:
            n = w.getnframes()
            ch = w.getnchannels()
            data = np.frombuffer(w.readframes(n), '<i2').astype(np.float32) / 32768
            if ch > 1:
                data = data.reshape(-1, ch).T
            else:
                data = data[None, :]                     # a mono take: one row
        i = int(L['t'] * SR)
        if i >= N:
            missing += 1
            continue
        d = data[0][:max(0, N - i)]
        # a little width: the middle is left for the music
        track[0, i:i + len(d)] += d * .62
        track[1, i:i + len(d)] += d * .38
    if missing:
        raise SystemExit(f'{missing} takes are missing or late — run narrate.py first')

    peak = np.max(np.abs(track)) + 1e-9
    if peak > .97:
        track *= .97 / peak
    out = os.path.join(HERE, 'narration.wav')
    with wave.open(out, 'wb') as w:
        w.setnchannels(2); w.setsampwidth(2); w.setframerate(SR)
        w.writeframes((np.clip(track.T, -1, 1) * 32767).astype('<i2').tobytes())
    print(f'wrote {out}  ({track.shape[1] / SR:.1f}s)  peak {np.max(np.abs(track)):.3f}')
    print(f'{len(meta["lines"])} lines laid out')


if __name__ == '__main__':
    main()
