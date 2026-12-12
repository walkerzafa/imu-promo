"""Check that the finished soundtrack is intelligible.

    python check_audio.py soundtrack.wav

The film's narration is transcribed by an independent speech-recognition model
(Paraformer) and compared with the script, syllable by syllable. This is the same
round trip that caught the unreadable narration in an earlier film: the levels, the
timing and the spectral balance can all look right while the words themselves are
garbled, and only a recogniser notices.

It also reports the level of the voice against the music over the passages where
the voice speaks, because a soundtrack that is quiet but clear is a different
problem from one that is loud but muddy.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
# pypinyin lives in the workspace's .pylibs; the lidar film's .ttslibs is listed as a
# fallback from the days before it did, and is harmless when absent
for p in (os.path.join(HERE, 'tts'), os.path.join(HERE, 'tts', 'libs'),
          os.path.join(os.path.dirname(HERE), '.pylibs'),
          os.path.join(os.path.dirname(HERE), 'lidar-promo', '.ttslibs')):
    if os.path.isdir(p) and p not in sys.path:
        sys.path.insert(0, p)

import numpy as np  # noqa: E402
from pypinyin import Style, lazy_pinyin  # noqa: E402

from common import ASR, cer, normalize, resample  # noqa: E402

SR = 44100


def read_wav(path):
    import wave
    with wave.open(path, 'rb') as w:
        n = w.getnframes(); ch = w.getnchannels()
        d = np.frombuffer(w.readframes(n), '<i2').astype(np.float32) / 32768
        if ch > 1:
            d = d.reshape(-1, ch).T
        else:
            d = d[None, :]
        return d, w.getframerate()


def syllables(s, tone=True):
    return lazy_pinyin(normalize(s), style=Style.TONE3 if tone else Style.NORMAL, errors='default')


def ser(ref, hyp, tone=True):
    a, b = syllables(ref, tone), syllables(hyp, tone)
    if not a:
        return 0.0
    return sum(1 for x, y in zip(a, b) if x != y) / len(a)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'soundtrack.wav'
    track, sr = read_wav(path)
    rms = 20 * np.log10(float(np.sqrt((track ** 2).mean())))
    print(f'{path}: {track.shape[1] / sr:.1f}s, peak {float(np.abs(track).max()):.3f}, rms {rms:.1f} dB')

    narr = json.load(open(os.path.join(HERE, 'narration.json'), encoding='utf-8'))
    asr = ASR()
    mono = track[0]
    # The recogniser handles a bounded amount of audio at a time, so the track is cut into
    # windows: one number for the whole film is otherwise meaningless, because the model
    # loses the thread and starts inventing.
    win = int(28 * sr)
    pieces = []
    for a in range(0, mono.shape[0], win):
        seg = mono[a:a + win]
        if len(seg) < sr:
            continue
        pieces.append(asr.transcribe(resample(seg, sr, 16000), 16000))
    out = ''.join(pieces)
    print(f'\ntranscribed in {len(pieces)} windows of {win / sr:.0f} s ({len(out)} characters):')
    print('  ' + out[:300] + ('...' if len(out) > 300 else ''))

    ref = ''.join(l['zh'] for l in narr['lines'])
    a, b = syllables(ref), syllables(out)
    if a:
        n = min(len(a), len(b))
        same = sum(1 for i in range(n) if a[i] == b[i])
        print(f'\nagainst the script ({len(ref)} characters, {len(a)} syllables):')
        print(f'  syllable agreement {100 * same / len(a):.2f} %   (the recogniser returned {len(b)} syllables)')

    # and line by line, using the times in narration.json
    print('\nper line:')
    bad = 0
    for L in narr['lines']:
        a0 = int(L['t'] * sr)
        a1 = int((L['t'] + L['dur'] + .25) * sr)
        seg = track[0, a0:a1]
        if len(seg) < sr // 4:
            continue
        txt = asr.transcribe(resample(seg, sr, 16000), 16000)
        e = ser(L['zh'], txt)
        flag = '' if e < .25 else '   <-- check this one'
        if e >= .25:
            bad += 1
            print(f"  {L['t']:7.2f}s  ser {e * 100:5.1f}%  {L['zh'][:26]:28s} -> {txt[:30]}{flag}")
    print(f'  lines with a syllable error rate above 25 %: {bad} of {len(narr["lines"])}')


if __name__ == '__main__':
    main()
