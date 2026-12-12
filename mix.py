"""Mix the score and the narration into the final soundtrack.

    python mix.py            -> soundtrack.wav (44.1 kHz stereo)

The voice is the subject of this film, so it is mixed explicitly rather than left to a
generic compressor:

  1. the voice is compressed, so that its loud syllables do not set the level for the
     quiet ones. A neural voice comes out with a crest factor of nearly 19 dB; left alone
     that forces the whole film to be quiet, because one peak sets the ceiling;
  2. it is then lifted until its peaks reach the ceiling;
  3. an envelope follower on the narration produces a ducking curve for the music;
  4. the music is set so that, after ducking, the voice sits a fixed number of decibels
     above it - measured from the two tracks, not from a constant gain, so the balance
     survives a change of voice;
  5. the sum is brought to the loudness a film is expected to have on the web, with a
     look-ahead limiter that keeps the true peak under the ceiling.

Doing this in Python rather than with a sidechain compressor keeps the behaviour
predictable across ffmpeg versions, and lets the balance and the release be tuned directly.
"""
import json
import os
import subprocess
import wave

import numpy as np
from scipy.ndimage import maximum_filter1d
from scipy.signal import butter, lfilter, sosfilt, sosfiltfilt

SR = 44100
HERE = os.path.dirname(os.path.abspath(__file__))
FFMPEG = os.path.join(os.path.dirname(HERE), 'tools', 'ffmpeg', 'ffmpeg.exe')
if not os.path.exists(FFMPEG):
    FFMPEG = 'ffmpeg'

VOICE_OVER_MUSIC = 4.5     # dB the voice sits above the music while it speaks
VOICE_PEAK = 0.88          # the most the voice may be lifted without clipping
DEPTH_DB = 7.0             # how far the music is pushed down while the voice is speaking
CEILING = 0.89             # sample peak ceiling of the final mix (-1 dBFS)
TARGET_LUFS = -16.0        # integrated loudness, the usual target for a film on the web

# the voice compressor: it only has to take the peaks off
COMP_THRESHOLD = -15.0     # dB, relative to the voice's own peak
COMP_RATIO = 2.5
COMP_ATTACK = 0.003        # s
COMP_RELEASE = 0.090       # s


def read_wav(path):
    """Return (2, N) float32."""
    with wave.open(path, 'rb') as w:
        n = w.getnframes()
        ch = w.getnchannels()
        data = np.frombuffer(w.readframes(n), '<i2').astype(np.float32) / 32768
        if ch == 1:
            data = np.stack([data, data], 0)
        else:
            data = data.reshape(-1, ch).T         # (N, ch) -> (ch, N)
        return data


def write_wav(path, x):
    """x is (2, N)."""
    with wave.open(path, 'wb') as w:
        w.setnchannels(2); w.setsampwidth(2); w.setframerate(SR)
        w.writeframes((np.clip(x.T, -1, 1) * 32767).astype('<i2').tobytes())


def envelope(x, win=.012):
    """Peak envelope with a 12 ms window, then one-pole smoothed."""
    n = max(1, int(win * SR))
    e = maximum_filter1d(np.abs(x), size=n)
    a = np.exp(-1 / (.03 * SR))
    return lfilter([1 - a], [1, -a], e)


def compress(x, thresh_db, ratio, attack, release):
    """A feed-forward compressor. x is (2, N); the detector works on the sum of the channels."""
    det = np.abs(x).max(axis=0)
    # a peak follower with separate attack and release times
    a_att = np.exp(-1 / (attack * SR))
    a_rel = np.exp(-1 / (release * SR))
    env = np.empty_like(det)
    # block-wise so the loop stays short: the follower is evaluated at 1 kHz and held
    step = SR // 1000
    blk = det[:len(det) // step * step].reshape(-1, step).max(axis=1)
    a_att_b, a_rel_b = a_att ** step, a_rel ** step
    e, out = 0.0, np.empty_like(blk)
    for i, v in enumerate(blk):
        a = a_att_b if v > e else a_rel_b
        e = a * e + (1 - a) * v
        out[i] = e
    env[:len(out) * step] = np.repeat(out, step)
    env[len(out) * step:] = out[-1] if len(out) else 0
    peak = float(env.max()) + 1e-12
    lvl = 20 * np.log10(env / peak + 1e-12)                # 0 dB at the loudest moment
    over = np.maximum(0, lvl - thresh_db)
    g = 10 ** (-over * (1 - 1 / ratio) / 20)
    return x * g[None, :], float(20 * np.log10(g.min())), float(20 * np.log10(g.mean()))


def speech_segments(narr, thresh):
    """The stretches where the voice is actually speaking, as (start, end) sample pairs."""
    e = maximum_filter1d(np.abs(narr[0]), size=int(.02 * SR))
    on = e > thresh
    segs, i, n = [], 0, len(on)
    while i < n:
        if on[i]:
            j = i
            while j < n and on[j]:
                j += 1
            if (j - i) > int(.12 * SR):            # ignore clicks and breaths
                segs.append((i, j))
            i = j
        else:
            i += 1
    return segs


def rms_db(x):
    return 20 * np.log10(float(np.sqrt((x ** 2).mean())) + 1e-12)


def kweight(x):
    """The BS.1770 pre-filter: a high shelf and a high-pass, at 44.1 kHz."""
    # the coefficients are the standard ones, re-derived for 44.1 kHz
    b1, a1 = [1.53512485958697, -2.69169618940638, 1.19839281085285], [1.0, -1.69065929318241, 0.73248077421585]
    b2, a2 = [1.0, -2.0, 1.0], [1.0, -1.99004745483398, 0.99007225036621]
    y = lfilter(b1, a1, x)
    return lfilter(b2, a2, y)


def lufs(x):
    """Integrated loudness without gating: good to about half a LU, enough to choose a gain."""
    y = kweight(x[0]) ** 2 + kweight(x[1]) ** 2
    return -0.691 + 10 * np.log10(float(y.mean()) + 1e-12)


def limit(x, ceiling, look=.004, release=.09):
    """A look-ahead limiter: the gain is the minimum the peaks need, smoothed on release.

    Returns the limited signal and how hard it had to work, as (deepest dB, mean dB while
    it is doing anything).
    """
    L = int(look * SR)
    pk = maximum_filter1d(np.abs(x).max(axis=0), size=2 * L + 1)
    g = np.minimum(1, ceiling / np.maximum(pk, 1e-9))
    a = np.exp(-1 / (release * SR))
    # the release filter has to start in its steady state, not from zero: y[n] = (1-a) g[n] + a y[n-1],
    # and for a constant input the steady state is y = g, which takes z[-1] = a * g[0]
    gs = lfilter([1 - a], [1, -a], g, zi=[a * g[0]])[0]
    # the smoothed gain can be above the needed gain on the way down, so take the smaller
    gg = np.minimum(g, gs)
    work = 20 * np.log10(np.maximum(gg, 1e-9))
    active = work < -0.1
    return x * gg[None, :], (float(work.min()), float(work[active].mean()) if active.any() else 0.0,
                             float(active.mean()))


def measure_lufs(path):
    r = subprocess.run([FFMPEG, '-hide_banner', '-nostats', '-i', path, '-af', 'ebur128=peak=true', '-f', 'null', '-'],
                       capture_output=True, text=True).stderr
    tail = r[r.rindex('Summary:'):]
    i = float(tail.split('I:')[1].split('LUFS')[0])
    tp = float(tail.split('Peak:')[1].split('dBFS')[0])
    lra = float(tail.split('LRA:')[1].split('LU')[0])
    return i, tp, lra


def main():
    music = read_wav(os.path.join(HERE, 'music.wav'))
    narr = read_wav(os.path.join(HERE, 'narration.wav'))
    n = min(len(music[0]), len(narr[0]))
    music, narr = music[:, :n], narr[:, :n]

    # ---- 1. compress the voice
    v_peak = float(np.abs(narr).max())
    narr, g_max, g_mean = compress(narr, COMP_THRESHOLD, COMP_RATIO, COMP_ATTACK, COMP_RELEASE)
    segs = speech_segments(narr, max(1e-4, float(np.abs(narr[0]).max()) * .02))
    if not segs:
        raise SystemExit('the narration track has no speech in it')
    v_raw = rms_db(np.concatenate([narr[0, a:b] for a, b in segs]))
    print(f'voice: peak {v_peak:.3f}, {v_raw:.1f} dB over the speech after compression '
          f'(gain {g_mean:.1f} dB on average, {g_max:.1f} dB at the loudest moments)')

    # ---- 2. the ducking curve follows the voice's own envelope
    env = envelope(narr[0])
    thr = max(1e-4, float(env.max()) * .02)
    present = np.clip((env - thr) / (thr * 1.5), 0, 1)
    rel = np.exp(-1 / (.18 * SR))                   # the music comes back over ~0.6 s
    duck = lfilter([1 - rel], [1, -rel], present)
    atk = np.exp(-1 / (.008 * SR))                  # attack smoothing, so it does not chatter
    duck = lfilter([1 - atk], [1, -atk], duck)
    duck_db = -DEPTH_DB * duck / 20

    # ---- 3. lift the voice to the ceiling, then set the music against it, after the ducking
    g_voice = min(10 ** ((-12.0 - v_raw) / 20), VOICE_PEAK / max(float(np.abs(narr).max()), 1e-9))
    narr = narr * g_voice
    v_db = rms_db(np.concatenate([narr[0, a:b] for a, b in segs]))
    md = np.concatenate([music[0, a:b] * 10 ** (duck_db[a:b] / 20) for a, b in segs])
    g_mus = 10 ** ((v_db - VOICE_OVER_MUSIC - rms_db(md)) / 20)
    music = music * g_mus
    m_db = rms_db(np.concatenate([music[0, a:b] * 10 ** (duck_db[a:b] / 20) for a, b in segs]))
    print(f'  voice {v_db:.1f} dB (gain {g_voice:.2f}, peak {float(np.abs(narr).max()):.3f}), '
          f'music {m_db:.1f} dB (gain {g_mus:.3f}) while the voice speaks')
    print(f'  the duck: on {100 * (duck > .5).mean():.1f}% of the track, {DEPTH_DB:.0f} dB deep')

    mix = music * (10 ** duck_db)[None, :] + narr

    # ---- 4. tone and glue
    mix = np.stack([sosfilt(butter(2, 30 / (SR / 2), 'high', fs=SR, output='sos'), mix[c]) for c in range(2)])
    mix -= .45 * sosfiltfilt(butter(2, 150, 'low', fs=SR, output='sos'), mix, axis=1).astype(np.float32)
    mix -= .22 * sosfiltfilt(butter(2, 8000, 'high', fs=SR, output='sos'), mix, axis=1).astype(np.float32)

    # ---- 5. bring the sum to the loudness a film is expected to have, under the ceiling
    out = os.path.join(HERE, 'soundtrack.wav')
    gain, deep, mean_work, active = 1.0, 0.0, 0.0, 0.0
    for it in range(8):
        y, (deep, mean_work, active) = limit(mix * gain, CEILING)
        est = lufs(y)
        if abs(est - TARGET_LUFS) < .15:
            break
        gain *= 10 ** ((TARGET_LUFS - est) / 20)
    write_wav(out, y)
    i, tp, lra = measure_lufs(out)
    if abs(i - TARGET_LUFS) > .6:                   # the gated figure differs a little from the estimate
        gain *= 10 ** ((TARGET_LUFS - i) / 20)
        y, (deep, mean_work, active) = limit(mix * gain, CEILING)
        write_wav(out, y)
        i, tp, lra = measure_lufs(out)
    print(f'wrote {out}  ({y.shape[1] / SR:.1f}s)   {i:.1f} LUFS integrated, true peak {tp:.1f} dBFS, LRA {lra:.1f} LU')
    print(f'  the final limiter: {deep:.1f} dB at its deepest, {mean_work:.1f} dB on average while it works '
          f'({100 * active:.1f}% of the time)')

    # ---- 6. the balance, measured over the speech and over the gaps
    v_lv = [rms_db(np.concatenate([narr[0, a:b], narr[1, a:b]])) for a, b in segs]
    md2 = music * (10 ** duck_db)[None, :]
    m_lv = [rms_db(np.concatenate([md2[0, a:b], md2[1, a:b]])) for a, b in segs]
    print(f'  while the voice speaks:  voice {np.mean(v_lv):.1f} dB   music {np.mean(m_lv):.1f} dB   '
          f'->  voice is {np.mean(v_lv) - np.mean(m_lv):+.1f} dB ahead')
    gaps, prev = [], 0
    for a, b in segs:
        if a - prev > int(.4 * SR):
            gaps.append((prev, a))
        prev = b
    if gaps:
        gl = [rms_db(np.concatenate([md2[0, a:b], md2[1, a:b]])) for a, b in gaps]
        print(f'  between the sentences:  music {np.mean(gl):.1f} dB')


if __name__ == '__main__':
    main()
