"""Score for the IMU explainer: D minor, 72 BPM, locked to the film's bar timeline.

    node export.mjs --cues cues.json     (the page's sound-effect cue sheet)
    python music.py                      -> music.wav, music.mp3

The engine is the abstract-algebra project's (buses, sidechain, glue comp, limiter) with a
sounder palette for a documentary: a warm saw pad, a soft pulse bass and a restrained kit.

Two rules shape the arrangement:
  1. the voice is the subject, so the music keeps a steady pulse but stays low and wide;
  2. every chapter gets its own harmonic colour, so the ear can hear the topic change.
"""
import json
import os
import subprocess
import wave

import numpy as np
from scipy.signal import butter, sosfilt, sosfiltfilt, fftconvolve, lfilter
from scipy.ndimage import maximum_filter1d

SR = 44100
BPM = 72
BEAT = 60 / BPM
BAR = 4 * BEAT
EIGHTH = BEAT / 2
SIXTEENTH = BEAT / 4
# the film's chapters, laid out by timeline.py from the recorded narration
_TL = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'timeline.json'), encoding='utf-8'))
NBARS = int(_TL['bars'])
TOTAL = NBARS * BAR
N = int((TOTAL + 1.0) * SR)
F32 = np.float32
TAU = 2 * np.pi
rng = np.random.default_rng(23)

BUS = {k: np.zeros((2, N), F32) for k in ('mus', 'pad', 'drm', 'sfx', 'hall', 'plate', 'room', 'sfxwet')}
KICKS = []


def midi(m):
    return 440.0 * 2 ** ((m - 69) / 12)


def b(x):
    return x * BAR


def tv(dur):
    return np.arange(int(dur * SR)) / SR


def noise(n):
    return rng.standard_normal(n).astype(F32)


def hash1(n):
    x = np.sin(n * 127.1 + 311.7) * 43758.5453
    return x - np.floor(x)


def put(sig, t0, bus, gain=1.0, pan=0.0, hall=0.0, plate=0.0, room=0.0, wet=0.0):
    """Mix a mono (panned) or stereo signal into a bus at t0 seconds, with reverb sends."""
    if gain == 0:
        return
    sig = np.asarray(sig, F32)
    if sig.ndim == 1:
        a = (np.clip(pan, -1, 1) + 1) * np.pi / 4
        sig = np.stack([sig * np.cos(a), sig * np.sin(a)]) * 1.4142
    i = int(round(t0 * SR))
    if i < 0:
        sig = sig[:, -i:]
        i = 0
    n = min(sig.shape[1], N - i)
    if n <= 0:
        return
    seg = sig[:, :n] * gain
    BUS[bus][:, i:i + n] += seg
    for k, g in (('hall', hall), ('plate', plate), ('room', room), ('sfxwet', wet)):
        if g:
            BUS[k][:, i:i + n] += seg * g


def adsr(n, a, d, s, r, hold):
    t = np.arange(n) / SR
    e = np.where(t < a, t / max(a, 1e-4), s + (1 - s) * np.exp(-(t - a) / max(d, 1e-4)))
    return (e * (1 - np.clip((t - hold) / max(r, 1e-4), 0, 1))).astype(F32)


def lp(x, f, o=2):
    return sosfilt(butter(o, min(f, SR * .45), 'low', fs=SR, output='sos'), x).astype(F32)


def lp_sweep(x, freqs, o=2):
    """A lowpass whose cutoff follows a per-sample array: run it in short blocks."""
    n = len(x)
    out = np.zeros(n, F32)
    blk = 1024
    for i in range(0, n, blk):
        j = min(n, i + blk)
        f = float(np.mean(freqs[i:j]))
        out[i:j] = lp(x[i:j], f, o)
    return out


def hp(x, f, o=2):
    return sosfilt(butter(o, max(f, 10), 'high', fs=SR, output='sos'), x).astype(F32)


def bp(x, lo, hi, o=2):
    return sosfilt(butter(o, [max(lo, 10), min(hi, SR * .45)], 'band', fs=SR, output='sos'), x).astype(F32)


def saw(f, t, det=0.0, ph=0.0):
    return (2 * ((f * t + ph) % 1.0) - 1).astype(F32)


# ======================================================================== drums
def kick(t0, gain=.42, long=False, duck=.42):
    t = tv(1.4 if long else .55)
    f = 44 + 130 * np.exp(-t / .03)
    s = np.sin(TAU * np.cumsum(f) / SR) * np.exp(-t / (.8 if long else .26)) + .3 * hp(noise(len(t)), 2000) * np.exp(-t / .004)
    put(np.tanh(1.6 * s), t0, 'drm', gain, room=.15)
    KICKS.append((t0, duck))


def hat(t0, gain=.026, open_=False, pan=.22):
    n = int((.35 if open_ else .08) * SR)
    t = np.arange(n) / SR
    s = hp(noise(n), 7000) * np.exp(-t / (.18 if open_ else .028))
    put(s, t0, 'drm', gain, pan, room=.12)


def shaker(t0, gain=.020, pan=-.22):
    n = int(.13 * SR)
    t = np.arange(n) / SR
    s = bp(noise(n), 5200, 14000) * np.exp(-t / .035)
    put(s, t0, 'drm', gain, pan, room=.1)


def taiko(t0, gain=.26, pitch=1.0, pan=0.0):
    t = tv(1.6)
    f = (58 + 70 * np.exp(-t / .045)) * pitch
    body = np.sin(TAU * np.cumsum(f) / SR) * np.exp(-t / .55) + .35 * np.sin(TAU * np.cumsum(f * 1.58) / SR) * np.exp(-t / .25)
    s = body + bp(noise(len(t)), 150, 900) * np.exp(-t / .07) * .6 + hp(noise(len(t)), 2500) * np.exp(-t / .004) * .4
    put(np.tanh(1.3 * s), t0, 'drm', gain, pan, room=.3, hall=.35)
    KICKS.append((t0, .3))


def crash(t0, gain=.07, dur=2.4, pan=0.0):
    n = int(dur * SR)
    t = np.arange(n) / SR
    s = hp(noise(n), 4200) * np.exp(-t / .9) + hp(noise(n), 8000) * np.exp(-t / .45) * .6
    put(s, t0, 'drm', gain, pan, hall=.9, plate=.4)


def tom(t0, m, gain=.18, pan=0.0):
    f = midi(m)
    t = tv(.9)
    s = np.sin(TAU * f * t) * np.exp(-t / .28) + .3 * np.sin(TAU * f * 1.48 * t) * np.exp(-t / .13)
    put(s, t0, 'drm', gain, pan, room=.35, hall=.3)


# ======================================================================== pitch
def sub(t0, m, dur, gain=.12, bus='pad'):
    f = midi(m)
    t = tv(dur + .3)
    s = np.tanh(1.4 * (np.sin(TAU * f * t) + .18 * np.sin(TAU * 2 * f * t))) * adsr(len(t), .04, .3, .9, .3, dur)
    put(s, t0, bus, gain)


def bass8(t0, m, gain=.09, dur=EIGHTH * .9):
    """A soft pulse bass: filtered saw, short, sitting under the voice."""
    f = midi(m)
    t = tv(dur + .15)
    body = lp(saw(f, t), 460) + .7 * np.sin(TAU * f * t).astype(F32)
    s = body * adsr(len(t), .008, .12, .45, .1, dur)
    put(s, t0, 'mus', gain)


def sawpad(t0, notes, dur, gain=.04, att=.8, bright=.4, hall=.8, spread=.6):
    """A warm analogue-style pad: detuned saws, slow filter swell."""
    for k, m in enumerate(notes):
        f = midi(m)
        t = tv(dur + 1.4)
        e = adsr(len(t), att, .9, .75, 1.2, dur)
        s = np.zeros(len(t), F32)
        for d, g in ((-.004, .5), (0., 1.0), (.004, .5)):
            s += g * saw(f * (1 + d), t, ph=k * .3)
        # a slow opening of the filter gives the pad its swell
        kf = np.clip((t / max(.01, dur)) ** 1.4, 0, 1)
        s = lp_sweep(s, 500 + 2600 * kf) * (1 - .3 * bright) + lp(s, 4200) * bright * .3
        s += .04 * bp(noise(len(t)), 700, 3200) * e
        put(s * e * gain, t0, 'pad', 1.0, pan=(k - (len(notes) - 1) / 2) * spread, hall=hall)


def bell(t0, m, gain=.045, dec=1.2, pan=0.0, ratio=3.0, index=1.6, bus='mus', hall=.7, att=.0016):
    """Struck glass: the FM index dies fast, so it settles into a pitched tone."""
    f = midi(m)
    t = tv(dec * 4)
    s = np.sin(TAU * f * t + index * np.exp(-t / .18) * np.sin(TAU * f * ratio * t)) * np.exp(-t / dec)
    s += .32 * np.sin(TAU * f * 2.01 * t) * np.exp(-t / (dec * .45))
    s += .10 * np.sin(TAU * f * 3.02 * t) * np.exp(-t / (dec * .26))
    if att > .01:
        s = s * np.minimum(1, t / att)
    put(s * np.minimum(1, t / .0016), t0, bus, gain, pan, hall=hall)


def mallet(t0, m, gain=.04, dec=1.0, pan=0.0, bus='mus', hall=.4, warm=.5):
    """A wooden mallet: fundamental plus a hollow fourth partial."""
    f = midi(m)
    t = tv(dec * 3.2)
    s = np.sin(TAU * f * t) * np.exp(-t / dec)
    s += warm * np.sin(TAU * f * 4.0 * t) * np.exp(-t / (dec * .30))
    s += .10 * np.sin(TAU * f * 9.7 * t) * np.exp(-t / (dec * .10))
    s += .30 * hp(noise(len(t)), 2200) * np.exp(-t / .009)
    put(s * np.minimum(1, t / .002), t0, bus, gain, pan, hall=hall)


def metal(freq, dur=.12, amp=.2, t0=0.0, pan=0.0, bus='mus'):
    """A metallic click: a resonant noise band with a ringing partial."""
    n = int(max(dur, .06) * SR)
    t = np.arange(n) / SR
    s = bp(noise(n), max(60., freq * .55), min(SR * .45, freq * 1.9)) * np.exp(-t / (dur * .35))
    s += .5 * np.sin(TAU * freq * t) * np.exp(-t / (dur * .5))
    put(s * amp, t0, bus, 1.0, pan, hall=.35)


def air(dur, amp=.12, lo=500.0, hi=5200.0, t0=0.0, bus='mus', pan=0.0, hall=.6):
    n = int(dur * SR); t = np.arange(n) / SR
    s = sosfilt(butter(2, [lo / (SR / 2), hi / (SR / 2)], 'band', output='sos'), noise(n))
    e = np.minimum(1.0, t / max(.01, dur * .45)) ** 1.5 * (1 - np.minimum(1.0, t / dur))
    put(s * e * amp, t0, bus, 1.0, pan, hall=hall)


def sweep(dur, amp=.18, f0=180.0, f1=2600.0, up=True, t0=0.0, pan=0.0):
    n = int(dur * SR); t = np.arange(n) / SR
    nz = noise(n)
    out = np.zeros(n)
    K = 16
    for k in range(K):
        u = k / (K - 1)
        f = f0 * (f1 / f0) ** (u if up else 1 - u)
        sos = butter(2, [max(40, f) / (SR / 2), min(.95, f * 2.2 / (SR / 2))], 'band', output='sos')
        centre = int(u * (n - 1)); half = n // K
        a, c = max(0, centre - half), min(n, centre + half)
        if c > a:
            w = np.hanning(c - a) if c - a > 2 else 1.0
            out[a:c] += sosfilt(sos, nz[a:c]) * w
    e = np.sin(np.pi * np.clip(t / dur, 0, 1)) ** 1.2
    put(out * e * amp * 2.2, t0, 'mus', 1.0, pan, hall=.5)


def riser(t_end, dur, gain=.10):
    t = np.arange(int(dur * SR)) / SR
    f = 120 * (1 + 12 * (t / dur) ** 2.2)
    s = bp(noise(len(t)), 400, 9000) * .5 + np.sin(TAU * np.cumsum(f) / SR) * .3
    put(s * (t / dur) ** 1.6 * gain, t_end - dur, 'sfx', 1.0, 0.0, hall=.7, wet=.6)


def whoosh(t0, dur=1.0, rev=False, amp=.16):
    sweep(dur, amp, 700, 9000, not rev, t0=t0, pan=-.3)


# ======================================================================== harmony
CH = {
    'Dm':      ([50, 53, 57], 38),
    'Dm9':     ([50, 53, 57, 62], 38),
    'Dm11':    ([50, 53, 57, 60, 65], 38),
    'Bbmaj7':  ([46, 50, 53, 57], 34),
    'F':       ([53, 57, 60], 41),
    'Fmaj9':   ([53, 57, 60, 64], 41),
    'C':       ([48, 52, 55], 36),
    'Cadd9':   ([48, 52, 55, 62], 36),
    'Gm':      ([43, 46, 50], 31),
    'Am':      ([45, 48, 52], 33),
    'A':       ([45, 49, 52], 33),          # the dominant: the harmonic minor's raised seventh
    'Ebmaj7':  ([51, 55, 58, 62], 39),
    'Abmaj7':  ([44, 48, 51, 55], 32),
    'Bbm':     ([46, 50, 53], 34),
    'Dsus4':   ([50, 55, 57], 38),
    'Bdim':    ([47, 50, 53], 35),
}

# the pulse figures: how busy the bass is under the narration
BASS_SPARSE = (1.0, .0, .0, .0, .7, .0, .0, .0)
BASS_WALK =   (1.0, .0, .5, .0, .85, .0, .55, .0)
BASS_PUSH =   (1.0, .0, .65, .0, .95, .0, .7, .40)
BASS_STEADY = (1.0, .40, .55, .40, .9, .40, .6, .45)

HAT8 = (1.0, .28, .55, .32, .85, .3, .58, .38)
HAT16 = (1.0, .2, .4, .24, .75, .22, .44, .28, .9, .22, .42, .26, .78, .28, .48, .34)


def pads(start, chords, gain=.038, bright=.4, att=.8):
    for i, c in enumerate(chords):
        if not c:
            continue
        sawpad(b(start + i), CH[c][0], BAR, gain, att=att, bright=bright)


def bass_line(start, chords, fig=BASS_SPARSE, gain=.085, lift=False):
    for i, c in enumerate(chords):
        if not c:
            continue
        root = CH[c][1]
        for k in range(8):
            v = fig[k]
            if not v:
                continue
            bass8(b(start + i) + k * EIGHTH, root + (12 if (lift and k == 7) else 0), gain * v)


def arps(start, chords, div=2, oct_=12, gain=.026, pat=(0, 1, 2, 1, 3, 2, 1, 0)):
    step = BEAT / div
    for i, c in enumerate(chords):
        if not c:
            continue
        notes = CH[c][0]
        for k in range(4 * div):
            m = notes[pat[k % len(pat)] % len(notes)] + oct_
            g = gain * (1.0 if k % div == 0 else .62)
            bell(b(start + i) + k * step, m, g, dec=1.1, pan=np.sin(k * 1.3) * .55)


def drums(start, bars, kick_=(0, 2), hat8_=0, hat16_=0, shak=0, taikos=(),
          kg=.40, hg=.024, crash_at=None, fill=False):
    """A restrained kit: the pulse carries, the accents stay out of the voice's way."""
    for i in range(bars):
        t = b(start + i)
        if crash_at is not None and i == crash_at:
            crash(t, .065)
        for k in kick_:
            kick(t + k * BEAT, kg)
        for k in taikos:
            taiko(t + k * BEAT, .22, 1.0, pan=.2 * np.sin(k))
        for h in range(hat8_):
            hat(t + h * EIGHTH, hg * HAT8[h % 8], pan=.18)
        for h in range(hat16_):
            hat(t + h * SIXTEENTH, hg * HAT16[h % 16], pan=.18 + .12 * np.sin(h))
        for h in range(shak):
            shaker(t + h * (BAR / shak), .018 if h % 2 else .024)
        if fill and i == bars - 1:
            for k, m in enumerate([50, 47, 45, 43]):
                tom(t + 2 * BEAT + k * BEAT / 4, m, .15, pan=.5 - k * .25)


# ======================================================================== the score
# One plan per chapter: the chords it moves through, how busy the kit is, and what plays on
# top. The plans are written for four bars and repeated (with a variation) to fill the
# chapter, so the music follows the chapter's real length with no hard-coded bar numbers.
PLAN = {
    # The arrangement follows the film's four chapters. The principle is clear and a little
    # mechanical; integration falls apart and is put back together; estimation moves
    # forward with purpose; the applications are where it all lands, and the kit is fullest.
    'open': dict(chords=['Dm', 'Dm', 'Dm9', 'Dm9'], bass=BASS_SPARSE, kg=.32, hg=.016,
                 kit=dict(kick_=(0, 2), hat8_=8), pad=.033, bright=.28, att=.5, top='sparse'),
    'title': dict(chords=['Dm9', 'Bbmaj7', 'F', 'Cadd9'], bass=BASS_WALK, kg=.38, hg=.022,
                  kit=dict(kick_=(0, 2), hat8_=8, shak=16), pad=.042, bright=.5, att=.5, top='statement'),
    # I - the principle: clean, with a mechanical tick
    'coriolis': dict(chords=['Dm', 'Am', 'Bbmaj7', 'F'], bass=BASS_STEADY, kg=.38, hg=.024,
                     kit=dict(kick_=(0, 2), hat16_=16, shak=16), pad=.034, bright=.44, att=.5, top='search'),
    'accel': dict(chords=['Dm', 'Bbmaj7', 'Gm', 'A'], bass=BASS_STEADY, kg=.38, hg=.023,
                  kit=dict(kick_=(0, 2), hat8_=8, shak=16), pad=.036, bright=.42, att=.6, top='sample'),
    'errors': dict(chords=['Dm', 'Ebmaj7', 'Bbmaj7', 'Gm'], bass=BASS_SPARSE, kg=.34, hg=.020,
                   kit=dict(kick_=(0, 2), hat8_=8), pad=.036, bright=.32, att=.8, top='fail'),
    # II - integration: it runs away, then it is held
    'drift': dict(chords=['Dm', 'Ebmaj7', 'Abmaj7', 'Bdim'], bass=BASS_SPARSE, kg=.36, hg=.020,
                  kit=dict(kick_=(0, 2), hat8_=8), pad=.036, bright=.30, att=.9, top='fail'),
    'fusion': dict(chords=['Dm9', 'Bbmaj7', 'F', 'Cadd9'], bass=BASS_WALK, kg=.40, hg=.023,
                   kit=dict(kick_=(0, 2), hat16_=16), pad=.040, bright=.52, att=.5, top='optimise'),
    # III - estimation: forward motion, each step a little more resolved
    'eskf': dict(chords=['Dm', 'Am', 'Bbmaj7', 'Cadd9'], bass=BASS_PUSH, kg=.41, hg=.024,
                 kit=dict(kick_=(0, 1.5, 2.5), hat16_=16, shak=16), pad=.039, bright=.48, att=.5, top='receding'),
    'observability': dict(chords=['Dm', 'Bbmaj7', 'Gm', 'A'], bass=BASS_STEADY, kg=.38, hg=.022,
                          kit=dict(kick_=(0, 2), hat8_=8), pad=.037, bright=.38, att=.7, top='question'),
    'preint': dict(chords=['Dm9', 'Bbmaj7', 'F', 'Cadd9'], bass=BASS_WALK, kg=.40, hg=.023,
                   kit=dict(kick_=(0, 2), hat16_=16), pad=.040, bright=.52, att=.5, top='optimise'),
    # IV - the applications: the fullest the film gets
    'flight': dict(chords=['Dm', 'Ebmaj7', 'Bbmaj7', 'Gm'], bass=BASS_PUSH, kg=.43, hg=.026,
                   kit=dict(kick_=(0, 1.5, 2.5), hat16_=16, shak=16), pad=.040, bright=.50, att=.5, top='search'),
    'lio': dict(chords=['Dm', 'Bbmaj7', 'F', 'Cadd9'], bass=BASS_WALK, kg=.41, hg=.025,
                kit=dict(kick_=(0, 2), hat16_=16, shak=16), pad=.042, bright=.52, att=.5, top='compare'),
    'finale': dict(chords=['Dm9', 'Bbmaj7', 'F', 'Cadd9'], bass=BASS_WALK, kg=.40, hg=.024,
                   kit=dict(kick_=(0, 2), hat8_=8, shak=16), pad=.044, bright=.56, att=.5, top='finale'),
}


def top_voice(kind, start, chords):
    """What plays on top of a chapter."""
    if kind == 'sparse':
        for i, m in enumerate([62, 69, 74, 69]):
            mallet(b(start) + 4.6 + i * 3.4, m, .030, dec=1.6, pan=-.4 + i * .27)
        sweep(3.0, .10, 200, 3200, True, t0=b(start + 2))
    elif kind == 'statement':
        for i, m in enumerate([62, 65, 69, 74]):
            bell(b(start) + .5 + i * 1.2, m, .040, dec=1.8, pan=-.5 + i * .33)
        mallet(b(start) + 7.0, 62, .045, dec=2.2, pan=0)
        air(11.0, .08, 350, 5200, t0=b(start) + .4)
    elif kind == 'question':
        for i, m in enumerate([60, 64, 67, 72]):
            mallet(b(start) + 1.0 + i * 2.6, m, .032, dec=1.6, pan=-.4 + (i % 2) * .8)
        air(11.0, .09, 300, 4200, t0=b(start) + .5)
    elif kind == 'search':
        for i in range(16):
            metal(1200 + (i % 6) * 220, .05, .020, t0=b(start) + .4 + i * (BAR / 6.5))
    elif kind == 'sample':
        for i in range(12):
            bell(b(start) + .6 + i * .82, 69 + i, .028, dec=1.0, pan=-.6 + i * .11)
        air(11.0, .08, 600, 6400, t0=b(start) + .5)
    elif kind == 'optimise':
        arps(start, chords, div=2, gain=.024)
        for i in range(4):
            metal(2200 + i * 320, .07, .030, t0=b(start) + 1.0 + i * .9, pan=-.3 + i * .2)
    elif kind == 'receding':
        for i in range(6):
            mallet(b(start) + 1.0 + i * 1.2, 74, .038, dec=1.3, pan=-.4)
            mallet(b(start) + 1.6 + i * 1.2, 69, .030, dec=1.1, pan=.4)
    elif kind == 'compare':
        for i, m in enumerate([50, 57, 62, 65, 69]):
            bell(b(start) + 1.0 + i * 1.9, m, .032, dec=1.6, pan=-.5 + i * .25)
    elif kind == 'fail':
        for i in range(10):
            metal(3600 - i * 120, .06, .030, t0=b(start) + 4.0 + i * .55, pan=.5 * np.sin(i * 1.3))
    elif kind == 'finale':
        for i, m in enumerate([62, 69, 74, 77]):
            bell(b(start) + .5 + i * 1.1, m, .042, dec=2.0, pan=-.5 + i * .33)
        air(11.0, .09, 350, 5600, t0=b(start) + .4)


def arrange():
    scenes = _TL['scenes']
    order = list(scenes.keys())
    for sid in order:
        sc = scenes[sid]
        plan = PLAN[sid]
        bar0 = int(round(sc['start'] / BAR))
        nbars = int(round(sc['len'] / BAR))
        chords = plan['chords']
        for rep in range(0, nbars, 4):
            i0 = bar0 + rep
            cs = chords if not (rep and rep % 8 == 4) else chords[2:] + chords[:2]
            pads(i0, cs, plan['pad'], plan['bright'], plan['att'])
            bass_line(i0, cs, plan['bass'], .085, True)
        for rep in range(0, nbars, 4):
            i0 = bar0 + rep
            drums(i0, min(4, nbars - rep), kg=plan['kg'], hg=plan['hg'],
                  crash_at=(0 if rep == 0 and sid in ('title', 'coriolis', 'drift', 'eskf', 'flight', 'finale') else None),
                  **plan['kit'])
        top_voice(plan['top'], bar0, chords)
        if sid != order[-1]:
            riser((bar0 + nbars) * BAR, 2.0, .07)


arrange()


def apply_cues(path='cues.json'):
    if not os.path.exists(path):
        print('no cues.json, skipping sound effects')
        return
    cues = json.load(open(path, encoding='utf-8'))
    print(f'placed {len(cues)} sound effects')
    for c in cues:
        t, nm, o = c['t'], c['name'], {k: v for k, v in c.items() if k not in ('t', 'name')}
        dur = float(o.get('dur', .5)); k = float(o.get('k', 1.0))
        pan = .3 * np.sin(t * 1.7)
        if nm == 'ping':
            bell(t, 86, .05 * k, dec=1.1, pan=pan, bus='sfx', hall=.7)
        elif nm == 'sweep':
            sweep(dur, .12 * k, 300, 4000, up=not bool(o.get('rev', 0)), t0=t, pan=pan)
        elif nm == 'click':
            metal(2400, .07, .07 * k, t0=t, pan=pan, bus='sfx')
        elif nm == 'bell':
            mallet(t, 74, .085 * k, dec=1.5, pan=.15, bus='sfx', hall=.5)
            mallet(t + .01, 86, .038 * k, dec=1.2, pan=-.2, bus='sfx', hall=.5)
        elif nm == 'chime':
            mallet(t, 86, .062 * k, dec=1.4, pan=pan, bus='sfx', hall=.5)
        elif nm == 'impact':
            boom(t, .42 * k)
        elif nm == 'crack':
            crack(t, .34 * k)
        elif nm == 'glitch':
            glitch(t, dur, .20 * k)
        elif nm == 'air':
            air(dur, .09 * k, 300, 6000, t0=t, bus='sfx', pan=.1, hall=.7)
        elif nm == 'riser':
            riser(t + dur, dur, .10 * k)
        elif nm == 'swell':
            air(dur, .12 * k, 300, 6000, t0=t, bus='sfx', hall=.8)
            sub(t, 50, dur, .11 * k, bus='sfx')
        elif nm == 'whoosh':
            whoosh(t, dur, bool(o.get('rev', 0)), .13 * k)
        elif nm == 'shimmer':
            for i in range(6):
                bell(t + i * .03, 86 + i, .026 * k, dec=1.1, pan=-.4 + i * .16, bus='sfx', hall=.6)
        elif nm == 'sparkle':
            for i in range(5):
                mallet(t + i * .04, 88 + i, .025 * k, dec=.9, pan=-.3 + i * .15, bus='sfx', hall=.5)
        elif nm == 'tick':
            hat(t, .045 * k, pan=pan)
        elif nm == 'hit':
            # a struck accent: the sound a table gets when a number lands
            mallet(t, 62, .075 * k, dec=1.0, pan=.1, bus='sfx', hall=.5)
            mallet(t + .012, 69, .040 * k, dec=.8, pan=-.12, bus='sfx', hall=.4)
            metal(1800, .06, .035 * k, t0=t, pan=.25, bus='sfx')
        elif nm == 'path':
            # a path being revealed: a run of small notes going up
            for i in range(5):
                bell(t + i * .075, 69 + i * 2, .038 * k * (1 - i * .12), dec=.8, pan=-.3 + i * .15, bus='sfx', hall=.5)


def boom(t0, amp=.5):
    n = int(1.1 * SR); tt = np.arange(n) / SR
    f = 92.0 * np.exp(-tt * 2.2) + 34.0
    s = np.sin(TAU * np.cumsum(f) / SR)
    body = sosfilt(butter(2, 900 / (SR / 2), 'low', output='sos'), noise(n))
    s = s * np.exp(-tt * 3.4) + body * .22 * np.exp(-tt * 12)
    put(s, t0, 'drm', amp, 0.0, room=.4, hall=.4)
    KICKS.append((t0, .4))


def crack(t0, amp=.4):
    n = int(.45 * SR); tt = np.arange(n) / SR
    s = noise(n) * np.exp(-tt * 70)
    s = bp(s, 1400, 9000) + .6 * np.sin(TAU * 2400 * tt) * np.exp(-tt * 55)
    put(s, t0, 'sfx', amp, 0.0, hall=.4, wet=.5)


def glitch(t0, dur=.16, amp=.28):
    n = int(dur * SR); tt = np.arange(n) / SR
    s = noise(n) * (np.sin(TAU * 47 * tt) > 0).astype(F32) * np.exp(-tt * 9)
    put(bp(s, 700, 7000), t0, 'sfx', amp, 0.0, wet=.4)


# ======================================================================== mix
def ir(dur=2.4, pre=.02, seed=0, bands=((0, 400, 2.2), (400, 3000, 3.0), (3000, 16000, 4.4))):
    r = np.random.default_rng(seed)
    n = int(dur * SR)
    t = np.arange(n) / SR
    out = np.zeros(n)
    for lo, hi, tau in bands:
        out += bp(r.standard_normal(n), max(lo, 10), min(hi, SR * .45)) * np.exp(-t / tau)
    ip = int(pre * SR)
    out[:ip] = 0
    out[ip:ip + 20] *= np.linspace(0, 1, 20)
    out /= np.sqrt(np.sum(out ** 2)) + 1e-9
    return out


HALL = ir(3.0, .024, 1, ((0, 500, 2.0), (500, 4000, 2.9), (4000, 16000, 4.0)))
PLATE = ir(2.0, .008, 2, ((0, 500, .55), (500, 4000, .6), (4000, 16000, .45)))
ROOM = ir(.8, .004, 3, ((0, 400, .18), (400, 6000, .16), (6000, 16000, .08)))


def conv(bus, h):
    return np.stack([fftconvolve(BUS[bus][c], h)[:N].astype(F32) for c in range(2)])


apply_cues()
print('reverbs…')
wet_music = conv('hall', HALL) * .45 + conv('plate', PLATE) * .4 + conv('room', ROOM) * .5
wet_sfx = conv('sfxwet', PLATE) * .5

# the kick ducks the pad: the pulse breathes under the voice
duck = np.zeros(N, F32)
for tk, depth in KICKS:
    i = int(tk * SR)
    L = min(int(.45 * SR), N - i)
    if L > 0:
        duck[i:i + L] = np.maximum(duck[i:i + L], depth * np.exp(-np.arange(L) / SR / .16))
pad = BUS['pad'] * (1 - .45 * duck)

# the music sits deliberately low: the narration is the subject
music = BUS['mus'] + pad + BUS['drm'] * .85 + wet_music
sfx = BUS['sfx'] + wet_sfx
mix = music * .78 + sfx * .8

mix = np.stack([hp(mix[c], 32) for c in range(2)])
mix -= .5 * sosfiltfilt(butter(2, 140, 'low', fs=SR, output='sos'), mix, axis=1).astype(F32)
mix -= .26 * sosfiltfilt(butter(2, 7500, 'high', fs=SR, output='sos'), mix, axis=1).astype(F32)

# glue compression, then a look-ahead limiter
mono = np.sqrt((mix[0] ** 2 + mix[1] ** 2) / 2)
a = np.exp(-1 / (.12 * SR))
env = np.sqrt(lfilter([1 - a], [1, -a], mono ** 2) + 1e-12)
lvl = 20 * np.log10(env / (np.max(env) + 1e-9) + 1e-9)
g = 10 ** (-np.maximum(0, lvl + 13) * (1 - 1 / 2.2) / 20)
mix *= g.astype(F32)
mix /= np.max(np.abs(mix)) + 1e-9
L = int(.004 * SR)
pk = maximum_filter1d(np.max(np.abs(mix), axis=0), size=2 * L + 1)
g = np.minimum(1, .5 / np.maximum(pk, 1e-9))
a = np.exp(-1 / (.09 * SR))
gs = lfilter([1 - a], [1, -a], g)
mix *= np.minimum(g, gs).astype(F32)
end = int(TOTAL * SR)
mix = mix[:, :end]
mix *= np.minimum(1, (end - np.arange(end)) / (2.5 * SR)).astype(F32)
mix /= np.max(np.abs(mix)) + 1e-9
with wave.open('music.wav', 'wb') as w:
    w.setnchannels(2); w.setsampwidth(2); w.setframerate(SR)
    w.writeframes((mix.T * 32000).astype(np.int16).tobytes())

# two-pass loudnorm: the single pass overshoots the true-peak ceiling
LN = 'loudnorm=I=-17:TP=-2:LRA=11'
m = subprocess.run(['ffmpeg', '-hide_banner', '-i', 'music.wav', '-af', LN + ':print_format=json', '-f', 'null', '-'],
                   capture_output=True, text=True).stderr
m = json.loads(m[m.rindex('{'):m.rindex('}') + 1])
LN += (f":measured_I={m['input_i']}:measured_TP={m['input_tp']}:measured_LRA={m['input_lra']}"
       f":measured_thresh={m['input_thresh']}:offset={m['target_offset']}:linear=true")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', 'music.wav', '-af', LN + ',alimiter=limit=-2dB:level=false',
                '-ar', '44100', '-b:a', '192k', 'music.mp3'], check=True)
print(f'music: {TOTAL:.2f}s')
