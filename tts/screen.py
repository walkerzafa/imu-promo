"""Speaker screening: synthesise one fixed sentence with every speaker of a
multi-speaker model, run the ASR round-trip and DNSMOS on it, and rank.

    python screen.py kokoro     # 100 Chinese speakers of kokoro-multi-lang-v1_1
    python screen.py fanchenC   # 187 speakers of vits-zh-hf-fanchen-C

Output: screen_<kind>.json next to this file. eval.py uses it to pick the
speakers that go through the full 25-sentence evaluation.
"""
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from common import ASR, DNSMOS, f0_stats, n_chars, normalize, resample, cer, trim, write_wav  # noqa: E402

AB_TEXT = "搜索找路，优化成形，滚动时域应对意外。"


def run_screen(kind, threads=10, limit=None):
    import numpy as np
    from engines import FanchenVoice, KokoroVoice, KOKORO_ZH
    t_all = time.time()
    asr = ASR()
    dnsmos = DNSMOS()
    out_dir = os.path.join(HERE, "wavs", f"_screen_{kind}")
    if kind == "kokoro":
        v = KokoroVoice(3, threads)
        sids = list(KOKORO_ZH)
    elif kind == "fanchenC":
        v = FanchenVoice(0, threads)
        sids = list(range(v.tts.num_speakers))
    else:
        raise SystemExit(f"unknown kind {kind}")
    if limit:
        sids = sids[:limit]
    print(f"[{kind}] model {os.path.basename(v.model_file)} sr={v.sr} speakers={len(sids)}", flush=True)
    rows = []
    for i, sid in enumerate(sids):
        v.sid = sid
        t0 = time.time()
        x = v.synthesize(AB_TEXT, 1.0)
        dt = time.time() - t0
        dur = len(x) / v.sr
        txt = asr.transcribe(x, v.sr)
        xt = trim(x, v.sr)
        row = {
            "sid": sid,
            "name": v.name,
            "cer": round(cer(AB_TEXT, txt), 4),
            "asr": txt,
            "ovrl": None,
            "dur": round(dur, 3),
            "rtf": round(dt / dur, 3),
            "cps": round(n_chars(AB_TEXT) / (len(xt) / v.sr), 2),
            **{f"f0_{k}": val for k, val in f0_stats(xt, v.sr).items() if k in ("f0_mean_hz", "semitone_mean", "semitone_std")},
        }
        m = dnsmos.score(x, v.sr)
        row.update({"ovrl": m["OVRL"], "sig": m["SIG"], "bak": m["BAK"]})
        write_wav(os.path.join(out_dir, f"{sid:03d}_{v.name.split('-')[1]}.wav"), x, v.sr)
        rows.append(row)
        print(f"  {i+1:3d}/{len(sids)} sid={sid:3d} {v.name:16s} cer={row['cer']:.3f} ovrl={row['ovrl']:.3f} f0={row['f0_f0_mean_hz']:6.1f}Hz cps={row['cps']:.2f} rtf={row['rtf']:.2f} asr={txt}", flush=True)
    with open(os.path.join(HERE, f"screen_{kind}.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump({"text": AB_TEXT, "model": os.path.basename(v.model_file), "rows": rows, "elapsed_s": round(time.time() - t_all, 1)}, f, ensure_ascii=False, indent=1)
    print(f"[{kind}] done in {time.time()-t_all:.0f}s -> screen_{kind}.json", flush=True)
    return rows


if __name__ == "__main__":
    kind = sys.argv[1] if len(sys.argv) > 1 else "kokoro"
    lim = int(sys.argv[2]) if len(sys.argv) > 2 else None
    run_screen(kind, limit=lim)
