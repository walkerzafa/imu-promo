"""Choose the narrator by measurement, not by ear.

    python eval.py screen            every Mandarin speaker of the model reads one sentence
    python eval.py shortlist 10      the best 10 of the screen read a dozen lines each
    python eval.py ab                one sentence from each of the shortlist, for a human to compare

Nobody working on this film can listen to the output, so every number here is something a
machine can see twice and agree with:

  syllable error rate   the synthesis is transcribed by an independent speech recogniser
                        (Paraformer) and compared with the text syllable by syllable, with
                        tones. This is the intelligibility check and it is the first gate: a
                        voice that garbles words is out whatever it scores elsewhere. It is
                        counted in syllables rather than characters because the recogniser
                        cannot tell 成形 from 成型, and that is its problem, not the speaker's.
  DNSMOS                a no-reference audio quality model (Microsoft): overall, speech and
                        background-noise scores between 1 and 5.
  pitch                 mean and spread of the fundamental frequency over voiced frames
  pace                  characters a second; real-time factor of the synthesis

Results are written next to this file after every few speakers, so an interrupted run loses
little. tts_engine.py names the winner; change DEFAULT_VOICE there to override it.
"""
import json
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from common import (ASR, DNSMOS, LIDAR_TTSLIBS, all_lines, cer, f0_stats, levenshtein, n_chars,  # noqa: E402
                    normalize, trim, write_wav)
if os.path.isdir(LIDAR_TTSLIBS) and LIDAR_TTSLIBS not in sys.path:
    sys.path.insert(0, LIDAR_TTSLIBS)
from pypinyin import Style, lazy_pinyin  # noqa: E402

AB_TEXT = "搜索找路，优化成形，滚动时域应对意外。"
SCREEN = os.path.join(HERE, "screen_kokoro.json")
SHORT = os.path.join(HERE, "shortlist.json")
SAMPLES = os.path.join(os.path.dirname(HERE), "voice_samples")


def syllables(s, tone=True):
    return lazy_pinyin(normalize(s), style=Style.TONE3 if tone else Style.NORMAL, errors="default")


def ser(ref, hyp, tone=True):
    a, b = syllables(ref, tone), syllables(hyp, tone)
    return levenshtein(a, b) / max(1, len(a))


def measure(text, x, sr, asr, dnsmos, synth_s):
    txt = asr.transcribe(x, sr)
    xt = trim(x, sr)
    f0 = f0_stats(xt, sr)
    m = dnsmos.score(x, sr)
    dur = len(xt) / sr
    return {"asr": txt, "ser": round(ser(text, txt), 4), "ser_toneless": round(ser(text, txt, False), 4),
            "cer": round(cer(text, txt), 4), "dur": round(dur, 3), "rtf": round(synth_s / max(dur, .01), 3),
            "cps": round(n_chars(text) / max(dur, .01), 2),
            "f0": round(f0.get("f0_mean_hz", 0), 1), "f0_std": round(f0.get("semitone_std", 0), 2),
            "ovrl": m["OVRL"], "sig": m["SIG"], "bak": m["BAK"]}


def kokoro():
    from engines import KOKORO_ZH, KokoroVoice
    v = KokoroVoice(3)
    return v, dict(KOKORO_ZH)


def run_screen():
    v, names = kokoro()
    asr, dnsmos, t_all = ASR(), DNSMOS(), time.time()
    rows = []
    print(f"[screen] {len(names)} Mandarin speakers, one sentence each", flush=True)
    for i, (sid, name) in enumerate(names.items()):
        v.sid = sid
        t0 = time.time()
        x = v.synthesize(AB_TEXT, 1.0)
        row = {"sid": sid, "name": name, **measure(AB_TEXT, x, v.sr, asr, dnsmos, time.time() - t0)}
        rows.append(row)
        print(f"  {i + 1:3d}/{len(names)} {name:8s} ser={row['ser']:.3f} cer={row['cer']:.3f} ovrl={row['ovrl']:.2f} "
              f"f0={row['f0']:6.1f}±{row['f0_std']:.2f} cps={row['cps']:.2f} asr={row['asr']}", flush=True)
        if (i + 1) % 10 == 0 or i + 1 == len(names):
            json.dump({"text": AB_TEXT, "done": i + 1, "of": len(names), "rows": rows},
                      open(SCREEN, "w", encoding="utf-8", newline="\n"), ensure_ascii=False, indent=1)
    print(f"[screen] done in {time.time() - t_all:.0f}s", flush=True)
    return rows


LATIN = re.compile(r"[A-Za-z]{2,}")     # a word such as RRT or MINCO; a lone g or h is just a symbol


def hard_lines():
    """One line from every scene, plus the lines with Latin letters or unusual number words."""
    out, seen = [], set()
    for sid, k, zh, en in all_lines():
        first = not any(s == sid for s, _, _, _ in out)
        if (first or LATIN.search(zh) or "七百二十" in zh) and (sid, k) not in seen:
            out.append((sid, k, zh, en))
            seen.add((sid, k))
    return out


def run_shortlist(n):
    v, names = kokoro()
    scr = json.load(open(SCREEN, encoding="utf-8"))["rows"]
    ok = [r for r in scr if r["ser"] <= 0.02] or scr
    ok.sort(key=lambda r: (-r["ovrl"], r["ser"], abs(r["cps"] - 4)))
    pick = ok[:n]
    lines = hard_lines()
    asr, dnsmos = ASR(), DNSMOS()
    out = []
    print(f"[shortlist] {len(pick)} speakers x {len(lines)} lines", flush=True)
    for r in pick:
        v.sid = r["sid"]
        rows, t_all = [], time.time()
        for sid, k, zh, en in lines:
            t0 = time.time()
            x = v.synthesize(zh, 1.0)
            rows.append({"key": sid, "idx": k, "zh": zh, **measure(zh, x, v.sr, asr, dnsmos, time.time() - t0)})
        zh_rows = [q for q in rows if not LATIN.search(q["zh"])]
        err = (levenshtein([s for q in zh_rows for s in syllables(q["zh"])], [s for q in zh_rows for s in syllables(q["asr"])])
               / max(1, sum(len(syllables(q["zh"])) for q in zh_rows)))
        agg = {"sid": r["sid"], "name": r["name"], "ser": round(err, 4),
               "ser_lines": round(sum(q["ser"] for q in zh_rows) / max(1, len(zh_rows)), 4),
               "ovrl": round(sum(q["ovrl"] for q in rows) / len(rows), 3), "sig": round(sum(q["sig"] for q in rows) / len(rows), 3),
               "f0": round(sum(q["f0"] for q in rows) / len(rows), 1), "f0_std": round(sum(q["f0_std"] for q in rows) / len(rows), 2),
               "cps": round(sum(q["cps"] for q in rows) / len(rows), 2), "rtf": round(sum(q["rtf"] for q in rows) / len(rows), 3),
               "bad": [{"zh": q["zh"], "asr": q["asr"], "ser": q["ser"]} for q in rows if q["ser"] > 0], "rows": rows}
        out.append(agg)
        print(f"  {agg['name']:8s} ser={agg['ser']:.3f} ovrl={agg['ovrl']:.2f} f0={agg['f0']:.0f}±{agg['f0_std']:.2f} cps={agg['cps']:.2f} rtf={agg['rtf']:.2f}"
              f"  lines with any error: {len(agg['bad'])}", flush=True)
        json.dump({"lines": [{"key": a, "idx": b, "zh": c} for a, b, c, _ in lines], "speakers": out},
                  open(SHORT, "w", encoding="utf-8", newline="\n"), ensure_ascii=False, indent=1)
    out.sort(key=lambda a: (a["ser"] > 0.02, -a["ovrl"], abs(a["cps"] - 4)))
    print("[shortlist] ranking:", "  ".join(f"{a['name']}(ser {a['ser']:.3f}, ovrl {a['ovrl']:.2f})" for a in out), flush=True)
    return out


def run_ab():
    import numpy as np
    v, names = kokoro()
    sh = json.load(open(SHORT, encoding="utf-8"))["speakers"]
    os.makedirs(SAMPLES, exist_ok=True)
    cn = ["一", "二", "三", "四", "五", "六", "七", "八", "九", "十", "十一", "十二", "十三", "十四", "十五"]
    gap = np.zeros(int(0.45 * v.sr), np.float32)
    whole = []
    for i, s in enumerate(sh):
        v.sid = s["sid"]
        x = v.synthesize(AB_TEXT, 1.0)
        write_wav(os.path.join(SAMPLES, f"{s['name']}.wav"), x, v.sr)
        lab = v.synthesize(f"候选{cn[i]}", 1.0)
        whole += [lab, gap, x, gap]
    write_wav(os.path.join(SAMPLES, "AB_对比.wav"), np.concatenate(whole), v.sr)
    print("[ab] " + "; ".join(f"候选{cn[i]} = {s['name']} (SER {s['ser']:.3f}, DNSMOS {s['ovrl']:.2f})" for i, s in enumerate(sh)), flush=True)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "screen"
    if cmd == "screen":
        run_screen()
    elif cmd == "shortlist":
        run_shortlist(int(sys.argv[2]) if len(sys.argv) > 2 else 10)
    elif cmd == "ab":
        run_ab()
