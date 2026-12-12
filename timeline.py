"""Lay the narration on the film's timeline.

    python timeline.py             measured durations if narration.py has produced them, otherwise estimates
    python timeline.py --draft     always estimate, from the number of characters in each line

Two files come out, and both are inlined into the page by build_page.py:

    narration.json   every line with the absolute time it is spoken at; drives the subtitles,
                     and lets a scene trigger a visual on the exact moment a line starts
    timeline.json    where each scene starts and how long it runs, in whole bars so that the
                     score can put its accents on the chapter changes

A scene is as long as its speech needs plus a lead-in and a tail, rounded up to a bar. Scenes
are contiguous: the dissolve between two of them is the fade at the end of one scene and the
start of the next, so no time is spent on an empty screen.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BPM = 72
BAR = 4 * 60 / BPM
LEAD, GAP, TAIL = 0.6, 0.5, 0.7
PUNCT = '，。：；、？！,.;:?!'


def estimate(zh):
    """Seconds, for a voice that reads about 4.2 characters a second and pauses at punctuation."""
    chars = sum(1 for ch in zh if ch.strip() and ch not in PUNCT)
    return 0.8 + chars / 4.2 + sum(1 for ch in zh if ch in PUNCT) * 0.22


def main():
    draft = '--draft' in sys.argv
    script = json.load(open(os.path.join(HERE, 'script.json'), encoding='utf-8'))
    durs = None
    dpath = os.path.join(HERE, '.narr', 'durs.json')
    if not draft and os.path.exists(dpath):
        durs = json.load(open(dpath, encoding='utf-8'))

    scenes, lines, t = [], [], 0.0
    for sc in script['scenes']:
        ds = []
        for k, ln in enumerate(sc['lines']):
            if durs and sc['id'] in durs and k < len(durs[sc['id']]):
                ds.append(float(durs[sc['id']][k]))
            else:
                ds.append(estimate(ln['zh']))
        need = LEAD + sum(ds) + GAP * (len(ds) - 1) + TAIL
        bars = max(1, int(math.ceil(need / BAR - 1e-6)))
        length = bars * BAR
        slack = length - need                                   # spread the spare time over the pauses
        gap = GAP + (slack / (len(ds) - 1) if len(ds) > 1 else 0)
        out_lines, tt = [], t + LEAD
        for k, ln in enumerate(sc['lines']):
            out_lines.append({'t': round(tt, 3), 'dur': round(ds[k], 3), 'zh': ln['zh'], 'en': ln['en']})
            lines.append({'t': round(tt, 3), 'dur': round(ds[k], 3), 'zh': ln['zh'], 'en': ln['en'],
                          'key': sc['id'], 'scene': len(scenes), 'idx': k})
            tt += ds[k] + gap
        scenes.append({'id': sc['id'], 'chapter': sc['chapter'], 'chapter_zh': sc['chapter_zh'], 'chapter_en': sc['chapter_en'],
                       'title_zh': sc['title_zh'], 'title_en': sc['title_en'],
                       'start': round(t, 3), 'len': round(length, 3), 'bars': bars, 'lines': out_lines})
        t += length

    weight = {'open': .5, 'title': .7, 'finale': .5}
    hits = [[round(s['start'], 3), weight.get(s['id'], .35)] for s in scenes]
    narr = {'total': round(t, 3), 'mode': 'measured' if durs and not draft else 'draft', 'scenes': scenes, 'lines': lines}
    tl = {'total': round(t, 3), 'bars': int(round(t / BAR)), 'bar': BAR, 'mode': narr['mode'], 'hits': hits,
          'scenes': {s['id']: {'start': s['start'], 'len': s['len'], 'bars': s['bars']} for s in scenes}}
    json.dump(narr, open(os.path.join(HERE, 'narration.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    json.dump(tl, open(os.path.join(HERE, 'timeline.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)

    print(f"{'measured' if narr['mode'] == 'measured' else 'draft (estimated from the text)'}: {len(lines)} lines, "
          f"{tl['bars']} bars = {int(t // 60)}:{int(t % 60):02d}")
    for s in scenes:
        print(f"  {s['id']:<9} {s['start']:7.2f}  {s['len']:6.2f} s  {s['bars']:2d} bars  "
              f"speech {sum(l['dur'] for l in s['lines']):5.1f} s  last line ends {s['lines'][-1]['t'] + s['lines'][-1]['dur'] - s['start']:5.1f} s")


if __name__ == '__main__':
    main()
