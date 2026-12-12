"""Assemble the film's page from its sources.

    python build_page.py                       every scene in src/scenes, written to promo.html
    python build_page.py --only gyro,eskf      just those scenes, for working on them alone
    python build_page.py --out preview.html    a different page

The page is one HTML file because the exporter loads it from disk and asks it for frames:

    src/head.html        the engine: canvas, WebGL post-processing, easing and text helpers
    imu-core.js          the sensor, the physics and the estimators; everything the film
                         shows is computed here, once, on load
    src/registry.js      the scene registry, the palette, the narration cues, the HUD vocabulary
    src/tiny3d.js        the software 3D renderer
    src/viz.js           the drawing vocabulary of the film (bodies, axes, plots, traces)
    src/scenes/*.js      one file per group of scenes, in filename order
    src/tail.js          the timeline, subtitles, playback, export hooks

narration.json and timeline.json are inlined, so a scene can time its visuals to the recorded
speech. Run timeline.py first.
"""
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'src')
args = sys.argv[1:]
only = args[args.index('--only') + 1].split(',') if '--only' in args else None
out = os.path.join(HERE, args[args.index('--out') + 1]) if '--out' in args else os.path.join(HERE, 'promo.html')


def read(path):
    with open(path, encoding='utf-8') as f:
        return f.read().replace('\r\n', '\n')


scene_files = sorted(glob.glob(os.path.join(SRC, 'scenes', '*.js')))
if only:
    keep = []
    for p in scene_files:
        keys = re.findall(r"key:\s*'([a-z_]+)'", read(p))
        if any(k in only for k in keys):
            keep.append(p)
    scene_files = keep

page = read(os.path.join(SRC, 'head.html'))
body = '\n\n'.join([
    '// ======================================================================== sensor, physics, estimators',
    read(os.path.join(HERE, 'imu-core.js')),
    '// ======================================================================== scene registry',
    read(os.path.join(SRC, 'registry.js')),
    '// ======================================================================== 3D renderer',
    read(os.path.join(SRC, 'tiny3d.js')),
    '// ======================================================================== drawing vocabulary',
    read(os.path.join(SRC, 'viz.js')),
] + [read(p) for p in scene_files] + [
    '// ======================================================================== timeline',
    read(os.path.join(SRC, 'tail.js')),
])
head, rest = page.split('// ---- film sources are inserted here ----', 1)
out_text = head + body + rest

narr = read(os.path.join(HERE, 'narration.json')).strip()
tl = read(os.path.join(HERE, 'timeline.json')).strip()
out_text = out_text.replace('__NARR_JSON__', narr).replace('__TIMELINE_JSON__', tl)
assert '__NARR_JSON__' not in out_text and '__TIMELINE_JSON__' not in out_text, 'a placeholder was not filled'
open(out, 'w', encoding='utf-8', newline='\n').write(out_text)

keys = re.findall(r"key:\s*'([a-z_]+)'", body)
print(f"wrote {os.path.basename(out)}  ({len(out_text.splitlines())} lines)")
print('scenes:', ' '.join(keys) or '(none)')
