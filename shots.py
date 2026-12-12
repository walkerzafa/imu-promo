"""Render a few frames of a scene and tile them into contact sheets, to check what it looks like.

    python shots.py --scenes astar --at 3,9,15,22,27,33        local times (seconds into that scene)
    python shots.py --scenes astar --at 3,9 --abs              the numbers are absolute film times
    python shots.py --scenes astar,rrt --cues 0,2,4            the start of those narration lines, in every scene
    python shots.py --at 100,200 --all                         absolute times through the whole film

--at / --cues need exactly one scene in --scenes (the times are relative to it); with --cues an
optional "+1.5" after an index adds that many seconds. The page is built with only the scenes
named, into preview_<scenes>.html, so one scene can be checked while others are unfinished.

Frames come out of export.mjs (--shots), six to a sheet of 1920 x 720 in shots/.
"""
import glob
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
args = sys.argv[1:]


def opt(name, default=None):
    return args[args.index(name) + 1] if name in args else default


PY = sys.executable
NODE = os.environ.get('NODE') or r'C:\Users\Polaris\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\node\bin\node.exe'
FFMPEG = os.path.join(os.path.dirname(HERE), 'tools', 'ffmpeg', 'ffmpeg.exe')
scenes = opt('--scenes', opt('--only'))
per = int(opt('--per', '6'))

cmd = [PY, os.path.join(HERE, 'build_page.py')]
if scenes:
    cmd += ['--only', scenes]
page = 'preview_' + scenes.replace(',', '-') + '.html' if scenes else 'promo.html'
cmd += ['--out', page]
subprocess.run(cmd, cwd=HERE, check=True)

tl = json.load(open(os.path.join(HERE, 'timeline.json'), encoding='utf-8'))
keys = scenes.split(',') if scenes else list(tl['scenes'])
if opt('--cues') is not None:
    assert len(keys) == 1, '--cues needs exactly one scene in --scenes'
    st = tl['scenes'][keys[0]]['start']
    narr = json.load(open(os.path.join(HERE, 'narration.json'), encoding='utf-8'))
    lines = next(s['lines'] for s in narr['scenes'] if s['id'] == keys[0])
    times = []
    for item in opt('--cues').split(','):
        i, _, plus = item.partition('+')
        times.append(lines[int(i)]['t'] + (float(plus) if plus else 0))
elif opt('--at') is not None:
    rel = [float(v) for v in opt('--at').split(',')]
    if opt('--abs') is not None:
        times = rel
    else:
        assert len(keys) == 1, '--at needs exactly one scene in --scenes'
        times = [tl['scenes'][keys[0]]['start'] + v for v in rel]
else:
    raise SystemExit('give --at or --cues')

SDIR = os.path.join(HERE, 'shots', scenes.replace(',', '-') if scenes else 'all')   # one folder per scene, so several can be checked at once
for f in glob.glob(os.path.join(SDIR, '*.jpg')):
    os.remove(f)
run = subprocess.run([NODE, os.path.join(HERE, 'export.mjs'), '--page', page, '--shots', ','.join(f'{t:.3f}' for t in times), '--shotsdir', SDIR],
                     cwd=HERE, capture_output=True, text=True, encoding='utf-8', errors='replace')
print([l for l in run.stdout.splitlines() if 'renderer' in l or 'wrote' in l] or run.stdout[-600:])
if run.returncode != 0:
    print(run.stdout[-3000:]); print(run.stderr[-3000:]); raise SystemExit(run.returncode)

frames = sorted(glob.glob(os.path.join(SDIR, 't*.jpg')))
sheets = []
for s in range(0, len(frames), per):
    group = frames[s:s + per]
    cols = 3 if len(group) > 2 else len(group)
    rows = (len(group) + cols - 1) // cols
    inputs = sum([['-i', f] for f in group], [])
    # concat the frames into one stream, then tile them into a grid: simpler and far more
    # reliable than a chain of hstack/vstack with mixed sizes
    chain = ''.join(f'[{i}:v]' for i in range(len(group)))
    fc = f'{chain}concat=n={len(group)}:v=1:a=0,scale=640:360,tile={cols}x{rows}:padding=0:margin=0'
    out = os.path.join(SDIR, f'sheet_{len(sheets) + 1:02d}.jpg')
    r = subprocess.run([FFMPEG, '-hide_banner', '-loglevel', 'error', '-y', *inputs, '-filter_complex', fc, '-frames:v', '1', '-q:v', '3', out],
                       capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stderr[-800:]); raise SystemExit(r.returncode)
    sheets.append(out)
for s in range(0, len(frames), per):
    print(os.path.join('shots', os.path.basename(SDIR), os.path.basename(sheets[s // per])), ' <- t =', ', '.join(os.path.basename(f)[1:-4] for f in frames[s:s + per]))
