"""Check every scene at once: render one frame at each narration line and tile them.

    python batch_check.py                     all scenes
    python batch_check.py rrt minco           only these
    python batch_check.py --every 2           every second line instead of every line

One Chrome instance renders all the frames (the page is built with every scene), and each
scene gets a contact sheet in shots/all/<scene>.jpg. This is the quickest way to see the
whole film without rendering it.
"""
import glob
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
args = sys.argv[1:]
PY = sys.executable
NODE = os.environ.get('NODE') or r'C:\Users\Polaris\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\node\bin\node.exe'
FFMPEG = os.path.join(os.path.dirname(HERE), 'tools', 'ffmpeg', 'ffmpeg.exe')
step = int(args[args.index('--every') + 1]) if '--every' in args else 1
only = [a for a in args if not a.startswith('--') and not a.isdigit()]

subprocess.run([PY, os.path.join(HERE, 'build_page.py')], cwd=HERE, check=True)
narr = json.load(open(os.path.join(HERE, 'narration.json'), encoding='utf-8'))
out = os.path.join(HERE, 'shots', 'all')
os.makedirs(out, exist_ok=True)
for f in glob.glob(os.path.join(out, '*.jpg')):
    os.remove(f)

times, tags = [], []
for sc in narr['scenes']:
    if only and sc['id'] not in only:
        continue
    for i, ln in enumerate(sc['lines']):
        if i % step:
            continue
        # the line times in narration.json are already absolute
        t = ln['t'] + min(1.4, ln['dur'] * .45)
        times.append(t)
        tags.append((sc['id'], i, t))

print(f'{len(times)} frames')
run = subprocess.run([NODE, os.path.join(HERE, 'export.mjs'), '--page', 'promo.html', '--shots',
                      ','.join(f'{t:.3f}' for t in times), '--shotsdir', out],
                     cwd=HERE, capture_output=True, text=True, encoding='utf-8', errors='replace')
print([l for l in run.stdout.splitlines() if 'renderer' in l or 'wrote' in l])
if run.returncode != 0:
    print(run.stdout[-3000:]); print(run.stderr[-3000:]); raise SystemExit(run.returncode)

frames = sorted(glob.glob(os.path.join(out, 't*.jpg')))
by_scene = {}
for (sid, i, t), fr in zip(tags, frames):
    by_scene.setdefault(sid, []).append((i, t, fr))
for sid, items in by_scene.items():
    per = 6
    for k in range(0, len(items), per):
        group = items[k:k + per]
        cols = 3 if len(group) > 2 else len(group)
        rows = (len(group) + cols - 1) // cols
        chain = ''.join(f'[{j}:v]' for j in range(len(group)))
        fc = f'{chain}concat=n={len(group)}:v=1:a=0,scale=640:360,tile={cols}x{rows}:padding=0:margin=0'
        cmd = [FFMPEG, '-hide_banner', '-loglevel', 'error', '-y']
        for _, _, fr in group:
            cmd += ['-i', fr]
        outp = os.path.join(out, f'{sid}{"_" + str(k // per + 1) if len(items) > per else ""}.jpg')
        cmd += ['-filter_complex', fc, '-frames:v', '1', '-q:v', '3', outp]
        subprocess.run(cmd, check=True)
        print(outp, '<-', ', '.join(f'{sid}[{i}]@{t:.1f}s' for i, t, _ in group))
