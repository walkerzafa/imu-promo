"""Check the layout of a scene at every narration line, without looking at a picture.

    python frameshot.py open                 the whole scene, a frame at each line and one between
    python frameshot.py open drift --near    ... and report any problem found

For each frame it reads what the page itself says it drew (every text with its box, from
window.__TEXTS) and the colour balance of the result, then reports:

  - a text that is off the frame, under a cinema bar, or in the chapter tag's corner
  - two texts that overlap
  - a text in the subtitle band that is not the subtitle, or one running under a HUD panel
  - a frame that is too full (over 56 % lit)
  - a frame that is too dark (under 8 % lit; the finished films run 8-52 %) or that has no colour of its own (under
    0.3 % of the frame in any of the film's hues)

The exit code is 1 if anything is reported, so this can gate a scene being accepted.
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.environ.get('NODE') or r'C:\Users\Polaris\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\node\bin\node.exe'


def build(scenes):
    # one page per set of scenes: two gates running at once (a scene author's and the lead's)
    # used to overwrite each other's page, and each read the other's - every frame "dark"
    out = os.path.join(HERE, 'preview_check_' + '_'.join(scenes) + '.html')
    subprocess.run([sys.executable, os.path.join(HERE, 'build_page.py'), '--only', ','.join(scenes), '--out', os.path.basename(out)],
                   cwd=HERE, check=True, capture_output=True)
    return out


def times_of(scene, near=False):
    n = json.load(open(os.path.join(HERE, 'narration.json'), encoding='utf-8'))
    sc = next(s for s in n['scenes'] if s['id'] == scene)
    ts = []
    for k, l in enumerate(sc['lines']):
        # one frame shortly after the line starts (its visual has come in), one at its end
        a = l['t'] + (1.0 if not near else 0.4)
        b = l['t'] + l['dur'] * .85
        ts.append(round(a, 2))
        if b - a > 1.2:
            ts.append(round(b, 2))
    ts.append(round(sc['start'] + sc['len'] - .6, 2))
    return sorted(set(ts))


def what(page, ts):
    r = subprocess.run([NODE, os.path.join(HERE, 'whatshot.mjs'), page] + [str(t) for t in ts],
                       cwd=HERE, capture_output=True, text=True, encoding='utf-8')
    out = r.stdout + r.stderr
    # whatshot stops at a frame whose draw() throws, with the message on a '  ! ' line
    m = [l for l in out.splitlines() if 'draw() threw' in l]
    if m:
        print(f'   the page stopped rendering: {m[0].strip()}')
        out += f'\n=== t = {ts[-1]} s ===\n  ! {m[0].strip()[4:]}\n'
    return out


def hues(page, ts):
    r = subprocess.run([NODE, os.path.join(HERE, 'palette.mjs'), page] + [str(t) for t in ts],
                       cwd=HERE, capture_output=True, text=True, encoding='utf-8')
    out = {}
    for line in r.stdout.splitlines():
        if not line.startswith('t='):
            continue
        t = float(line.split(':')[0][2:])
        lit = float(line.split('lit ')[1].split(' %')[0])
        share = {k: float(v) for k, v in (p.split('=') if '=' in p else p.split(' %')[0].rsplit(' ', 1) for p in []) } if False else None
        hues_ = {}
        for name in ('cyan', 'amber', 'green', 'violet', 'red'):
            hues_[name] = float(line.split(f'{name} ')[1].split(' %')[0])
        out[t] = (lit, hues_)
    return out


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    near = '--near' in sys.argv
    quiet = '--quiet' in sys.argv
    scenes = args or ['open']
    page = build(scenes)
    bad = 0
    for sc in scenes:
        ts = times_of(sc, near)
        text = what(page, ts)
        col = hues(page, ts)
        problems = []
        for block in text.split('=== t = ')[1:]:
            head, _, body = block.partition('\n')
            t = float(head.split(' s')[0])
            for line in body.splitlines():
                if line.startswith('  ! '):
                    problems.append((t, line[4:]))
            lit, h = col.get(t, (0, {}))
            if lit < 8.0:
                problems.append((t, f'too dark: {lit:.2f} % of the frame is lit (the finished films run 8-52 %; 8 is the floor)'))
            if max(h.values(), default=0) < .6:
                problems.append((t, 'no colour of its own: less than 0.6 % of the frame in any of the film hues'))
            if lit > 56:
                problems.append((t, f'too full: {lit:.2f} % of the frame is lit (the finished films run 8-52 %; 56 is the ceiling) - a surface is covering the picture'))
        n = len(ts)
        if problems:
            bad += 1
            print(f'{sc}: {len(problems)} problem(s) in {n} frames')
            for t, p in problems:
                print(f'   t={t:7.2f}   {p}')
        elif not quiet:
            lit = [col[t][0] for t in ts if t in col]
            print(f'{sc}: {n} frames, no layout problems; lit {min(lit):.1f}–{max(lit):.1f} %')
        if '--show' in sys.argv and not quiet:
            print(text)
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
