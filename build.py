"""Bundle the page, the soundtrack and the caption table into one self-contained player.

    python build.py        -> 惯性测量单元.html

The soundtrack is compressed to AAC first: a raw WAV would make the single file
about 90 MB, which is unpleasant to open over a network.
"""
import base64
import json
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
html = open(os.path.join(HERE, 'promo.html'), encoding='utf-8').read()
FFMPEG = os.path.join(os.path.dirname(HERE), 'tools', 'ffmpeg', 'ffmpeg.exe')
if not os.path.exists(FFMPEG):
    FFMPEG = 'ffmpeg'


def b64(path):
    return base64.b64encode(open(path, 'rb').read()).decode('ascii')


embed = {}
# the soundtrack already carries the narration mixed over the music
st = os.path.join(HERE, 'soundtrack.wav')
if os.path.exists(st):
    m4a = os.path.join(HERE, 'soundtrack.m4a')
    if not os.path.exists(m4a) or os.path.getmtime(m4a) < os.path.getmtime(st):
        subprocess.run([FFMPEG, '-y', '-loglevel', 'error', '-i', st,
                        '-c:a', 'aac', '-b:a', '160k', '-ar', '44100', m4a], check=True)
    embed['audio'] = b64(m4a)

# the subtitle timings live in narration.json and must match the recorded speech
narr_json = os.path.join(HERE, 'narration.json')
if os.path.exists(narr_json):
    embed['narration_json'] = json.load(open(narr_json, encoding='utf-8'))

marker = "<script>\n'use strict';"
assert marker in html, 'the page no longer starts its script the way this expects'
html = html.replace(marker, f'<script>window.EMBED = {json.dumps(embed, ensure_ascii=False)};</script>\n' + marker, 1)

out = os.path.join(HERE, '惯性测量单元.html')
open(out, 'w', encoding='utf-8', newline='\n').write(html)
print(f'wrote {out}  ({os.path.getsize(out) / 1e6:.1f} MB)')
