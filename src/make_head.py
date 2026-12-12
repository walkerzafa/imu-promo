"""One-off: lift the engine head out of the LiDAR film and re-theme it for this one.

    python src/make_head.py          (run from the project directory; needs ../lidar-promo/promo.html)

The result, src/head.html, is now the source of truth for the engine (CSS, markup, the WebGL
post-processing chain, easing and text helpers). This script is kept only to record where it
came from; do not run it after editing head.html by hand.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(HERE, '..', '..', 'lidar-promo', 'promo.html'), encoding='utf-8').read().replace('\r\n', '\n')
L = src.split('\n')
head = '\n'.join(L[:366])          # through glitchText(): CSS, markup, WebGL, easing and text helpers


def rep(a, b, cnt=1):
    global head
    assert head.count(a) == cnt, (head.count(a), a[:70])
    head = head.replace(a, b)


rep('<title>激光雷达的原理 · LiDAR</title>', '<title>无人机轨迹规划 · UAV Trajectory Planning</title>')
rep('family=Noto+Serif+SC:wght@400;700;900&family=Cinzel:wght@400;700&family=Cormorant+Garamond:ital,wght@0,500;1,500&family=Great+Vibes&family=STIX+Two+Text:ital,wght@0,400;1,400&display=block',
    'family=Inter:wght@400;600;800&family=Noto+Sans+SC:wght@400;500;700;900&family=JetBrains+Mono:wght@400;600&display=block')
rep('--fg: #e6f2f8; --gold: #6fe3c4; --dim: rgba(190,215,228,.55);', '--fg: #e9eef5; --gold: #ffb454; --dim: rgba(180,196,214,.6);')
rep('body { font-family: "Noto Serif SC", serif; }', 'body { font-family: "Noto Sans SC", "Inter", sans-serif; }')
rep('background: radial-gradient(ellipse at center, #061a18 0%, #000 70%);', 'background: radial-gradient(ellipse at center, #070c16 0%, #000 70%);')
rep('background: linear-gradient(120deg, #14564c, #7fe8cf 45%, #effffa 50%, #6fd4bb 55%, #12463f);', 'background: linear-gradient(120deg, #7a4a12, #ffc46b 45%, #fff6e0 50%, #ffb454 55%, #6b3f0e);')
rep('font: 700 18px "Noto Serif SC", serif; color: #04140f;', 'font: 700 18px "Noto Sans SC", sans-serif; color: #1a1004;')
rep('font-family: "Cinzel", serif; letter-spacing: .3em; color: #8fbfae;', 'font-family: "Inter", sans-serif; letter-spacing: .3em; color: #8fa2bd;')
rep('#start #hint { color: rgba(140,190,180,.7);', '#start #hint { color: rgba(150,170,200,.7);')
rep('font: 13px "Cinzel", serif; color: #ddd; }', 'font: 13px "Inter", sans-serif; color: #ddd; }')
rep('<h1>激光雷达</h1>', '<h1>无人机轨迹规划</h1>')
rep('<p>HOW LiDAR WORKS</p>', '<p>UAV TRAJECTORY PLANNING</p>')
rep('<span id="dur">5:10</span>', '<span id="dur">0:00</span>')
rep("const W = 1920, H = 1080, BPM = 72, BEAT = 60 / BPM, BAR = BEAT * 4, NBARS = 93, TOTAL = NBARS * BAR;",
    "const W = 1920, H = 1080, BPM = 72, BEAT = 60 / BPM, BAR = BEAT * 4;\nlet NBARS = 1, TOTAL = BAR;          // set from the timeline in registry.js")
rep('''const F_ZH = '"Noto Serif SC", "Source Han Serif SC", "SimSun", serif';
const F_EN = '"Cinzel", "Times New Roman", serif';
const F_IT = '"Cormorant Garamond", "Times New Roman", serif';
const F_MATH = '"STIX Two Text", "Cambria Math", "Times New Roman", serif';
const F_SCRIPT = '"Great Vibes", cursive';
const F_MONO = '"Consolas", "Menlo", monospace';''',
    '''const F_ZH = '"Noto Sans SC", "Microsoft YaHei", sans-serif';
const F_EN = '"Inter", "Noto Sans SC", sans-serif';
const F_MONO = '"JetBrains Mono", "Consolas", monospace';
const F_MATH = '"Inter", "STIX Two Math", "Cambria Math", sans-serif';''')
rep("const GRADE = { bloom: .62, ca: .0018, vig: .52, grain: .035, sat: 1.0, split: .3, tintS: [.86, 1.0, 1.06], tintH: [1.0, 1.03, 1.02] };",
    "const GRADE = { bloom: .5, ca: .0012, vig: .5, grain: .025, sat: 1.0, split: .22, tintS: [.9, 1.0, 1.06], tintH: [1.02, 1.01, .98] };")

# from here on the page is assembled from sources by build_page.py (everything the LiDAR film
# had after line 366 - its narration table, scenes and timeline - is replaced)
head = head + '\n// ---- film sources are inserted here ----\n</script>\n</body>\n</html>\n'
open(os.path.join(HERE, 'head.html'), 'w', encoding='utf-8', newline='\n').write(head)
print('head.html:', len(head.split('\n')), 'lines')
