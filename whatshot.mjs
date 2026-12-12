// Describe a frame without eyes: what text it drew, where, and how visible; plus the
// primitives the 3D pass put on screen and the colour balance of the result.
//
//   node whatshot.mjs <page.html> <t1> [<t2> …]
//
// Reads the page's own log of what it drew (window.__TEXTS, filled when __LOG_TEXT is
// on), so nothing has to be inferred from pixels - and adds a few pixel facts that the
// log cannot know: how much of the frame is lit, and what colour leads.
import { spawn } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync, readFileSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, dirname, resolve } from 'node:path';
import { pathToFileURL, fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const page = resolve(process.argv[2]);
const times = process.argv.slice(3).map(Number);
const CHROME = [process.env.CHROME, 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'].find(p => p && existsSync(p));
const sleep = ms => new Promise(r => setTimeout(r, ms));

const profile = mkdtempSync(join(tmpdir(), 'what-'));
const proc = spawn(CHROME, ['--headless=new', '--remote-debugging-port=0', '--remote-allow-origins=*', `--user-data-dir=${profile}`,
  '--window-size=1920,1080', '--hide-scrollbars', '--mute-audio', '--ignore-gpu-blocklist', '--enable-gpu-rasterization',
  '--no-first-run', '--no-default-browser-check', '--allow-file-access-from-files', 'about:blank'], { stdio: 'ignore' });
process.on('exit', () => { try { proc.kill(); } catch {} try { rmSync(profile, { recursive: true, force: true, maxRetries: 5 }); } catch {} });

let port = 0, target = null;
for (let i = 0; i < 120 && !port; i++) { try { port = +readFileSync(join(profile, 'DevToolsActivePort'), 'utf8').split('\n')[0]; } catch {} if (!port) await sleep(250); }
for (let i = 0; i < 80 && port && !target; i++) {
  try { target = (await (await fetch(`http://127.0.0.1:${port}/json/list`)).json()).find(t => t.type === 'page'); } catch {}
  if (!target) await sleep(250);
}
const ws = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
let seq = 0; const pending = new Map();
ws.onmessage = e => { const m = JSON.parse(e.data); const p = pending.get(m.id); if (p) { pending.delete(m.id); m.error ? p.rej(new Error(m.error.message)) : p.res(m.result); } };
const send = (method, params = {}) => new Promise((res, rej) => { const id = ++seq; pending.set(id, { res, rej }); ws.send(JSON.stringify({ id, method, params })); });
const evaluate = async expression => {
  const r = await send('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true });
  if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text);
  return r.result.value;
};
// a frame whose draw() throws is a failed frame: say so in the form the gate reads
process.on('uncaughtException', e => { console.log('  ! draw() threw: ' + String(e.message || e).split('\n')[0]); process.exit(2); });
await send('Page.enable'); await send('Runtime.enable');
await send('Page.navigate', { url: pathToFileURL(page).href + '?export=1' });
let ready = false;
for (let i = 0; i < 480 && !ready; i++) { await sleep(500); try { ready = await evaluate("typeof window.__frame === 'function' && window.__ready()"); } catch {} }
if (!ready) throw new Error('the page did not get ready');

for (const t of times) {
  const r = await evaluate(`(() => {
    window.__TEXTS.length = 0; window.__LOG_TEXT = true;
    __frame(${t}, 30);
    window.__LOG_TEXT = false;
    // pixel facts from the canvas
    const d = ctx.getImageData(0, 0, W, H).data; let lit = 0, r = 0, g = 0, b = 0, n = 0;
    for (let i = 0; i < d.length; i += 16) { const l = .2126 * d[i] + .7152 * d[i + 1] + .0722 * d[i + 2]; if (l > 40) { lit++; r += d[i]; g += d[i + 1]; b += d[i + 2]; n++; } }
    const sc = SC.find(s => ${t} >= s.t0 && ${t} < s.t0 + s.d) || SC[SC.length - 1];
    return { texts: window.__TEXTS.slice(), lit: 100 * lit / (d.length / 16), colour: n ? [r / n, g / n, b / n].map(Math.round) : [0, 0, 0], scene: sc.key, lt: +(${t} - sc.t0).toFixed(2), wide: !!sc.wide };
  })()`);
  // overlaps between text boxes, and anything off the frame
  const T = r.texts, issues = [];
  for (const x of T) {
    if (x.x < -4 || x.x + x.w > 1924 || x.y < -4 || x.y + x.h > 1084) issues.push(`off frame: "${x.s}" at (${x.x},${x.y}) ${x.w}x${x.h}`);
  }
  for (let i = 0; i < T.length; i++) for (let j = i + 1; j < T.length; j++) {
    const a = T[i], b = T[j];
    const ox = Math.min(a.x + a.w, b.x + b.w) - Math.max(a.x, b.x), oy = Math.min(a.y + a.h, b.y + b.h) - Math.max(a.y, b.y);
    if (ox > 6 && oy > 6 && a.s !== b.s) issues.push(`overlap: "${a.s}" and "${b.s}" (${ox}x${oy} px)`);
  }
  // a text in the subtitle band that is not the subtitle (it would fight it)
  const isSub = x => x.y > 920 && x.y < 1010 && (x.size === 38 || x.size === 20) && /#e9eef5|#8595ab/.test(x.color);
  for (const x of T) if (x.y > 890 && x.y < 1000 && x.h < 46 && x.s.length > 14 && !isSub(x)) issues.push(`in the subtitle band: "${x.s}"`);
  // the chapter tag's corner (x 84-520, y 60-140) is reserved; so is the top 92 rows under cinema bars
  for (const x of T) if (r.wide && x.y < 92) issues.push(`under a cinema bar: "${x.s}" at y=${x.y}`);
  const isTag = x => x.y < 150 && x.x < 540 && x.size >= 15 && x.size <= 44 && (x.s.length <= 14);
  if (!r.wide) for (const x of T) if (x.x < 540 && x.y < 150 && !isTag(x)) issues.push(`in the chapter tag's corner: "${x.s}"`);
  // a text behind the HUD panel column (x >= 1340) on a scene that has a panel
  const hasPanel = T.some(x => /[A-Z]{3,}/.test(x.s) && x.x >= 1340 && x.y < 200);
  if (hasPanel) for (const x of T) if (x.x + x.w > 1340 && x.x < 1340 && x.h >= 20 && !isSub(x)) issues.push(`runs under the panel: "${x.s}"`);

  console.log(`\n=== t = ${t} s   scene ${r.scene}, ${r.lt} s in${r.wide ? ' (cinema bars)' : ''}   lit ${r.lit.toFixed(1)} %   mean colour of what is lit ${r.colour.join(',')} ===`);
  for (const x of T.slice().sort((a, b) => a.y - b.y || a.x - b.x))
    console.log(`  ${x.alpha.toFixed(2)}  ${String(x.size).padStart(3)}px  (${String(x.x).padStart(4)},${String(x.y).padStart(4)}) ${String(x.w).padStart(4)}x${String(x.h).padStart(3)}  ${x.color.padEnd(7)}  ${x.s}`);
  if (issues.length) { console.log('  ! ' + issues.join('\n  ! ')); }
  writeFileSync(join(here, 'shots', 'whatshot.json'), JSON.stringify({ t, ...r }, null, 1));
}
ws.close(); proc.kill(); process.exit(0);
