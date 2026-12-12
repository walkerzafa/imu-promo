// What colours lead a frame? Count the pixels that are clearly of each of the film's
// meaning-bearing colours, and the greys, so that a frame's colour balance can be judged
// without seeing it: this film should be led by cyan (the gyro) and amber (the
// accelerometer), with the greys of text and airframe well behind.
import { spawn } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync, readFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, dirname, resolve } from 'node:path';
import { pathToFileURL, fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const page = resolve(process.argv[2]);
const times = process.argv.slice(3).map(Number);
const CHROME = [process.env.CHROME, 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'].find(p => p && existsSync(p));
const sleep = ms => new Promise(r => setTimeout(r, ms));
const profile = mkdtempSync(join(tmpdir(), 'hue-'));
const proc = spawn(CHROME, ['--headless=new', '--remote-debugging-port=0', '--remote-allow-origins=*', `--user-data-dir=${profile}`,
  '--window-size=1920,1080', '--hide-scrollbars', '--mute-audio', '--ignore-gpu-blocklist', '--no-first-run', '--no-default-browser-check',
  '--allow-file-access-from-files', 'about:blank'], { stdio: 'ignore' });
process.on('exit', () => { try { proc.kill(); } catch {} try { rmSync(profile, { recursive: true, force: true, maxRetries: 5 }); } catch {} });
let port = 0, target = null;
for (let i = 0; i < 120 && !port; i++) { try { port = +readFileSync(join(profile, 'DevToolsActivePort'), 'utf8').split('\n')[0]; } catch {} if (!port) await sleep(250); }
for (let i = 0; i < 80 && port && !target; i++) { try { target = (await (await fetch(`http://127.0.0.1:${port}/json/list`)).json()).find(t => t.type === 'page'); } catch {} if (!target) await sleep(250); }
const ws = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
let seq = 0; const pending = new Map();
ws.onmessage = e => { const m = JSON.parse(e.data); const p = pending.get(m.id); if (p) { pending.delete(m.id); m.error ? p.rej(new Error(m.error.message)) : p.res(m.result); } };
const send = (method, params = {}) => new Promise((res, rej) => { const id = ++seq; pending.set(id, { res, rej }); ws.send(JSON.stringify({ id, method, params })); });
const evaluate = async expression => { const r = await send('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true }); if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text); return r.result.value; };
await send('Page.enable'); await send('Runtime.enable');
await send('Page.navigate', { url: pathToFileURL(page).href + '?export=1' });
let ready = false;
for (let i = 0; i < 480 && !ready; i++) { await sleep(500); try { ready = await evaluate("typeof window.__frame === 'function' && window.__ready()"); } catch {} }

for (const t of times) {
  const r = await evaluate(`(() => {
    __frame(${t}, 30);
    const d = ctx.getImageData(0, 0, W, H).data;
    const c = { cyan: 0, amber: 0, green: 0, violet: 0, red: 0, grey: 0, warmWhite: 0 };
    let n = 0;                                                     // the pixels actually sampled
    let lit = 0, sum = [0, 0, 0];
    for (let i = 0; i < d.length; i += 8) {                          // every other pixel
      const r = d[i], g = d[i + 1], b = d[i + 2], l = .2126 * r + .7152 * g + .0722 * b;
      n++;
      if (l < 28) continue;
      lit++; sum[0] += r; sum[1] += g; sum[2] += b;
      const mx = Math.max(r, g, b), mn = Math.min(r, g, b), sat = (mx - mn) / Math.max(1, mx);
      if (sat < .12) { c.grey++; continue; }
      // hue
      const h = ((r === mx ? (g - b) / (mx - mn) : g === mx ? 2 + (b - r) / (mx - mn) : 4 + (r - g) / (mx - mn)) * 60 + 360) % 360;
      if (h >= 165 && h < 215) c.cyan++;
      else if (h >= 25 && h < 58) c.amber++;
      else if (h >= 95 && h < 165) c.green++;
      else if (h >= 215 && h < 300) c.violet++;
      else if (h < 25 || h >= 300) c.red++;
      else c.warmWhite++;
    }
    const pc = k => (100 * k / n).toFixed(2);
    return { lit: 100 * lit / n, mean: sum.map(v => Math.round(v / Math.max(1, lit))), cyan: pc(c.cyan), amber: pc(c.amber), green: pc(c.green), violet: pc(c.violet), red: pc(c.red), grey: pc(c.grey) };
  })()`);
  console.log(`t=${t}: lit ${r.lit.toFixed(2)} % of the frame   mean colour ${r.mean.join(',')}   as a share of the whole frame:  cyan ${r.cyan} %  amber ${r.amber} %  green ${r.green} %  violet ${r.violet} %  red ${r.red} %  grey ${r.grey} %`);
}
ws.close(); proc.kill(); process.exit(0);
