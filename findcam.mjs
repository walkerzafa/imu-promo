// Find camera parameters that put the airframe where the layout wants it. The projection
// is T3's own: try a grid of (target height, pitch, distance) and report where the body
// centre and the top of its z axis land on screen.
import { spawn } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync, readFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, dirname, resolve } from 'node:path';
import { pathToFileURL, fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const page = resolve(process.argv[2] || 'preview_open.html');
const CHROME = [process.env.CHROME, 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe'].find(p => p && existsSync(p));
const sleep = ms => new Promise(r => setTimeout(r, ms));
const profile = mkdtempSync(join(tmpdir(), 'cam-'));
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

const r = await evaluate(`(() => {
  const FL = RUN.flight, P = FL.p[0], R = FL.R[0], D2R = Math.PI / 180, out = [];
  const top = T3.add(P, [R[6] * 1.05, R[7] * 1.05, R[8] * 1.05]);     // the top of the body's z axis
  const tip = T3.add(P, [0, 0, .95]);                                   // the tip of the force vector
  for (const tz of [-0.6, -0.9, -1.2]) for (const pitch of [20, 26, 32]) for (const dist of [7, 8.5, 10]) {
    T3.orbit([P[0], P[1], P[2] + tz], dist, -64 * D2R, pitch * D2R, 34);
    const c = T3.proj(P), t = T3.proj(top), f = T3.proj(tip);
    out.push({ tz, pitch, dist, body: [Math.round(c[0]), Math.round(c[1])], ztop: Math.round(t[1]), force: Math.round(f[1]) });
  }
  return out;
})()`);
console.log('target-height  pitch  dist   body centre     top of z axis   tip of the force   (screen y; the cinema bar ends at 92)');
for (const row of r) console.log(`     ${row.tz.toFixed(1).padStart(5)}    ${String(row.pitch).padStart(3)}   ${String(row.dist).padStart(4)}      (${row.body[0]},${row.body[1]})          ${String(row.ztop).padStart(5)}             ${String(row.force).padStart(5)}      ${row.ztop > 150 && row.body[1] > 280 && row.body[1] < 420 ? ' <- fits' : ''}`);
ws.close(); proc.kill(); process.exit(0);
