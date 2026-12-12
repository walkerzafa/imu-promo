// ======================================================================== timeline
// The scenes are already on the timeline (their t0 and d come from timeline.json). What is
// left is to pick the scene for a moment, draw it, and put the chapter tag, the subtitles
// and the letterbox on top.
SC.sort((a, b) => a.t0 - b.t0);
const SUBS = NARR.lines.map(l => ({ a: l.t, b: l.t + l.dur, zh: l.zh, en: l.en }));
const HITS = TLB.hits || [];                           // chapter starts, for a small camera kick
const sceneAt = t => { let sc = SC[0]; for (const s of SC) if (t >= s.t0) sc = s; return sc; };
const NO_CAM = { x: 0, y: 0, z: 1 };

function drawLayer(t, jx, jy) {
  t = clamp(t, 0, TOTAL - 1e-3);
  const sc = sceneAt(t), lt = t - sc.t0;
  CUR = sc;
  ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.globalAlpha = 1; ctx.globalCompositeOperation = 'source-over'; ctx.filter = 'none';
  ctx.fillStyle = '#000'; ctx.fillRect(0, 0, W, H);
  let shake = 0;
  for (const [th, k] of HITS) if (t >= th && t < th + 1.2) shake += 7 * k * Math.exp(-(t - th) * 7);
  const cam = sc.cam ? sc.cam(lt, sc.d) : NO_CAM;
  ctx.save();
  ctx.translate(W / 2 + jx + (cam.x || 0) + (shake > .3 ? Math.sin(t * 91) * shake : 0), H / 2 + jy + (cam.y || 0) + (shake > .3 ? Math.cos(t * 73) * shake : 0));
  ctx.scale(cam.z || 1, cam.z || 1); ctx.translate(-W / 2, -H / 2);
  sc.draw(lt, sc.d, t);
  ctx.restore();
  const fade = 1 - win(lt, 0, sc.d, sc.fi ?? .45, sc.fo ?? .45);
  if (fade > 0) { ctx.fillStyle = `rgba(0,0,0,${fade})`; ctx.fillRect(0, 0, W, H); }
}

// the chapter tag, top left, for the first seconds of a chapter
function chapter(sc, lt) {
  if (!sc.ch) return;
  const a = win(lt, .5, 5.5, .6, .9); if (a <= 0) return;
  const [n, zh, en] = sc.ch, x = 84, y = 96, slide = (1 - eout(clamp((lt - .5) / .8))) * -30;
  ctx.font = `800 44px ${F_EN}`; const nw = ctx.measureText(n).width;
  text(n, x + slide, y, { font: F_EN, weight: 800, size: 44, color: C.gyro, alpha: a, align: 'left' });
  ctx.save(); ctx.globalAlpha = a; ctx.fillStyle = C.gyro; ctx.fillRect(x + nw + 20 + slide, y - 26, 3, 52); ctx.restore();
  text(zh, x + nw + 42 + slide, y - 7, { size: 36, weight: 700, color: C.ink, alpha: a, align: 'left' });
  text(en, x + nw + 44 + slide, y + 31, { font: F_EN, size: 15, weight: 600, ls: 5, color: C.dim, alpha: a, align: 'left' });
}

// subtitles: the Chinese line over a short English gloss, as a documentary lower third
function subtitles(T) {
  for (const s of SUBS) {
    if (T < s.a - .25 || T > s.b + .45) continue;
    const a = win(T, s.a - .12, s.b + .18, .18, .22); if (a <= 0) continue;
    const y = 962;
    ctx.save(); ctx.globalAlpha = a * .7; ctx.strokeStyle = C.gyro; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(W / 2 - 300, y - 46); ctx.lineTo(W / 2 - 268, y - 46); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(W / 2 + 268, y - 46); ctx.lineTo(W / 2 + 300, y - 46); ctx.stroke();
    ctx.restore();
    text(s.zh, W / 2, y, { size: 38, weight: 700, color: C.ink, alpha: a, glow: 'rgba(0,0,0,.94)', blur: 10, ls: 1.5 });
    text(s.en, W / 2, y + 45, { font: F_EN, size: 20, weight: 500, ls: .4, color: C.dim, alpha: a * .9, glow: 'rgba(0,0,0,.9)', blur: 6 });
  }
}

// a cinema bar comes in for the scenes marked `wide` (the cold open, the title, the finale)
function letterbox(T) {
  const sc = sceneAt(T), lt = T - sc.t0;
  const w = win(lt, 0, sc.d, .9, .9), k = sc.wide ? w : 1 - w;
  const lb = 92 * k;
  if (lb > .5) { ctx.fillStyle = '#000'; ctx.fillRect(0, 0, W, lb); ctx.fillRect(0, H - lb, W, lb); }
}

function overlays(T) {
  letterbox(T);
  const sc = sceneAt(T); chapter(sc, T - sc.t0);
  subtitles(T);
  let flash = 0;
  for (const [th, k] of HITS) if (T >= th && T < th + 1.2) flash += .12 * k * Math.exp(-(T - th) * 6);
  if (flash > .01) { ctx.fillStyle = `rgba(255,248,235,${Math.min(.5, flash)})`; ctx.fillRect(0, 0, W, H); }
}

const SHUTTER = .5, JIT = [[.5, .5], [.25, .75], [.75, .25], [.125, .625], [.625, .125], [.375, .375], [.875, .875], [.0625, .5625]];
function frame(T, fps = 30, samples = 1) {
  T = clamp(T, 0, TOTAL - 1e-3);
  const sc = sceneAt(T), K = samples > 1 ? Math.max(1, sc.mb ?? 1) : 1;     // motion blur only where a scene asks for it
  for (let k = 0; k < K; k++) {
    let tk = K > 1 ? Math.max(0, T + ((k + .5) / K - .5) * SHUTTER / fps) : T;
    if (sceneAt(tk) !== sc || (sc.shot && sc.shot(tk - sc.t0) !== sc.shot(T - sc.t0))) tk = T;
    drawLayer(tk, K > 1 ? JIT[k][0] - .5 : 0, K > 1 ? JIT[k][1] - .5 : 0);
    accumulate(k, K);
  }
  post(T, { ...GRADE, ...(sc.bloom ? { bloom: GRADE.bloom * sc.bloom } : {}), ...(sc.grade || {}) });
  ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.globalAlpha = 1; ctx.globalCompositeOperation = 'copy'; ctx.drawImage(glc, 0, 0); ctx.globalCompositeOperation = 'source-over';
  overlays(T);
}

// ======================================================================== fonts, playback, export hooks
let fontsReady = false;
const SRC = document.scripts[document.scripts.length - 1].textContent;
const CHARS = [...new Set(SRC.replace(/[\x00-\x7f]/g, ''))].join('') + 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
Promise.all([
  ...['400', '500', '700', '900'].map(w => document.fonts.load(`${w} 40px "Noto Sans SC"`, CHARS)),
  ...['400', '600', '800'].map(w => document.fonts.load(`${w} 40px "Inter"`, CHARS)),
  ...['400', '600'].map(w => document.fonts.load(`${w} 40px "JetBrains Mono"`, CHARS)),
]).catch(() => {}).then(() => document.fonts.ready).then(() => { fontsReady = true; const l = document.getElementById('load'); if (l) l.textContent = '字体已就绪 · 建议全屏观看（F）'; frame(0); });
setTimeout(() => { fontsReady = true; }, 15000);

window.__ready = () => fontsReady;
window.__frame = (t, fps = 30) => { frame(t, fps, 3); return cv.toDataURL('image/jpeg', .93); };
window.__duration = TOTAL;
// sound-effect cues for music.py: a scene lists { k, off, dur, name }; k is the index of a
// narration line, off shifts the cue in seconds, dur puts it at the end of the line
window.__cues = () => SC.flatMap(s => (s.sfx || []).map(c => {
  if (Array.isArray(c)) return { t: +(s.t0 + c[0]).toFixed(4), name: c[1], ...(c[2] || {}) };
  const l = s.lines[c.k];
  return { t: +(s.t0 + (c.off || 0) + (c.dur && l ? l.dur : 0) + (l ? l.t - s.t0 : 0)).toFixed(4), name: c.name, ...(c.o || {}) };
})).sort((a, b) => a.t - b.t);

const au = document.getElementById('au');
// the soundtrack already carries the narration mixed over the music
au.src = (window.EMBED && window.EMBED.audio) ? 'data:audio/mp4;base64,' + window.EMBED.audio : 'soundtrack.m4a';
if (EXPORT) { document.getElementById('start').remove(); document.getElementById('ui').remove(); }
else {
  let playing = false, clock0 = 0, useAudio = true, hideT = 0;
  const ui = document.getElementById('ui'), pp = document.getElementById('pp'), fill = document.getElementById('fill'), tm = document.getElementById('tm');
  document.getElementById('dur').textContent = `${Math.floor(TOTAL / 60)}:${String(Math.round(TOTAL % 60)).padStart(2, '0')}`;
  const now = () => useAudio ? au.currentTime : (performance.now() - clock0) / 1000;
  function loop() {
    const T = now(); frame(T);
    fill.style.width = (T / TOTAL * 100) + '%'; tm.textContent = `${Math.floor(T / 60)}:${String(Math.floor(T % 60)).padStart(2, '0')}`;
    if (T >= TOTAL - .05) { playing = false; pp.textContent = '▶'; }
    if (playing) requestAnimationFrame(loop);
  }
  function play() {
    playing = true; pp.textContent = '❚❚';
    au.play().catch(() => { useAudio = false; clock0 = performance.now() - au.currentTime * 1000; });
    requestAnimationFrame(loop);
  }
  function pause() { playing = false; pp.textContent = '▶'; au.pause(); }
  document.getElementById('go').onclick = () => { document.getElementById('start').remove(); if (au.currentTime >= TOTAL - .1) au.currentTime = 0; play(); poke(); };
  pp.onclick = () => playing ? pause() : play();
  document.getElementById('bar').onclick = e => {
    const r = e.currentTarget.getBoundingClientRect();
    au.currentTime = clamp((e.clientX - r.left) / r.width) * TOTAL;
    if (!useAudio) clock0 = performance.now() - au.currentTime * 1000;
    if (!playing) frame(au.currentTime);
  };
  document.getElementById('fs').onclick = () => document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
  function poke() { ui.classList.remove('hide'); clearTimeout(hideT); hideT = setTimeout(() => ui.classList.add('hide'), 2200); }
  addEventListener('mousemove', poke);
  addEventListener('keydown', e => {
    if (document.getElementById('start')) return;
    if (e.code === 'Space') { e.preventDefault(); playing ? pause() : play(); }
    if (e.code === 'KeyF') document.getElementById('fs').click();
    if (e.code === 'ArrowRight' || e.code === 'ArrowLeft') {
      au.currentTime = clamp(au.currentTime + (e.code === 'ArrowRight' ? 5 : -5), 0, TOTAL);
      if (!useAudio) clock0 = performance.now() - au.currentTime * 1000;
      if (!playing) frame(au.currentTime);
    }
    poke();
  });
}
