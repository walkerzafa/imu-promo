// ======================================================================== scene registry
// The film is a list of scenes. Each one owns a stretch of the timeline (timeline.json, laid
// out by timeline.py from the measured speech) and draws itself as a pure function of its
// local time lt. Nothing is carried from one frame to the next, so the exporter can render
// frames in any order and every worker draws the same picture.
//
//   scene({ key: 'gyro', ch: ['Ⅱ', '陀螺仪', 'GYROSCOPE'], draw(lt, d, t) { ... } })
//
// Inside draw():
//   cue(k)            seconds from the start of this scene to the moment line k is spoken
//   seg(k)            [start, end] of the time line k is spoken over (up to the next line)
//   ph(k, lt)         0..1, how far lt is into that stretch (eases are up to the scene)
const TLB = __TIMELINE_JSON__;
const NARR = __NARR_JSON__;
window.__NARR__ = NARR; window.__TLB__ = TLB;
TOTAL = NARR.total; NBARS = TLB.bars;
const TL = {};
for (const s of NARR.scenes) TL[s.id] = { start: s.start, len: s.len, bars: s.bars, lines: s.lines };

// every simulation in the film runs once, here, while the page loads: the flight, the
// sensor that measures it, the filters and the estimators. Scenes read RUN; they never
// compute a number of their own that the core could have given them.
const RUN = IMU.buildAll();

// ------------------------------------------------------------------ palette
// Three colours carry the meaning of the film: what the gyro sees (rotation), what the
// accelerometer sees (force), and what an estimator makes of the two.
const C = {
  ink: '#e9eef5', dim: '#8595ab', faint: 'rgba(133,149,171,.34)', line: 'rgba(133,149,171,.24)',
  gyro: '#5ad0e6', gyroHi: '#c2f3fb', acc: '#ffb454', accHi: '#ffe9c2', est: '#b48cff', estHi: '#e3d6ff',
  truth: '#6fe3a0', truthHi: '#c9f7dc', bad: '#ff5c6c', badHi: '#ffc5ca', warn: '#ffd166',
  grid: '#2c6fb0', axis: '#44546e',
  obs: [78, 92, 120], obsEdge: 'rgba(176,196,226,.85)',
  panel: 'rgba(8,13,22,.78)', panelStroke: 'rgba(133,149,171,.34)',
};
// what the colour of a series means, for legends
const LEG = { gyro: ['陀螺仪 · 转动', C.gyro], acc: ['加速度计 · 比力', C.acc], est: ['估计', C.est], truth: ['真值', C.truth], bad: ['误差', C.bad] };

// ------------------------------------------------------------------ scenes
const SC = [];
let CUR = null;
function scene(o) {
  const t = TL[o.key];
  if (!t) throw new Error('no timeline entry for the scene ' + o.key);
  o.t0 = t.start; o.d = t.len; o.lines = t.lines;
  SC.push(o);
  return o;
}
function cue(k, off = 0) {
  const l = CUR.lines[k];
  return (l ? l.t : CUR.t0 + .6 + .5 * k) - CUR.t0 + off;
}
const CUE = cue;
function seg(k, tail = 0) {
  const a = cue(k);
  const b = k + 1 < CUR.lines.length ? cue(k + 1) : CUR.d - .5;
  return [a + tail, Math.max(a + tail + .05, b)];
}
function ph(k, lt, tail = 0) { const [a, b] = seg(k, tail); return clamp((lt - a) / (b - a)); }

// ------------------------------------------------------------------ small drawing helpers
function rr(x, y, w, h, r = 10) {
  ctx.beginPath();
  ctx.moveTo(x + r, y); ctx.lineTo(x + w - r, y); ctx.quadraticCurveTo(x + w, y, x + w, y + r);
  ctx.lineTo(x + w, y + h - r); ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
  ctx.lineTo(x + r, y + h); ctx.quadraticCurveTo(x, y + h, x, y + h - r);
  ctx.lineTo(x, y + r); ctx.quadraticCurveTo(x, y, x + r, y); ctx.closePath();
}
// the faint nebula behind everything; scenes call it first
function bg(lt, amp = .42, tint = [.10, .15, .30]) { glDraw(0, { time: lt, tint, amp }); }
function panel(x, y, w, h, o = {}) {
  const a = o.alpha ?? 1; if (a <= .004) return;
  ctx.save(); ctx.globalAlpha = a;
  rr(x, y, w, h, o.r ?? 12); ctx.fillStyle = o.fill || C.panel; ctx.fill();
  rr(x + .5, y + .5, w - 1, h - 1, (o.r ?? 12) - .5); ctx.strokeStyle = o.stroke || C.panelStroke; ctx.lineWidth = 1; ctx.stroke();
  if (o.title) text(o.title, x + 20, y + 27, { font: F_EN, size: 14, weight: 600, ls: 2.6, color: C.dim, align: 'left' });
  ctx.restore();
}
// a label above a number
function kpi(x, y, label, value, o = {}) {
  const a = o.alpha ?? 1; if (a <= .004) return;
  text(label, x, y, { font: F_ZH, size: o.ls ?? 16, weight: 500, color: o.dim || C.dim, align: o.align || 'left', alpha: a });
  text(value, x, y + (o.gap ?? 34), { font: o.mono === false ? F_EN : F_MONO, size: o.size ?? 32, weight: 600, color: o.color || C.ink, align: o.align || 'left', alpha: a });
  if (o.unit) text(o.unit, x + (o.unitDx ?? 0), y + (o.gap ?? 34), { font: F_EN, size: 15, color: C.dim, align: 'left', alpha: a });
}
// a small pill of text
function tag(x, y, s, o = {}) {
  const a = o.alpha ?? 1; if (a <= .004) return;
  ctx.save(); ctx.globalAlpha = a;
  ctx.font = `${o.weight || 600} ${o.size || 16}px ${o.font || F_EN}`;
  const w = ctx.measureText(s).width + 22, h = (o.size || 16) + 14, x0 = o.align === 'right' ? x - w : o.align === 'center' ? x - w / 2 : x;
  rr(x0, y - h / 2, w, h, h / 2); ctx.fillStyle = o.fill || 'rgba(255,180,84,.14)'; ctx.fill();
  ctx.strokeStyle = o.stroke || o.color || C.acc; ctx.lineWidth = 1; ctx.stroke();
  ctx.restore();
  text(s, x0 + w / 2, y + 1, { font: o.font || F_EN, size: o.size || 16, weight: o.weight || 600, color: o.color || C.acc, alpha: a, ls: o.ls });
}
// horizontal bars: rows of { label, v, max, color, note }
function barsH(x, y, w, rows, o = {}) {
  const rh = o.rh || 44, lw = o.lw || 150, barW = w - lw - (o.rw || 96);
  rows.forEach((r, i) => {
    const yy = y + i * rh, a = (o.alpha ?? 1) * (r.alpha ?? 1); if (a <= .004) return;
    text(r.label, x, yy + 12, { font: F_ZH, size: o.size || 18, weight: 500, color: r.color || C.ink, align: 'left', alpha: a });
    ctx.save(); ctx.globalAlpha = a * .22; ctx.fillStyle = C.dim; rr(x + lw, yy + 4, barW, 16, 8); ctx.fill(); ctx.restore();
    const k = clamp(r.v / (r.max || 1));
    if (k > .003) { ctx.save(); ctx.globalAlpha = a; ctx.fillStyle = r.color || C.acc; rr(x + lw, yy + 4, Math.max(8, barW * k), 16, 8); ctx.fill(); ctx.restore(); }
    text(r.note ?? '', x + w, yy + 12, { font: F_MONO, size: o.num ?? 17, weight: 600, color: C.ink, align: 'right', alpha: a });
  });
}
// a monospaced table whose cells can fade in row by row
function table(x, y, cols, rows, o = {}) {
  const rh = o.rh || 40, a0 = o.alpha ?? 1;
  let cx = x;
  cols.forEach((c, j) => {
    text(c.label, cx, y, { font: F_ZH, size: o.hs || 15, weight: 500, color: C.dim, align: c.align || 'left', alpha: a0 });
    cx += c.w;
  });
  ctx.save(); ctx.globalAlpha = a0 * .5; ctx.strokeStyle = C.faint; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(x, y + 20); ctx.lineTo(cx, y + 20); ctx.stroke(); ctx.restore();
  rows.forEach((r, i) => {
    const a = a0 * (r.alpha ?? 1), yy = y + 20 + rh * (i + .5) + 6; if (a <= .004) return;
    let x2 = x;
    r.cells.forEach((v, j) => {
      const c = cols[j];
      text(String(v), x2 + (c.align === 'right' ? c.w - 24 : c.align === 'center' ? c.w / 2 - 12 : 0), yy,
        { font: c.font || F_MONO, size: c.size || o.fs || 18, weight: c.weight || 500, color: r.color && j === 0 ? r.color : (c.color || C.ink), align: c.align || 'left', alpha: a });
      x2 += c.w;
    });
  });
}
const num = (v, d = 2) => (v === undefined || v === null || !isFinite(v)) ? '—' : (+v).toFixed(d);
const pct = (v, d = 1) => (100 * v).toFixed(d) + '%';
const DEG = 180 / Math.PI;          // the core works in radians and SI; the screen shows degrees
