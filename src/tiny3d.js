// ======================================================================== a small software 3D renderer
// Canvas 2D only, so that the picture is exactly the same in every export worker and on
// every machine. A scene builds a list of primitives between begin() and end(); end() sorts
// them far to near (the painter's algorithm) and draws them.
//
//   T3.orbit(target, dist, yaw, pitch, fov)       place the camera (z is up)
//   T3.begin();  ...primitives...;  T3.end();     one depth-sorted pass
//   T3.box([x0,y0,z0,x1,y1,z1], st)               an axis-aligned box, flat shaded
//   T3.line([[x,y,z], ...], st)                   a polyline
//   T3.voxel([x,y,z], half, st)                   a small box drawn as its silhouette (cheap)
//   T3.dots([[x,y,z], ...], st)                   many points in one primitive
//   T3.disc(c, r, normal, st) / T3.ring(...)      a circle in space
//   T3.label('g = 4.2', [x,y,z], { dx, dy })      text pinned to a point, drawn above everything
//
// st = { fill: [r,g,b] | 'rgba()' | null, stroke: css | null, lw, alpha, glow, noFog, zBias }
const T3 = (() => {
  const UP = [0, 0, 1];
  const LIGHT = (() => { const l = [0.45, -0.6, 0.75], n = Math.hypot(l[0], l[1], l[2]); return [l[0] / n, l[1] / n, l[2] / n]; })();
  const eye = [30, -34, 24], tgt = [0, 0, 2];
  let fov = 34 * Math.PI / 180, ex = [1, 0, 0], ey = [0, 1, 0], ez = [0, 0, 1], fogN = 34, fogF = 120;

  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const scl = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const unit = a => { const n = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
  const mix = (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];

  function look(e, t, f) {
    for (let k = 0; k < 3; k++) { eye[k] = e[k]; tgt[k] = t[k]; }
    if (f) fov = f * Math.PI / 180;
    ez = unit(sub(t, e)); ex = unit(cross(ez, UP)); ey = cross(ex, ez);
  }
  function orbit(t, dist, yaw, pitch, f) {
    const cp = Math.cos(pitch);
    look([t[0] + dist * cp * Math.cos(yaw), t[1] + dist * cp * Math.sin(yaw), t[2] + dist * Math.sin(pitch)], t, f);
  }
  const focal = () => (H * 0.5) / Math.tan(fov * 0.5);
  function proj(p) {
    const dx = p[0] - eye[0], dy = p[1] - eye[1], dz = p[2] - eye[2];
    const z = dx * ez[0] + dy * ez[1] + dz * ez[2], f = focal() / Math.max(z, 0.05);
    return [W * 0.5 + (dx * ex[0] + dy * ex[1] + dz * ex[2]) * f, H * 0.5 - (dx * ey[0] + dy * ey[1] + dz * ey[2]) * f, z];
  }
  const depth = p => { const d = sub(p, eye); return dot(d, ez); };
  const fog = z => clamp((z - fogN) / (fogF - fogN));

  // ---------------------------------------------------------------- the draw list
  const buf = [], labels = [];
  const begin = () => { buf.length = 0; labels.length = 0; };
  const shadeCache = new Map();
  function lit(fill, sh, alpha) {                      // fill: [r,g,b], flat shaded, cached
    const q = Math.round(sh * 24), k = fill[0] * 31 + fill[1] * 7 + fill[2] + q * 9973 + Math.round(alpha * 40) * 7919;
    let s = shadeCache.get(k);
    if (!s) { const c = fill.map(v => Math.round(Math.min(255, v * (0.66 + 0.5 * q / 24)))); s = `rgba(${c[0]},${c[1]},${c[2]},${alpha.toFixed(3)})`; shadeCache.set(k, s); }
    return s;
  }
  const CORNER = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1], [1, 1, 1]];
  // four corner indices, then the axis of the outward normal and its sign
  const FACE = [[0, 1, 3, 2, 2, -1], [4, 5, 7, 6, 2, 1], [0, 1, 5, 4, 1, -1], [2, 3, 7, 6, 1, 1], [0, 2, 6, 4, 0, -1], [1, 3, 7, 5, 0, 1]];
  function box(b, st) {
    const P = [], Q = [], alpha = st.alpha ?? 1;
    for (let i = 0; i < 8; i++) {
      const c = CORNER[i], p = [c[0] ? b[3] : b[0], c[1] ? b[4] : b[1], c[2] ? b[5] : b[2]];
      P.push(p); Q.push(proj(p));
    }
    for (let k = 0; k < 6; k++) {
      const f = FACE[k];
      let n = [0, 0, 0]; n[f[4]] = f[5];
      const a = P[f[0]], c = P[f[2]], fc = [(a[0] + c[0]) * .5, (a[1] + c[1]) * .5, (a[2] + c[2]) * .5];
      const d = sub(fc, eye);
      if (n[0] * d[0] + n[1] * d[1] + n[2] * d[2] >= 0) continue;        // turned away from the camera
      const sh = Math.max(0, n[0] * LIGHT[0] + n[1] * LIGHT[1] + n[2] * LIGHT[2]);
      buf.push({ z: (Q[f[0]][2] + Q[f[1]][2] + Q[f[2]][2] + Q[f[3]][2]) * .25, k: 0,
        p: [Q[f[0]], Q[f[1]], Q[f[2]], Q[f[3]]], fill: st.fill ? lit(st.fill, sh, alpha) : null,
        stroke: st.stroke || null, lw: st.lw ?? 1.2, alpha, noFog: st.noFog });
    }
  }
  function hull(pts) {                                  // convex hull in the plane, for voxel silhouettes
    if (pts.length < 3) return pts;
    pts.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], up = [];
    for (const p of pts) { while (lo.length > 1 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
    for (let i = pts.length - 1; i >= 0; i--) { const p = pts[i]; while (up.length > 1 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
    lo.pop(); up.pop();
    return lo.concat(up);
  }
  function voxel(c, h, st) {
    const q = [];
    for (let i = 0; i < 8; i++) { const k = CORNER[i]; q.push(proj([c[0] + (k[0] ? h : -h), c[1] + (k[1] ? h : -h), c[2] + (k[2] ? h : -h)])); }
    const p = hull(q);
    let z = 0; for (const e of q) z += e[2];
    buf.push({ z: z / 8, k: 0, p, fill: typeof st.fill === 'string' ? st.fill : null, stroke: st.stroke || null, lw: st.lw ?? 1, alpha: st.alpha ?? 1, noFog: st.noFog });
  }
  function poly(pts, st) {
    const p = []; let z = 0;
    for (const a of pts) { const q = proj(a); p.push(q); z += q[2]; }
    // zBias pushes a primitive back in the draw order (the sheet of a floor: it is the size of
    // the world, and its mean depth must not decide whether it covers the pool on it)
    buf.push({ z: z / p.length + (st.zBias || 0), k: 0, p, fill: st.fill || null, stroke: st.stroke || null, lw: st.lw ?? 1, alpha: st.alpha ?? 1, noFog: st.noFog });
  }
  function line(pts, st) {
    if (pts.length < 2) return;
    const p = []; let z = 0;
    for (let i = 0; i < pts.length; i++) { const q = proj(pts[i]); p.push(q); z += q[2]; }
    buf.push({ z: z / p.length, k: 1, p, stroke: st.stroke || '#fff', lw: st.lw ?? 2, alpha: st.alpha ?? 1, glow: st.glow, noFog: st.noFog });
  }
  // one primitive for many points: r in pixels, or size in world units (scaled by distance)
  function dots(pts, st) {
    const p = []; let z = 0;
    for (let i = 0; i < pts.length; i++) { const q = proj(pts[i]); p.push(q); z += q[2]; }
    buf.push({ z: z / Math.max(1, p.length), k: 2, p, stroke: st.stroke || '#fff', r: st.r ?? 2.5, size: st.size, alpha: st.alpha ?? 1, noFog: st.noFog });
  }
  function circle(c, rad, n, st, closed) {
    const u = unit(cross(n, Math.abs(n[2]) < .9 ? UP : [1, 0, 0])), v = cross(n, u), pts = [];
    const m = st.seg || 28;
    for (let i = 0; i <= m; i++) { const a = i / m * TAU, ca = Math.cos(a) * rad, sa = Math.sin(a) * rad; pts.push([c[0] + ca * u[0] + sa * v[0], c[1] + ca * u[1] + sa * v[1], c[2] + ca * u[2] + sa * v[2]]); }
    if (closed) { pts.pop(); poly(pts, st); } else line(pts, st);
  }
  const disc = (c, rad, n, st) => circle(c, rad, n, st, true);
  const ring = (c, rad, n, st) => circle(c, rad, n, st, false);
  function arrow(a, b, st) {                            // a shaft with a small head
    const d = sub(b, a), L = Math.hypot(d[0], d[1], d[2]) || 1, u = scl(d, 1 / L), hl = Math.min(L * .4, (st.head ?? .28));
    line([a, b], st);
    const w = unit(cross(u, Math.abs(u[2]) < .9 ? UP : [1, 0, 0])), v = cross(u, w);
    const tip = b, back = sub(b, scl(u, hl));
    for (let i = 0; i < 4; i++) { const an = i * Math.PI / 2 + Math.PI / 4, o = add(back, add(scl(w, Math.cos(an) * hl * .45), scl(v, Math.sin(an) * hl * .45))); line([tip, o], { stroke: st.stroke, lw: st.lw ?? 2, alpha: st.alpha ?? 1, noFog: st.noFog }); }
  }
  function label(s, p, o = {}) { const q = proj(p); labels.push({ s, x: q[0], y: q[1], z: q[2], o }); }

  const trace = p => { ctx.beginPath(); ctx.moveTo(p[0][0], p[0][1]); for (let i = 1; i < p.length; i++) ctx.lineTo(p[i][0], p[i][1]); };
  function end() {
    buf.sort((a, b) => b.z - a.z);                      // far first
    ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    const fo = focal();
    for (let i = 0; i < buf.length; i++) {
      const it = buf[i];
      let a = it.alpha; if (!it.noFog) a *= 1 - .6 * fog(it.z);
      if (a <= .004) continue;
      ctx.globalAlpha = a;
      if (it.k === 0) {
        trace(it.p); ctx.closePath();
        if (it.fill) { ctx.fillStyle = it.fill; ctx.fill(); }
        if (it.stroke) { ctx.strokeStyle = it.stroke; ctx.lineWidth = it.lw; ctx.stroke(); }
      } else if (it.k === 1) {
        ctx.strokeStyle = it.stroke; ctx.lineWidth = it.lw;
        if (it.glow) { ctx.shadowColor = it.glow; ctx.shadowBlur = 16; }
        trace(it.p); ctx.stroke(); ctx.shadowBlur = 0;
      } else {
        ctx.fillStyle = it.stroke; ctx.beginPath();
        for (let j = 0; j < it.p.length; j++) {
          const q = it.p[j], r = it.size ? Math.max(.7, it.size * fo / Math.max(q[2], .05) * .5) : it.r;
          ctx.rect(q[0] - r, q[1] - r, r * 2, r * 2);
        }
        ctx.fill();
      }
    }
    ctx.globalAlpha = 1; ctx.shadowBlur = 0;
  }
  // pinned text, on top of everything that was just drawn
  function drawLabels() {
    for (const l of labels) {
      const o = l.o, al = (o.alpha ?? 1) * (o.noFog ? 1 : 1 - .7 * fog(l.z));
      if (al <= .01) continue;
      const dx = o.dx ?? 0, dy = o.dy ?? 0, x = l.x + dx, y = l.y + dy, align = o.align || 'center';
      if (dx || dy) {
        ctx.save(); ctx.globalAlpha = al * .85; ctx.strokeStyle = o.color || C.dim; ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.moveTo(l.x, l.y); ctx.lineTo(x, y);
        if (o.tick !== false) ctx.lineTo(x + (align === 'left' ? 16 : align === 'right' ? -16 : 0), y);
        ctx.stroke(); ctx.restore();
      }
      text(l.s, x + (align === 'left' ? 24 : align === 'right' ? -24 : 0), y + 1,
        { font: o.font || F_EN, size: o.size ?? 18, weight: o.weight ?? 600, color: o.color || C.ink, align, alpha: al, glow: 'rgba(0,0,0,.92)', blur: 7, ls: o.ls });
    }
  }
  return { look, orbit, proj, depth, focal, fog, begin, end, box, voxel, poly, line, dots, disc, ring, arrow, label, drawLabels,
    setFog: (n, f) => { fogN = n; fogF = f; }, eye: () => eye.slice(),
    unit, sub, add, scl, dot, cross, mix };
})();
