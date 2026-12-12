// ======================================================================== the drawing vocabulary
// What the scenes have in common: a body with an attitude in the world, the vectors an IMU
// measures, and the plots that show a signal over time.
//
//   VIZ.ground(size)                         the floor grid
//   VIZ.frame(R, at, { len, labels })        a body frame drawn at a point: x red, y green, z blue
//   VIZ.drone(p, R, size, o)                 the quadrotor at a pose (R: body -> world)
//   VIZ.vec(p, v, { color, label, scale })   a vector as an arrow with an optional label
//   VIZ.path(points, o) / VIZ.trail(...)      a flown path, whole or up to a time
//   VIZ.rotArc(c, axis, from, to, r)          the arc a rotation sweeps out
//   VIZ.wave(x, y, w, h, series, o)           a signal against time (oscilloscope style)
//   VIZ.scope(x, y, w, h, o)                  the frame of a plot: box, zero line, ticks
//   VIZ.needle(x, y, r, a, o)                 a dial with a needle at angle a
//   VIZ.ramp(['#123', '#abc'])                a colour ramp: t in 0..1 -> 'rgb()'
//
// Rotations: R maps body vectors to the world. R is a flat array of nine in row-major
// order, as the core stores them: R = [xb.x yb.x zb.x | xb.y yb.y zb.y | ...], so the body
// axes are its columns.
const VIZ = (() => {
  const { unit, sub, add, scl, dot, cross } = T3;
  const mulv = (R, v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
  const AX = ['#ff7a6b', '#6fe3a0', '#6fa8ff'];          // x, y, z

  // The floor every 3D scene stands on: a dim sheet to the horizon, a pool of light under
  // the subject, and a grid over both. It is here because the finished films keep 8-52 % of
  // the frame lit and lines alone never get there.
  //   at      the centre of the pool of light
  //   r       the radius of the pool, in metres
  //   pool    0..1, how strongly the pool is lit (fade it when the subject has left it)
  //   alpha   the whole floor's alpha
  //   far     how far the sheet and the grid run
  // The layers are ordered by a depth bias, not by their heights: the painter's algorithm
  // sorts by the mean depth of a primitive, and the sheet is a 40-gon the size of the world
  // whose mean depth can put it in front of the pool when the camera is close, whatever
  // heights they sit at. With zBias the sheet is always drawn first, whatever the camera.
  // The pool is a radial gradient that fades below the brightness the gate counts as lit
  // before its edge, so however low the camera it is a pool in the frame and not a flood.
  // Call it first inside the scene's own begin()/end(): it adds to the draw list like
  // anything else, and the scene's later primitives sort against its pool and grid.
  function floor(o = {}) {
    const at = o.at || [0, 0, 0], r = o.r || 8, a = o.alpha ?? 1, pool = o.pool ?? 1;
    if (a <= .004) return;
    const far = o.far || 60;
    // the far sheet, just under the brightness the gate counts as lit (a luminance of 24
    // against its floor of 28), so the gate measures the light a scene adds and not the floor
    T3.disc([at[0] * .3, at[1] * .3, -.01], far, [0, 0, 1], { fill: 'rgba(10,27,43,.85)', stroke: null, alpha: a, noFog: true, seg: 40, zBias: 1e6 });
    // the pool: concentric discs that fade outwards, the lit core 0.55 r across, down to
    // the sheet by 1.1 r
    if (pool > .004) {
      const rings = 9;
      for (let k = rings; k >= 1; k--) {
        const u = k / rings, rad = r * (.5 + .62 * u), lum = (1 - u) ** 1.6;
        const col = `rgba(${Math.round(12 + 34 * lum)},${Math.round(31 + 96 * lum)},${Math.round(48 + 118 * lum)},${(.9 * a * pool).toFixed(3)})`;
        T3.disc(at, rad, [0, 0, 1], { fill: col, stroke: null, noFog: true, seg: 56 });
      }
      T3.ring(T3.add(at, [0, 0, .01]), r * .62, [0, 0, 1], { stroke: '#3fb6dc', lw: 1.5, alpha: .5 * a * pool, noFog: true, seg: 64 });
    }
    // the grid, thin and dim, fading with distance from the pool
    const step = o.step || (r > 30 ? 5 : r > 12 ? 2 : 1);
    for (let i = -far; i <= far + 1e-6; i += step) {
      const fade = i => 1 - .6 * clamp((Math.abs(i) - r * 1.5) / far);
      const lw = i ? (r > 30 ? 1.6 : 1) : 1.6;
      T3.line([[at[0] - far, at[1] + i, .005], [at[0] + far, at[1] + i, .005]], { stroke: '#3fb6dc', lw, alpha: .26 * a * fade(i), noFog: true });
      T3.line([[at[0] + i, at[1] - far, .005], [at[0] + i, at[1] + far, .005]], { stroke: '#3fb6dc', lw, alpha: .26 * a * fade(i), noFog: true });
    }
  }
  function ground(size = 6, o = {}) {
    const step = o.step || 1, a = o.alpha ?? .16, col = o.color || C.dim, at = o.at || [0, 0, 0];
    for (let i = -size; i <= size + 1e-6; i += step) {
      T3.line([[at[0] - size, at[1] + i, at[2]], [at[0] + size, at[1] + i, at[2]]], { stroke: col, lw: i ? 1 : 1.6, alpha: a * (i ? 1 : 1.5), noFog: true });
      T3.line([[at[0] + i, at[1] - size, at[2]], [at[0] + i, at[1] + size, at[2]]], { stroke: col, lw: i ? 1 : 1.6, alpha: a * (i ? 1 : 1.5), noFog: true });
    }
  }
  // a frame at a point: three axes in the conventional colours, with their letters
  function frame(R, at, o = {}) {
    const L = o.len || 1, a = o.alpha ?? 1;
    if (a <= .004) return;
    const ends = [0, 1, 2].map(i => add(at, scl([R[3 * i], R[3 * i + 1], R[3 * i + 2]], L)));
    for (let i = 0; i < 3; i++) {
      T3.arrow(at, ends[i], { stroke: AX[i], lw: o.lw ?? 2.2, alpha: a, head: o.head ?? .2, noFog: true });
      if (o.labels !== false) T3.label((o.names || ['x', 'y', 'z'])[i], add(ends[i], scl(sub(ends[i], at), .14)), { color: AX[i], size: o.size ?? 17, weight: 700, alpha: a, tick: false, noFog: true, font: F_EN });
    }
    if (o.disc !== false) T3.disc(at, o.discR ?? .035, mulv(R, [0, 0, 1]), { fill: C.ink, stroke: null, alpha: a, noFog: true, seg: 12 });
  }
  // the quadrotor at a pose: a cross of arms in the body's rotor plane and four rotor rings.
  // With glow, the rings and the arms shine - what a lit airframe looks like at night.
  function drone(p, R, s = 1, o = {}) {
    const a = o.alpha ?? 1; if (a <= .004) return;
    const bx = mulv(R, [1, 0, 0]), by = mulv(R, [0, 1, 0]), bz = mulv(R, [0, 0, 1]);
    const col = o.color || '#dfe8f3', arm = .42 * s, rot = .2 * s, gl = o.glow ? (o.glowColor || 'rgba(90,208,230,.7)') : null;
    if (o.shadow !== false) T3.disc([p[0], p[1], .02], .5 * s, [0, 0, 1], { fill: 'rgba(0,0,0,.38)', stroke: null, noFog: true });
    for (const [i, j] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
      const tip = add(p, scl(add(scl(bx, i), scl(by, j)), arm / Math.SQRT2));
      T3.line([p, tip], { stroke: col, lw: 2.4 * s, alpha: a, noFog: true, glow: gl });
      T3.ring(tip, rot, bz, { stroke: o.glow ? C.gyroHi : col, lw: o.glow ? 2.2 * s : 1.3 * s, alpha: a * (o.glow ? 1 : .95), noFog: true, seg: 20, glow: gl });
      if (o.glow) T3.disc(tip, rot * .92, bz, { fill: 'rgba(90,208,230,.16)', stroke: null, alpha: a, noFog: true, seg: 16 });
    }
    T3.disc(p, .12 * s, bz, { fill: o.body || C.gyro, stroke: col, lw: 1, alpha: a, noFog: true, seg: 14 });
    T3.line([p, add(p, scl(bx, .24 * s))], { stroke: o.body || C.gyro, lw: 3 * s, alpha: a, noFog: true });     // the nose
    if (o.lift > 0) T3.arrow(p, add(p, scl(bz, (o.liftLen ?? .9) * s)), { stroke: C.acc, lw: 2.4 * s, alpha: a * o.lift, head: .28 * s, noFog: true });
  }
  function vec(p, v, o = {}) {
    const a = o.alpha ?? 1; if (a <= .004) return;
    const k = o.scale || 1, tip = add(p, scl(v, k));
    T3.arrow(p, tip, { stroke: o.color || C.acc, lw: o.lw ?? 3, alpha: a, head: o.head ?? .22, glow: o.glow || null, noFog: true });
    if (o.label) T3.label(o.label, tip, { dx: o.dx ?? 18, dy: o.dy ?? -16, align: o.align || 'left', color: o.color || C.acc, size: o.size ?? 19, weight: 700, alpha: a, noFog: true, font: o.font || F_ZH });
    return tip;
  }
  // the arc a rotation sweeps: about `axis` at point c, from the vector `from`, by the angle th
  function rotArc(c, axis, from, th, r = 1, o = {}) {
    const k = unit(axis), n = Math.max(8, Math.round(Math.abs(th) / (o.step || .07)));
    const pts = [];
    for (let i = 0; i <= n; i++) {
      const a = th * i / n, u = sub(from, scl(k, dot(from, k))), v = cross(k, u);
      pts.push(add(c, scl(add(add(scl(u, Math.cos(a)), scl(v, Math.sin(a))), scl(k, dot(from, k))), r)));
    }
    T3.line(pts, { stroke: o.color || C.gyro, lw: o.lw ?? 2.4, alpha: o.alpha ?? 1, glow: o.glow, noFog: true });
    if (o.arrow !== false && pts.length > 1) {
      const e = pts[pts.length - 1], b = pts[pts.length - 2];
      T3.arrow(b, e, { stroke: o.color || C.gyro, lw: o.lw ?? 2.4, alpha: o.alpha ?? 1, head: o.head ?? .16, noFog: true });
    }
  }
  const path = (pts, o = {}) => T3.line(pts, { stroke: o.color || C.truth, lw: o.lw ?? 3.4, alpha: o.alpha ?? 1, glow: o.glow ? 'rgba(111,227,160,.45)' : null, noFog: o.noFog });
  // a flown path up to a time: samples are [[x,y,z,t] …] (stride to keep the primitive small)
  function trail(S, t, o = {}) {
    const st = o.stride || 4, pts = [];
    for (let i = 0; i < S.length; i += st) { if (S[i][3] > t) break; pts.push(S[i].slice(0, 3)); }
    if (!pts.length) return;
    path(pts, o);
  }

  // ---------------------------------------------------------------- 2D: plots
  // the frame of a plot: a rounded panel, a zero line, and time ticks every `tick` seconds
  function scope(x, y, w, h, o = {}) {
    const a = o.alpha ?? 1; if (a <= .004) return;
    panel(x, y, w, h, { alpha: a, title: o.title, r: 10 });
    ctx.save(); ctx.globalAlpha = a; ctx.strokeStyle = C.faint; ctx.lineWidth = 1;
    if (o.zero !== false) { const zy = y + h / 2 + (o.zeroOff || 0); ctx.beginPath(); ctx.moveTo(x + 1, zy); ctx.lineTo(x + w - 1, zy); ctx.stroke(); }
    if (o.ticks) for (let s = o.ticks; s < (o.T || 0); s += o.ticks) {
      const tx = x + w * s / (o.T || 1);
      ctx.beginPath(); ctx.moveTo(tx, y + h - 1); ctx.lineTo(tx, y + h - 7); ctx.stroke();
      if (o.tickLabel !== false) text(String(s), tx, y + h - 18, { font: F_MONO, size: 13, color: C.dim, alpha: a * .9 });
    }
    ctx.restore();
  }
  // a signal against time. series = [{ t: Float64Array | Array, v: Array of scalars, color, lw, alpha, from }]
  // drawn from time `from` (default: everything). Scales: v in [vmin, vmax] over the height.
  function wave(x, y, w, h, series, o = {}) {
    const T = o.T, vmin = o.vmin ?? -1, vmax = o.vmax ?? 1, pad = o.pad ?? 12;
    const X = t => x + pad + (w - 2 * pad) * t / T, Y = v => y + h - pad - (h - 2 * pad) * (v - vmin) / (vmax - vmin);
    const a0 = o.alpha ?? 1;
    if (o.grid !== false) { ctx.save(); ctx.globalAlpha = a0 * .12; ctx.strokeStyle = C.ink; ctx.lineWidth = 1;
      for (let k = vmin; k <= vmax + 1e-9; k += (o.gridStep || (vmax - vmin) / 4)) { ctx.beginPath(); ctx.moveTo(x + 1, Y(k)); ctx.lineTo(x + w - 1, Y(k)); ctx.stroke(); } ctx.restore(); }
    for (const s of series) {
      const a = a0 * (s.alpha ?? 1); if (a <= .004) continue;
      const to = s.to ?? T, n = s.t.length;
      ctx.save(); ctx.globalAlpha = a; ctx.strokeStyle = s.color || C.gyro; ctx.lineWidth = s.lw ?? 2; ctx.lineJoin = 'round';
      if (s.glow) { ctx.shadowColor = s.glow; ctx.shadowBlur = 12; }
      if (s.dash) ctx.setLineDash(s.dash);
      ctx.beginPath();
      let started = false, last = -1;
      for (let i = 0; i < n; i++) {
        const t = s.t[i]; if (t > to) break; if (t < (s.from || 0)) continue;
        const px = X(t), py = Y(s.v[i]);
        if (Math.abs(px - last) < .35) continue;                  // decimate: one point per pixel column
        if (!started) { ctx.moveTo(px, py); started = true; } else ctx.lineTo(px, py);
        last = px;
      }
      ctx.stroke(); ctx.restore();
      if (s.head !== false && started) { const t = Math.min(to, s.t[n - 1]); let i = n - 1; while (i > 0 && s.t[i] > to) i--; const hx = X(s.t[i]), hy = Y(s.v[i]);
        ctx.save(); ctx.globalAlpha = a; ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(hx, hy, (s.lw ?? 2) + 1.6, 0, TAU); ctx.fill(); ctx.restore(); }
    }
    if (o.cursor > 0) { ctx.save(); ctx.globalAlpha = a0 * .5; ctx.strokeStyle = C.ink; ctx.lineWidth = 1; ctx.setLineDash([4, 5]);
      ctx.beginPath(); ctx.moveTo(X(o.cursor), y + 6); ctx.lineTo(X(o.cursor), y + h - 6); ctx.stroke(); ctx.restore(); }
  }
  // a dial: a ring, a scale, and a needle at angle a (radians, 0 = up, clockwise)
  function needle(x, y, r, a, o = {}) {
    const al = o.alpha ?? 1; if (al <= .004) return;
    ctx.save(); ctx.globalAlpha = al;
    ctx.strokeStyle = o.stroke || C.faint; ctx.lineWidth = 1.4; ctx.beginPath(); ctx.arc(x, y, r, 0, TAU); ctx.stroke();
    for (let i = 0; i < 12; i++) { const th = i / 12 * TAU, c = Math.cos(th), s = Math.sin(th);
      ctx.beginPath(); ctx.moveTo(x + c * r * .9, y + s * r * .9); ctx.lineTo(x + c * r, y + s * r); ctx.stroke(); }
    const nx = Math.sin(a), ny = -Math.cos(a);
    ctx.strokeStyle = o.color || C.acc; ctx.lineWidth = o.lw ?? 3; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(x - nx * r * .18, y - ny * r * .18); ctx.lineTo(x + nx * r * .84, y + ny * r * .84); ctx.stroke();
    ctx.fillStyle = C.ink; ctx.beginPath(); ctx.arc(x, y, 4, 0, TAU); ctx.fill();
    ctx.restore();
  }
  // an axis with ticks for a bar chart or a spectrum: horizontal, 0..max
  function axisH(x, y, w, max, o = {}) {
    const a = o.alpha ?? 1; if (a <= .004) return;
    ctx.save(); ctx.globalAlpha = a; ctx.strokeStyle = C.faint; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + w, y); ctx.stroke();
    for (let k = 0; k <= (o.n || 5); k++) { const tx = x + w * k / (o.n || 5); ctx.beginPath(); ctx.moveTo(tx, y); ctx.lineTo(tx, y + 6); ctx.stroke();
      if (o.labels !== false) text(o.fmt ? o.fmt(max * k / (o.n || 5)) : String(max * k / (o.n || 5)), tx, y + 22, { font: F_MONO, size: 13, color: C.dim, alpha: a }); }
    ctx.restore();
  }
  // a legend row: entries [[label, color], …]
  function legend(x, y, entries, o = {}) {
    const a = o.alpha ?? 1; if (a <= .004) return;
    let cx = x;
    ctx.font = `${o.weight || 600} ${o.size || 17}px ${F_ZH}`;
    for (const [s, col] of entries) {
      ctx.save(); ctx.globalAlpha = a; ctx.fillStyle = col; ctx.fillRect(cx, y - 4, 22, 5); ctx.restore();
      text(s, cx + 30, y, { size: o.size || 17, weight: o.weight || 600, color: C.ink, align: 'left', alpha: a * .95 });
      cx += 30 + ctx.measureText(s).width + (o.gap ?? 30);
    }
  }
  // a colour ramp as a function of t in 0..1 (cached, quantised to 48 steps)
  function ramp(stops) {
    const cs = stops.map(h => [parseInt(h.slice(1, 3), 16), parseInt(h.slice(3, 5), 16), parseInt(h.slice(5, 7), 16)]), cache = [];
    return t => {
      const q = Math.round(clamp(t) * 48);
      if (!cache[q]) {
        const f = q / 48 * (cs.length - 1), i = Math.min(cs.length - 2, Math.floor(f)), u = f - i;
        cache[q] = `rgb(${Math.round(cs[i][0] + (cs[i + 1][0] - cs[i][0]) * u)},${Math.round(cs[i][1] + (cs[i + 1][1] - cs[i][1]) * u)},${Math.round(cs[i][2] + (cs[i + 1][2] - cs[i][2]) * u)})`;
      }
      return cache[q];
    };
  }
  return { floor, ground, frame, drone, vec, rotArc, path, trail, scope, wave, needle, axisH, legend, ramp, mulv };
})();
