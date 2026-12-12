// ======================================================================== Ⅰ · the gyroscope: a mass drawn off its line
// A MEMS gyro does not measure an angle. It measures the Coriolis acceleration of a proof
// mass that is driven back and forth: a mass moving at v in a frame turning at Ω feels
// 2 Ω × v. imu-core.js starts at the reading, so this scene carries its own small
// simulation of the mass, integrated once, here, at load, and looked up in draw():
//   drive        x(τ) = A sin(2π f τ) along the body x, prescribed (the drive loop holds it)
//   sense        ÿ + (ω₀/Q) ẏ + ω₀² y = −2 Ω ẋ: the Coriolis term, and a weak centring spring
//                whose resonance sits at a fifth of the drive, so the response stays within
//                3 % of the plain double integral of the Coriolis acceleration and the mass
//                does not drift into an electrode
//   slow motion  the film shows one drive period in 2.2 s, and the deflection is magnified by
//                a factor computed from the simulation (and printed), because at the real
//                ratio 2Ω/ω the ellipse is a ten-thousandth as wide as it is long
// With Ω = 0 the path is a line; with Ω ≠ 0 it is an ellipse, wider in proportion to Ω.
// From the kernel: the rate the chip is turned at (the flight's own peak turn about its body
// z), the part's output rate (1 / RUN.imu.dt) and its actual gyro samples.
//
// Layout: the chip fills the left of the frame on its lit pool, the floor grid turning under
// it while it turns; the readout of Ω sits at the top right of the world, the legend under
// the chip; the panel shows the drive and the deflection, then the law as a plot, then the
// capacitance, then the output rate, each on the line that explains it.
(() => {
  const D2R = Math.PI / 180, TAU = Math.PI * 2;
  const SCN = TL.coriolis, CU = SCN.lines.map(l => l.t - SCN.start), DLEN = SCN.len;
  const FL = RUN.flight, IM = RUN.imu;
  let OM0 = 0; for (const w of FL.w) OM0 = Math.max(OM0, Math.abs(w[2]));         // rad/s: the flight's peak turn about its body z
  const HZ = Math.round(1 / IM.dt);                                                // the part's output rate
  // ---------------------------------------------------------------- the proof mass, once
  // The demo's own constants. None of them is printed as is; what is printed comes out of
  // the integration below and out of the kernel.
  const FD = 2000, AMP = 5e-6, WD = TAU * FD, TP = 1 / FD;        // the drive: 2 kHz, 5 µm
  const W0 = WD / 5, QS = 1;                                       // the sense spring: a fifth of the drive, lightly damped
  const GAP0 = 2e-6;                                               // the sense gap at rest
  const SLOW = TP / 2.2;                                           // simulation seconds per film second
  const T1 = CU[1] - .3;                                           // the drive starts just before line 1
  const drive = tau => {
    const s = clamp(tau / TP), e = s * s * (3 - 2 * s), de = tau > 0 && tau < TP ? 6 * s * (1 - s) / TP : 0, sn = Math.sin(WD * tau), cs = Math.cos(WD * tau);
    return [AMP * e * sn, AMP * (de * sn + e * WD * cs)];          // x, ẋ
  };
  // the rate the chip is turned at: nothing until line 3, then the flight's peak turn; on
  // line 5 it breathes up to 1.9× and back, a sweep from small to large and down again
  const OMS = lt => {
    if (lt < CU[3]) return 0;
    let k = 1;
    if (lt >= CU[5] && lt < CU[6]) k = 1 + .9 * Math.sin(Math.PI * clamp((lt - CU[5]) / (CU[6] - CU[5])));
    return OM0 * k * sstep(CU[3], CU[3] + 1.6, lt);
  };
  // one RK4 step of the sense axis
  const step = (tau, y, v, h, O) => {
    const f = (t, yy, vv) => -2 * O(t) * drive(t)[1] - (W0 / QS) * vv - W0 * W0 * yy;
    const a1 = f(tau, y, v), b1 = v, a2 = f(tau + h / 2, y + b1 * h / 2, v + a1 * h / 2), b2 = v + a1 * h / 2,
      a3 = f(tau + h / 2, y + b2 * h / 2, v + a2 * h / 2), b3 = v + a2 * h / 2, a4 = f(tau + h, y + b3 * h, v + a3 * h), b4 = v + a3 * h;
    return [y + h / 6 * (b1 + 2 * b2 + 2 * b3 + b4), v + h / 6 * (a1 + 2 * a2 + 2 * a3 + a4)];
  };
  const NSTEP = 24000, TAUMAX = (DLEN - T1) * SLOW, DT = TAUMAX / NSTEP, PER = Math.round(TP / DT);
  const Y = new Float64Array(NSTEP + 1), XN = new Float64Array(NSTEP + 1), YN = new Float64Array(NSTEP + 1),
        DCN = new Float64Array(NSTEP + 1), C1N = new Float64Array(NSTEP + 1), C2N = new Float64Array(NSTEP + 1);
  { let y = 0, v = 0;
    for (let k = 0; k <= NSTEP; k++) { const tau = k * DT; Y[k] = y; XN[k] = drive(tau)[0] / AMP; if (k < NSTEP) [y, v] = step(tau, y, v, DT, t => OMS(T1 + t / SLOW)); } }
  // what the sense axis settles to at a steady rate: half the peak-to-peak of y over the last of eight periods
  const steadyAmp = O => { let y = 0, v = 0, lo = Infinity, hi = -Infinity; const h = TP / 400;
    for (let i = 0; i < 3200; i++) { if (i >= 2800) { lo = Math.min(lo, y); hi = Math.max(hi, y); } [y, v] = step(i * h, y, v, h, () => O); } return (hi - lo) / 2; };
  const SWN = 24, SWOMAX = OM0 * 2.4, SW = Array.from({ length: SWN + 1 }, (_, j) => steadyAmp(SWOMAX * j / SWN));
  const MAG = .42 * AMP / steadyAmp(OM0);          // the display magnification: the ellipse is 0.42 as wide as long at the flight's rate
  let dcMax = 0;
  for (let k = 0; k <= NSTEP; k++) { const r = Y[k] / GAP0; YN[k] = Y[k] * MAG / AMP; DCN[k] = r * 1e6; C1N[k] = (1 / (1 - r) - 1) * 1e6; C2N[k] = (1 / (1 + r) - 1) * 1e6; dcMax = Math.max(dcMax, Math.abs(DCN[k])); }
  // the chip's heading over the scene: the floor grid turns under it by this much
  const NL = 4000, THL = new Float64Array(NL + 1);
  { let s = 0, prev = OMS(0); for (let j = 1; j <= NL; j++) { const cur = OMS(DLEN * j / NL); s += (prev + cur) / 2 * (DLEN / NL); THL[j] = s; prev = cur; } }
  const thAt = lt => { const x = clamp(lt / DLEN) * NL, j = Math.min(NL - 1, Math.floor(x)); return THL[j] + (THL[j + 1] - THL[j]) * (x - j); };
  // one second of the consumer gyro's z readings around the flight's hardest turn, for the output-rate panel
  const K0 = 2200, GZ = IM.gyro.slice(K0, K0 + 200).map(g => g[2] * DEG), TGZ = GZ.map((_, k) => k * IM.dt);
  let gzMax = 0; for (const g of GZ) gzMax = Math.max(gzMax, Math.abs(g));
  const GZS = Math.ceil(gzMax / 10) * 10;
  // ---- small drawing helpers (file-local)
  // the floor grid as the turning chip sees it: the world's lines, rotated by the heading
  const gridTurned = th => {
    const far = 40, r = 2.2, c = Math.cos(-th), s = Math.sin(-th), R = (x, y) => [c * x - s * y, s * x + c * y, 0];
    for (let i = -far; i <= far; i++) {
      const fade = 1 - .55 * clamp((Math.abs(i) - r * 1.5) / far), lw = i ? 1 : 1.6;
      T3.line([R(-far, i), R(far, i)], { stroke: '#3fb6dc', lw, alpha: .3 * fade, noFog: true });
      T3.line([R(i, -far), R(i, far)], { stroke: '#3fb6dc', lw, alpha: .3 * fade, noFog: true });
    }
  };
  // the last `n` steps up to `k1` of each series, over the width: a sliding scope on the demo clock
  const scopeWin = (x, y, w, h, k1, n, series, o = {}) => {
    const vmin = o.vmin ?? -1, vmax = o.vmax ?? 1, st = o.st || 4, a = o.alpha ?? 1;
    const X = k => x + w * (1 - (k1 - k) / n), Yv = v => y + h - h * (v - vmin) / (vmax - vmin);
    ctx.save(); ctx.globalAlpha = a * .5; ctx.strokeStyle = C.faint; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x, Yv(0)); ctx.lineTo(x + w, Yv(0)); ctx.stroke(); ctx.restore();
    for (const s of series) {
      ctx.save(); ctx.globalAlpha = a * (s.alpha ?? 1); ctx.strokeStyle = s.color; ctx.lineWidth = s.lw ?? 2; ctx.lineJoin = 'round';
      if (s.glow) { ctx.shadowColor = s.glow; ctx.shadowBlur = 10; }
      ctx.beginPath();
      for (let k = Math.max(0, k1 - n), first = true; k <= k1; k += st) { const px = X(k), py = Yv(s.arr[k]); if (first) { ctx.moveTo(px, py); first = false; } else ctx.lineTo(px, py); }
      ctx.stroke(); ctx.restore();
    }
  };
  // a zigzag spring between two x positions
  const spring = (x0, x1, y, z, n, amp, a) => { const pts = []; for (let i = 0; i <= n; i++) pts.push([x0 + (x1 - x0) * i / n, y + (i === 0 || i === n ? 0 : (i % 2 ? amp : -amp)), z]); T3.line(pts, { stroke: C.dim, lw: 1.6, alpha: a }); };
  // the path the mass has just traced: the last 2.5 drive periods, fading towards the tail
  const trail = (k1, a) => {
    const n = Math.round(2.5 * PER), st = 8, seg = 6, per = Math.floor(n / st / seg);
    for (let s = 0; s < seg; s++) {
      const ka = Math.max(0, k1 - n + s * per * st), kb = Math.max(0, k1 - n + (s + 1) * per * st), pts = [];
      for (let k = ka; k <= kb; k += st) pts.push([XN[k], YN[k], .24]);
      if (pts.length > 1) T3.line(pts, { stroke: C.gyro, lw: 2.6, alpha: a * (.12 + .88 * (s + 1) / seg), glow: s === seg - 1 ? 'rgba(90,208,230,.5)' : null, noFog: true });
    }
  };
  scene({
    key: 'coriolis', mb: 1, bloom: .9,
    ch: ['Ⅰ', '原理', 'THE PRINCIPLE'],
    sfx: [{ k: 3, off: .2, name: 'hit' }, { k: 6, off: .1, name: 'tick' }, { k: 7, off: .2, name: 'hit' }],
    draw(lt, d) {
      bg(lt, .7, [.08, .18, .34]);
      const tau = Math.max(0, lt - T1) * SLOW, kNow = Math.min(NSTEP, Math.round(tau / DT));
      const omNow = OMS(lt), omDeg = omNow * DEG, vd = drive(tau)[1] / (AMP * WD);   // the drive velocity, relative to its peak
      const u = XN[kNow], yd = YN[kNow];
      // ---- what is revealed when
      const aChip = sstep(.1, 1.2, lt), aFrm = sstep(cue(0) + .3, cue(0) + 1.1, lt);
      const aL0 = win(lt, cue(0) + .5, cue(2) - .8, .6, .5);         // what the gyro measures, named on line 0
      const aOm0 = win(lt, cue(0) + 1.0, cue(1) - .1, .7, .5);       // rotation, as a symbol, on line 0
      const aMass = sstep(cue(1) - .4, cue(1) + .5, lt);             // the mass and its drive
      const aTrail = sstep(cue(1) + .7, cue(1) + 1.8, lt);
      const aK = sstep(cue(2) - .3, cue(2) + .5, lt);                // the readout of Ω
      const aLine = win(lt, cue(2) + .5, cue(3) + 2.8, .5, .7);      // a straight path while Ω = 0
      const aOm = sstep(cue(3) - .1, cue(3) + 1.2, lt);              // the chip is turning
      const aF = sstep(cue(4) - .2, cue(4) + .8, lt);                // the force on the mass
      const aSweep = sstep(cue(5) - .2, cue(5) + .8, lt);            // the deflection against Ω
      const aCap = sstep(cue(6) - .2, cue(6) + .9, lt);              // the electrodes
      const aRate = sstep(cue(7) - .1, cue(7) + .8, lt);             // the output rate
      const aSym = Math.max(aOm0, aOm);
      // ---- the world: the camera is placed so the chip (3.5 × 2.9) spans x 250–1070 and y 270–800 on
      // screen, clear of the chapter tag's corner, the legend at 858 and the panel at 1340
      // (findcam-style grid: yaw −112° puts the drive axis at 20° on screen, pitch 50° keeps the
      // sense axis 81 % long; distance 9 at 34° gives 208 px a unit).
      T3.orbit([0, 0, .3], 9, -112 * D2R, 50 * D2R, 34);
      ctx.save(); ctx.translate(-300, -10);
      T3.begin();
      VIZ.floor({ at: [0, 0, 0], r: 2.2, pool: 1, alpha: 1, step: 1e6, far: 40 });
      gridTurned(thAt(lt));
      T3.box([-1.75, -1.45, 0, 1.75, 1.45, .1], { fill: [14, 26, 42], stroke: C.axis, lw: 1.2, alpha: aChip });
      T3.box([-1.5, -.3, .1, -1.33, .3, .42], { fill: [40, 56, 80], stroke: C.dim, lw: 1, alpha: aMass });     // the drive anchors
      T3.box([1.33, -.3, .1, 1.5, .3, .42], { fill: [40, 56, 80], stroke: C.dim, lw: 1, alpha: aMass });
      if (aCap > .004) {                                                                                          // the fixed electrodes
        T3.box([-.75, 1.12, .1, .75, 1.2, .36], { fill: [30, 44, 66], stroke: C.dim, lw: 1.2, alpha: aCap });
        T3.box([-.75, -1.2, .1, .75, -1.12, .36], { fill: [30, 44, 66], stroke: C.dim, lw: 1.2, alpha: aCap });
      }
      if (aMass > .004) { spring(1.33, u + .2, 0, .3, 8, .07, aMass); spring(-1.33, u - .2, 0, .3, 8, .07, aMass); }
      T3.box([u - .2, yd - .2, .12, u + .2, yd + .2, .36], { fill: [150, 170, 195], stroke: C.ink, lw: 1, alpha: aMass });   // the proof mass
      T3.end();
      // ---- on top of the solids: the path, the rotation, the forces, the gaps. Everything with
      // a label lives in this pass: begin() clears the label list, so a label added in the first
      // pass would never be drawn.
      T3.begin();
      if (aFrm > .004) VIZ.frame(IMU.I3, [-1.55, -1.25, .1], { len: .45, alpha: aFrm, lw: 2, head: .16, size: 16, discR: .03 });
      if (aTrail > .004) trail(kNow, aTrail);
      if (aSym > .004) {
        const a = aSym;
        T3.line([[0, 0, .36], [0, 0, .9]], { stroke: C.gyro, lw: 1.2, alpha: .5 * a, noFog: true });
        T3.arrow([0, 0, .9], [0, 0, 2.3], { stroke: C.gyro, lw: 3, alpha: a, head: .3, noFog: true, glow: 'rgba(90,208,230,.5)' });
        VIZ.rotArc([0, 0, 1.3], [0, 0, 1], [.55, 0, 0], 1.9, .55, { color: C.gyro, lw: 2.4, alpha: a, head: .2 });
        T3.label(aOm0 > aOm ? '角速度 Ω' : 'Ω', [0, 0, 2.3], { dx: 0, dy: -30, color: C.gyro, size: 24, weight: 700, alpha: a, noFog: true, tick: false, font: F_ZH });
      }
      if (aMass > .004) T3.label('驱动 u(t)', [1.5, 0, .26], { dx: 36, dy: 0, align: 'left', color: C.dim, size: 17, font: F_ZH, alpha: aMass, noFog: true });
      if (aF > .004 && Math.abs(vd) > .05) {
        const c0 = [u, yd, .24];
        VIZ.vec(c0, [vd * .9, 0, 0], { color: C.ink, lw: 3, alpha: aF, label: 'v', size: 20, dx: 14, dy: -14, font: F_MATH, head: .16 });
        const fd = -(omNow / OM0) * vd * .55;                       // F = 2m Ω × v: along ∓y, against the displacement
        if (Math.abs(fd) > .05) VIZ.vec(c0, [0, fd, 0], { color: C.gyroHi, lw: 3.4, alpha: aF, label: 'F', size: 20, dx: 14, dy: -14, font: F_MATH, head: .16, glow: 'rgba(194,243,251,.5)' });
      }
      if (aCap > .004) {
        T3.arrow([u, yd + .2, .24], [u, 1.12, .24], { stroke: C.warn, lw: 1.4, alpha: aCap * .9, head: .09, noFog: true });
        T3.arrow([u, 1.12, .24], [u, yd + .2, .24], { stroke: C.warn, lw: 1.4, alpha: aCap * .9, head: .09, noFog: true });
        T3.arrow([u, yd - .2, .24], [u, -1.12, .24], { stroke: C.warn, lw: 1.4, alpha: aCap * .9, head: .09, noFog: true });
        T3.arrow([u, -1.12, .24], [u, yd - .2, .24], { stroke: C.warn, lw: 1.4, alpha: aCap * .9, head: .09, noFog: true });
        T3.label('C₁', [.78, 1.16, .24], { dx: 34, dy: 0, align: 'left', color: C.dim, size: 18, font: F_MATH, alpha: aCap, noFog: true });
        T3.label('C₂', [.78, -1.16, .24], { dx: 34, dy: 0, align: 'left', color: C.dim, size: 18, font: F_MATH, alpha: aCap, noFog: true });
      }
      T3.end();
      T3.drawLabels();
      ctx.restore();
      // ---- the readouts on the world
      const hx0 = 1040;
      if (aL0 > .004) {
        text('陀螺仪', hx0, 192, { size: 30, weight: 700, color: C.gyroHi, alpha: aL0, align: 'left', ls: 2 });
        text('不测角度 θ', hx0, 240, { size: 24, weight: 500, color: C.dim, alpha: aL0, align: 'left' });
        ctx.save(); ctx.font = `500 24px ${F_ZH}`; const wS = ctx.measureText('不测角度 θ').width; ctx.globalAlpha = aL0 * .9; ctx.strokeStyle = C.bad; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(hx0 - 4, 240); ctx.lineTo(hx0 + wS + 4, 240); ctx.stroke(); ctx.restore();
        text('测的是角速度 Ω', hx0, 288, { size: 28, weight: 700, color: C.gyro, alpha: aL0, align: 'left' });
      }
      if (aK > .004) kpi(hx0, 184, '芯片绕 z 的角速度 Ω', omDeg.toFixed(1), { alpha: aK, size: 38, gap: 44, unit: '°/s', unitDx: 124, color: C.gyro });
      if (aLine > .004) text('轨迹是一条直线', hx0, 292, { size: 21, weight: 500, color: C.ink, alpha: aLine, align: 'left' });
      if (aF > .004) {
        text('F = 2 m · Ω × v', hx0, 292, { font: F_MATH, size: 32, weight: 600, color: C.ink, alpha: aF, align: 'left' });
        text('科里奥利力，垂直于振动速度', hx0, 330, { size: 17, color: C.dim, alpha: aF, align: 'left' });
      }
      if (aRate > .004) tag(hx0, 374, '无接触 · 无磨损', { color: C.gyro, size: 17, alpha: aRate });
      const entries = [];
      if (aTrail > .004) entries.push(['质量块轨迹', C.gyro]);
      if (aF > .004) entries.push(['振动速度 v', C.ink], ['科里奥利力 F', C.gyroHi]);
      if (aCap > .004) entries.push(['间隙 d₁ / d₂', C.warn]);
      if (entries.length) VIZ.legend(150, 858, entries, { alpha: 1, size: 18, gap: 30 });
      // ---- the panel
      const hx = 1368, hw = 478, wx = hx + 20, ww = hw - 40;
      // the drive and the deflection, on the demo clock
      const yA = 150, hA = 212;
      panel(hx, yA, hw, hA, { alpha: aMass, title: 'PROOF MASS  ·  驱动 u 与偏转 y（慢放）' });
      if (aMass > .004) {
        scopeWin(wx, yA + 44, ww, 124, kNow, Math.round(2.5 * PER), [{ arr: XN, color: C.dim, lw: 1.5 }, { arr: YN, color: C.gyro, lw: 2.4, glow: 'rgba(90,208,230,.5)' }], { vmin: -1.1, vmax: 1.1, alpha: aMass });
        VIZ.legend(wx + 2, yA + 190, [['驱动 u', C.dim], ['偏转 y（放大）', C.gyro]], { alpha: aMass, size: 15, gap: 26 });
        text('t →', wx + ww - 6, yA + 190, { font: F_EN, size: 13, color: C.dim, align: 'right', alpha: aMass });
      }
      // the deflection against the rate: a straight line through the origin
      const yB = 378, hB = 252;
      panel(hx, yB, hw, hB, { alpha: aSweep, title: 'DEFLECTION ∝ Ω  ·  偏转幅度随角速度' });
      if (aSweep > .004) {
        const px = wx + 34, pw = ww - 60, py = yB + 62, ph = 126, ax = py + ph, val = j => SW[j] * MAG / AMP;
        text('偏转 / 振幅', px, yB + 50, { size: 13, color: C.dim, align: 'left', alpha: aSweep });
        text('Ω (°/s)', px + pw, yB + 50, { size: 13, color: C.dim, align: 'right', alpha: aSweep });
        VIZ.axisH(px, ax, pw, SWOMAX * DEG, { alpha: aSweep, n: 4, fmt: v => v.toFixed(0) });
        // revealed up to the largest rate reached so far, so the sweep draws the line itself
        const ph5 = clamp((lt - CU[5]) / (CU[6] - CU[5])), peak = lt >= CU[6] ? 1 : Math.sin(Math.PI * Math.min(ph5, .5));
        const kr = Math.min(SWN, (1 + .9 * peak) / 2.4 * SWN), jm = Math.min(SWN - 1, Math.floor(kr)), vEnd = val(jm) + (val(jm + 1) - val(jm)) * (kr - jm);
        ctx.save(); ctx.globalAlpha = aSweep; ctx.strokeStyle = C.gyro; ctx.lineWidth = 2.6; ctx.lineJoin = 'round'; ctx.shadowColor = 'rgba(90,208,230,.5)'; ctx.shadowBlur = 10;
        ctx.beginPath(); ctx.moveTo(px, ax); for (let j = 1; j <= jm; j++) ctx.lineTo(px + pw * j / SWN, ax - ph * val(j)); ctx.lineTo(px + pw * kr / SWN, ax - ph * vEnd); ctx.stroke(); ctx.restore();
        // the rate of this moment, on the line
        const oc = clamp(omNow / SWOMAX) * SWN, jc = Math.min(SWN - 1, Math.floor(oc)), vc = val(jc) + (val(jc + 1) - val(jc)) * (oc - jc);
        ctx.save(); ctx.globalAlpha = aSweep; ctx.fillStyle = C.ink; ctx.beginPath(); ctx.arc(px + pw * oc / SWN, ax - ph * vc, 5, 0, TAU); ctx.fill(); ctx.restore();
        kpi(wx + 2, yB + hB - 44, 'Ω', omDeg.toFixed(1), { alpha: aSweep, size: 24, gap: 28, unit: '°/s', unitDx: 74, color: C.gyro });
        text('偏转放大 ' + (MAG / 1e4).toFixed(1) + ' ×10⁴', wx + ww - 4, yB + hB - 26, { size: 14, color: C.dim, align: 'right', alpha: aSweep });
      }
      // the electrodes, then the output rate
      const yC = 646, hC = 214, aCapT = aCap * (1 - aRate), dcs = Math.ceil(dcMax / 50) * 50 + 20;
      if (aCapT > .004) {
        panel(hx, yC, hw, hC, { alpha: aCapT, title: 'CAPACITIVE SENSE  ·  ΔC = C₁ − C₂' });
        scopeWin(wx, yC + 44, ww, 104, kNow, Math.round(2.5 * PER), [{ arr: C1N, color: C.dim, lw: 1.2 }, { arr: C2N, color: C.dim, lw: 1.2 }, { arr: DCN, color: C.gyroHi, lw: 2.4, glow: 'rgba(194,243,251,.5)' }], { vmin: -dcs, vmax: dcs, alpha: aCapT });
        kpi(wx + 2, yC + 158, 'ΔC / C₀', DCN[kNow].toFixed(0), { alpha: aCapT, size: 26, gap: 30, unit: 'ppm', unitDx: 92, color: C.gyroHi });
        VIZ.legend(wx + 230, yC + 188, [['C₁', C.dim], ['C₂', C.dim], ['ΔC', C.gyroHi]], { alpha: aCapT, size: 14, gap: 18 });
      }
      if (aRate > .004) {
        panel(hx, yC, hw, hC, { alpha: aRate, title: 'OUTPUT RATE  ·  每秒读数' });
        kpi(wx + 2, yC + 52, '输出率', '' + HZ, { alpha: aRate, size: 44, gap: 46, unit: 'Hz', unitDx: 112, color: C.gyro });
        text('每秒 ' + HZ + ' 次读数', wx + 236, yC + 98, { size: 18, color: C.ink, alpha: aRate, align: 'left' });
        VIZ.wave(wx, yC + 122, ww, 60, [{ t: TGZ, v: GZ, color: C.gyro, lw: 1.4, head: false }], { T: 1, vmin: -GZS, vmax: GZS, alpha: aRate, pad: 8, grid: false });
        // every reading is a discrete sample: one mark each
        ctx.save(); ctx.globalAlpha = aRate; ctx.fillStyle = C.gyroHi;
        for (let k = 0; k < GZ.length; k++) ctx.fillRect(wx + 8 + (ww - 16) * TGZ[k] - 1.5, yC + 122 + 52 - 44 * (GZ[k] + GZS) / (2 * GZS) - 1.5, 3, 3);
        ctx.restore();
        text('陀螺仪 z 轴 · 飞行仿真中 1 秒内的 ' + GZ.length + ' 个样本', wx + 2, yC + 200, { size: 14, color: C.dim, align: 'left', alpha: aRate });
      }
    },
  });
})();
