// ======================================================================== Ⅱ · integration: two sensors, complementary
// The bench recording of RUN.static, replayed: a sensor board tilted by hand, shaken from its
// 5th to its 9th second, turned about z throughout. Nothing here is drawn by hand. The solid
// board is the recording's own attitude; the outline is one of its four estimates of the tilt,
// introduced on the line that explains it; the amber arrow is the accelerometer's own reading
// of gravity (its length is the board's height, so it lands on the true vertical marked on the
// floor while the sensor is still, and swings when the hand shakes); every number is a mean of
// the recording's errors over its shake window and over the rest.
//
// Layout: the world on the left, three panels on the right. Top: the accelerometer and the gyro
// alone, 0-24°. Middle: the two fused estimates on a far finer scale, against the half-degree
// line. Bottom: the numbers the lines quote. On the last two lines the top plot becomes the
// yaw, which gravity cannot see.
//
// Camera: found with findcam.mjs's projection (focal 1767 px at 34°). With the target 0.85 m
// under the board at 5.4 m and a pitch of 36°, the board sits at canvas (660, 454), the floor
// point under it at y≈785, the top of the z axis at y≈275 - clear of the chapter tag (y 130),
// the panel (x 1340) and the subtitle band (y 890).
(() => {
  const ST = RUN.static, D2R = IMU.D2R, dt = ST.dt, N = ST.t.length, T = N * dt;
  const TT = Array.from({ length: N }, (_, k) => k * dt);
  const toDeg = a => Float64Array.from(a, v => v / D2R);
  const accE = toDeg(ST.accErr), gyroE = toDeg(ST.gyroErr), compE = toDeg(ST.compErr), mahE = toDeg(ST.mahonyErr);
  const yawT = toDeg(ST.yaw), yawM = toDeg(ST.mahonyYaw), yawG = toDeg(ST.gyroYaw);
  // the shake window, read from the recording's own vibration flag
  let vA = -1, vB = -1;
  for (let k = 0; k < N; k++) if (ST.vib[k] > 0) { if (vA < 0) vA = ST.t[k]; vB = ST.t[k]; }
  const mean = (a, lo, hi) => { let s = 0, c = 0; for (let k = Math.round(lo / dt); k < Math.round(hi / dt); k++) { s += a[k]; c++; } return s / c; };
  const ERR = { acc: [mean(accE, vA, vB), mean(accE, vB, T)], comp: [mean(compE, vA, vB), mean(compE, vB, T)], mah: [mean(mahE, vA, vB), mean(mahE, vB, T)] };
  const gyroEnd = gyroE[N - 1];
  const yawOff = { mah: Math.abs(IMU.wrapPi(ST.mahonyYaw[N - 1] - ST.yaw[N - 1])) / D2R, gyro: Math.abs(IMU.wrapPi(ST.gyroYaw[N - 1] - ST.yaw[N - 1])) / D2R };
  const fd = v => v >= 10 ? v.toFixed(1) : v.toFixed(2);
  // the yaw plot's gap between the truth and Mahony's estimate, thinned to every tenth of a second
  const GAP = []; for (let k = 0; k < N; k += 20) GAP.push(k); GAP.push(N - 1);
  const RT = Array.from({ length: N }, (_, k) => IMU.rotFromEuler(ST.roll[k], ST.pitch[k], ST.yaw[k]));   // the true attitude, every sample
  const RATE = .5, T0 = 2.6;                 // the recording plays at half speed from T0: its shake falls on line 2, its end on line 7
  const PB = [0, 0, 1.25], HB = [.55, .36, .035];   // the board: where it floats, and its half-size
  const LIT = (() => { const l = [.45, -.6, .75], n = Math.hypot(l[0], l[1], l[2]); return l.map(v => v / n); })();   // the renderer's light
  const CN8 = [[-1, -1, -1], [1, -1, -1], [-1, 1, -1], [1, 1, -1], [-1, -1, 1], [1, -1, 1], [-1, 1, 1], [1, 1, 1]];
  const FACES = [[[0, 2, 3, 1], 2, -1], [[4, 5, 7, 6], 2, 1], [[0, 1, 5, 4], 1, -1], [[2, 3, 7, 6], 1, 1], [[0, 2, 6, 4], 0, -1], [[1, 3, 7, 5], 0, 1]];
  const corners = (c, R, h) => CN8.map(q => { const v = IMU.mulv(R, [q[0] * h[0], q[1] * h[1], q[2] * h[2]]); return [c[0] + v[0], c[1] + v[1], c[2] + v[2]]; });
  // a rotated box: six flat-shaded faces through T3.poly (T3.box is axis-aligned only), shaded and culled the way T3.box does it
  function slab(c, R, h, fill, o = {}) {
    const a = o.alpha ?? 1; if (a <= .004) return;
    const P = corners(c, R, h), eye = T3.eye();
    for (const [f, ax, sg] of FACES) {
      const q = P[f[0]], r = P[f[2]], n = [R[ax] * sg, R[3 + ax] * sg, R[6 + ax] * sg];
      const d = [(q[0] + r[0]) * .5 - eye[0], (q[1] + r[1]) * .5 - eye[1], (q[2] + r[2]) * .5 - eye[2]];
      if (n[0] * d[0] + n[1] * d[1] + n[2] * d[2] >= 0) continue;        // turned away from the camera
      const g = .66 + .5 * Math.max(0, n[0] * LIT[0] + n[1] * LIT[1] + n[2] * LIT[2]);
      T3.poly([P[f[0]], P[f[1]], P[f[2]], P[f[3]]], { fill: `rgb(${fill.map(v => Math.round(Math.min(255, v * g))).join(',')})`, stroke: o.stroke || null, lw: o.lw ?? 1, alpha: a, noFog: true });
    }
    return P;
  }
  // the same box as an outline
  function wire(P, o) {
    const a = o.alpha ?? 1; if (a <= .004) return;
    const st = { stroke: o.color, lw: o.lw ?? 2.2, alpha: a, noFog: true };
    T3.line([P[0], P[1], P[3], P[2], P[0]], st);
    T3.line([P[4], P[5], P[7], P[6], P[4]], st);
    for (let i = 0; i < 4; i++) T3.line([P[i], P[i + 4]], st);
  }
  // a legend whose entries fade one by one
  function legendA(x, y, entries, o = {}) {
    const size = o.size || 17; let cx = x;
    for (const e of entries) {
      const a = (o.alpha ?? 1) * (e.alpha ?? 1);
      ctx.font = `600 ${size}px ${F_ZH}`; const w = ctx.measureText(e.s).width;
      if (a > .02) {
        ctx.save(); ctx.globalAlpha = a; ctx.fillStyle = e.color; ctx.fillRect(cx, y - 4, 22, 5); ctx.restore();
        text(e.s, cx + 30, y, { size, weight: 600, color: C.ink, align: 'left', alpha: a * .95, glow: o.halo ? 'rgba(0,0,0,.9)' : null, blur: o.blur ?? 6 });
      }
      cx += 30 + w + (o.gap ?? 26);
    }
  }
  const S1 = scene({
    key: 'fusion', mb: 1, bloom: .9,
    ch: ['Ⅱ', '积分', 'INTEGRATION'],
    sfx: [{ k: 2, off: .3, name: 'hit' }, { k: 5, off: .2, name: 'tick' }, { k: 6, off: .3, name: 'tick' }],
    draw(lt, d) {
      const u = clamp(lt / d), s = (a, b) => sstep(a, b, lt);
      bg(lt, .7, [.08, .18, .34]);
      const tau = clamp((lt - T0) * RATE, 0, T), k = Math.min(N - 1, Math.round(tau / dt));
      // ---- what is revealed when: the outline follows the line that explains it, the curves stay once introduced
      const aBoard = s(.5, 1.4), aGrav = s(cue(0) + 1.0, cue(0) + 2.0);
      const aAcc = s(cue(2) - .2, cue(2) + .5) * (1 - s(cue(3) - .2, cue(3) + .5));
      const aGyro = s(cue(3) - .2, cue(3) + .5) * (1 - s(cue(4) - .2, cue(4) + .5));
      const aComp = s(cue(4) - .2, cue(4) + .5) * (1 - s(cue(6) - .2, cue(6) + .5));
      const aMah = s(cue(6) - .2, cue(6) + .5);
      const cAcc = s(cue(2) - .2, cue(2) + .5), cGyro = s(cue(3) - .2, cue(3) + .5), cComp = s(cue(4) - .2, cue(4) + .5), cMah = s(cue(6) - .2, cue(6) + .5);
      const aTilt = 1 - s(cue(7) - .7, cue(7) - .1), aYaw = s(cue(7) + .05, cue(7) + .7);
      const aArc = s(cue(8) - .1, cue(8) + .6);
      const aShake = s(cue(2) + .1, cue(2) + .5) * ST.vib[k];
      const aName = Math.max(aAcc, aGyro, aComp, aMah);
      const aNum = s(cue(2) + 2.4, cue(2) + 3.0) * clamp((aName - .5) * 2);
      // ---- the world
      const R = RT[k];
      T3.orbit([0, 0, .85], 5.4, (-52 + 7 * u) * D2R, (36 + 1.5 * Math.sin(lt * .17) + 12 * aYaw) * D2R, 34);
      ctx.save(); ctx.translate(-300, 20);
      T3.begin();
      VIZ.floor({ at: [0, 0, 0], r: 1.45, pool: 1 });
      slab(PB, R, HB, [36, 120, 104], { alpha: aBoard, stroke: 'rgba(201,247,220,.6)', lw: 1.2 });
      const PC = T3.add(PB, IMU.mulv(R, [.09, .03, HB[2] + .022]));           // the chip on the board
      slab(PC, R, [.12, .12, .022], [60, 66, 92], { alpha: aBoard, stroke: 'rgba(233,238,245,.55)', lw: 1 });
      T3.ring([0, 0, .015], .14, [0, 0, 1], { stroke: C.truth, lw: 2.2, alpha: .95 * aGrav, noFog: true, seg: 40 });   // where the true vertical meets the floor
      T3.end();
      // second pass: lines and outlines, on top of the solid board whatever their depth, and all the labels
      // (begin() clears the labels too, so nothing that pins a label is drawn before this one)
      T3.begin();
      T3.line([PB, [0, 0, .02]], { stroke: C.truth, lw: 1.2, alpha: .6 * aGrav, noFog: true });
      const gU = IMU.mulv(R, ST.acc[k]), gN = IMU.norm(gU) || 1;
      VIZ.vec(PB, [-gU[0] / gN * PB[2], -gU[1] / gN * PB[2], -gU[2] / gN * PB[2]], { color: C.acc, scale: 1, lw: 3.6, alpha: aGrav, head: .2, glow: 'rgba(255,180,84,.45)' });
      // the body frame without its axis letters: at this camera the y label reached into the
      // panel column (the gate caught it at x = 1388), and the labels add nothing here
      VIZ.frame(R, PB, { len: .42, alpha: aBoard, lw: 2, head: .1, size: 17, discR: .045, labels: false });
      // the outline: one of the four estimates of the tilt. The accelerometer's and the complementary filter's
      // know no yaw, so they are shown at the true yaw and judged on the tilt alone; the gyro's and Mahony's
      // carry their own yaw.
      const HG = [HB[0] * 1.08, HB[1] * 1.08, HB[2] * 2.6];
      const ests = [[aAcc, ST.accRoll[k], ST.accPitch[k], ST.yaw[k], C.acc, '加速度计'], [aGyro, ST.gyroRoll[k], ST.gyroPitch[k], ST.gyroYaw[k], C.gyro, '陀螺积分'],
                    [aComp, ST.compRoll[k], ST.compPitch[k], ST.yaw[k], C.est, '互补滤波'], [aMah, ST.mahonyRoll[k], ST.mahonyPitch[k], ST.mahonyYaw[k], C.estHi, '马霍尼']];
      let cur = null;
      for (const [a, r, p, y, col, name] of ests) {
        if (a > .004) wire(corners(PB, IMU.rotFromEuler(r, p, y), HG), { color: col, alpha: a, lw: 2.4 });
        if (a > .5) cur = [name, col, a];
      }
      if (aArc > .004) VIZ.rotArc(PB, [0, 0, 1], IMU.unit([R[0], R[3], 0]), 2.6 * eout(clamp((lt - cue(8)) / 3.4)), .95, { color: C.gyro, lw: 3, alpha: aArc, step: .05, head: .2 });
      T3.label('IMU', T3.add(PC, IMU.mulv(R, [0, 0, .022])), { color: C.ink, size: 15, weight: 600, alpha: aBoard, noFog: true, font: F_EN });
      if (aGrav > .02) T3.label('加速度计看见的重力', [0, 0, .35], { dx: 46, dy: 0, align: 'left', color: C.acc, size: 20, weight: 700, alpha: aGrav, noFog: true, font: F_ZH });
      if (cur && cur[2] > .02) T3.label(cur[0], [0, 0, PB[2] + .37], { dx: 250, dy: -4, align: 'left', color: cur[1], size: 20, weight: 700, alpha: cur[2], noFog: true, font: F_ZH });
      if (aArc > .02) T3.label('绕重力轴转，读数不变', [0, 0, PB[2] + .95], { dx: 150, dy: -6, align: 'left', color: C.gyro, size: 20, weight: 700, alpha: aArc, noFog: true, font: F_ZH });
      T3.end();
      T3.drawLabels();
      ctx.restore();
      // the legend, top left of the world: over the dark far floor, not over the lit pool (the pool reaches
      // x 142-1178 and y 500-1080 on the canvas, so the usual place under the world is inside it)
      if (aBoard * clamp((aName - .5) * 2) > .02 && cur) legendA(150, 176, [{ s: '真值', color: C.truth }, { s: cur[0], color: cur[1] }], { alpha: aBoard * clamp((aName - .5) * 2), size: 19, gap: 34, halo: true });
      // what the line is about, beside the board
      if (aShake > .02) tag(1040, 548, '手里晃动中', { color: C.bad, fill: 'rgba(255,92,108,.12)', font: F_ZH, size: 18, alpha: aShake });
      const aHi = s(cue(4) + 1.4, cue(4) + 2.0) * (1 - s(cue(6) - .3, cue(6) + .1)), aLo = s(cue(4) + 3.3, cue(4) + 3.9) * (1 - s(cue(6) - .3, cue(6) + .1));
      if (aHi > .02) tag(1040, 548, '陀螺仪管高频', { color: C.gyro, fill: 'rgba(90,208,230,.12)', font: F_ZH, size: 18, alpha: aHi });
      if (aLo > .02) tag(1040, 594, '加速度计管低频', { color: C.acc, fill: 'rgba(255,180,84,.12)', font: F_ZH, size: 18, alpha: aLo });
      const aQ = s(cue(6) + 2.4, cue(6) + 3.0);
      if (aQ > .02) tag(1040, 548, '四元数 · 任意姿态', { color: C.estHi, fill: 'rgba(227,214,255,.12)', font: F_ZH, size: 18, alpha: aQ });
      // the number the line quotes: the mean error of the estimate on show (above the pool's edge, y 473)
      if (aNum > .02 && cur) {
        const [name, col] = cur;
        const val = name === '加速度计' ? ERR.acc[0] : name === '互补滤波' ? ERR.comp[0] : name === '马霍尼' ? ERR.mah[0] : gyroEnd;
        kpi(1040, 380, name + (name === '陀螺积分' ? ' · 20 秒后偏离' : ' · 晃动时平均偏离'), fd(val), { alpha: aNum, size: 34, gap: 34, color: col, unit: '°', unitDx: fd(val).length * 20.4 + 10 });
      }

      // ---- the panel column
      const hx = 1368, hw = 478, ax = 1404, aw = 422, ay = 208, ah = 204;
      const Xt = t => ax + aw * t / T;
      const scopeX = (y, a) => {
        if (a <= .02) return;
        for (const q of [0, 5, 10, 15, 20]) text(q === 20 ? '20 秒' : String(q), Xt(q), y, { font: F_MONO, size: 13, color: C.dim, alpha: a * .9 });
      };
      const band = (y0, h, a) => {
        ctx.save(); ctx.globalAlpha = a * .10; ctx.fillStyle = C.bad; ctx.fillRect(Xt(vA), y0, Xt(vB) - Xt(vA), h); ctx.restore();
        text('晃动 ' + Math.round(vA) + '–' + Math.round(vB) + ' s', Xt((vA + vB) / 2), y0 - 11, { size: 13, weight: 500, color: C.bad, alpha: a });
      };
      const aA = s(.4, 1.2);
      panel(hx, 150, hw, 290, { alpha: aA, title: aTilt > .5 ? 'ACCELEROMETER AND GYRO · 误差 · 0.5× 慢放' : 'YAW · 偏航角' });
      // the accelerometer and the gyro alone
      if (aA * aTilt > .02) {
        const a = aA * aTilt, Y = v => ay + ah - ah * v / 24;
        for (const v of [0, 8, 16, 24]) text(v === 24 ? '24°' : String(v), ax - 6, Y(v), { font: F_MONO, size: 12, color: C.dim, align: 'right', alpha: a });
        scopeX(ay + ah + 19, a);
        if (a > .02) band(ay, ah, a);
        ctx.save(); ctx.beginPath(); ctx.rect(ax, ay, aw, ah); ctx.clip();            // wave() does not clip: the shake peaks must not leave the plot
        VIZ.wave(ax, ay, aw, ah, [
          { t: TT, v: accE, color: C.acc, lw: 2.4, to: tau, alpha: cAcc },
          { t: TT, v: gyroE, color: C.gyro, lw: 2.2, to: tau, alpha: cGyro },
        ], { T, vmin: 0, vmax: 24, gridStep: 8, cursor: tau, alpha: a, pad: 0 });
        ctx.restore();
        if (a * cGyro > .02) text('陀螺积分', ax + aw - 8, Y(gyroEnd) - 18, { size: 16, weight: 600, color: C.gyro, align: 'right', alpha: a * cGyro });
        if (a * cAcc > .02) text('加速度计', ax + aw - 8, ay + ah - 18, { size: 16, weight: 600, color: C.acc, align: 'right', alpha: a * cAcc });
      }
      // the yaw: the truth against the two estimates that integrate the gyro
      if (aA * aYaw > .02) {
        const a = aA * aYaw, Y = v => ay + ah - ah * (v + 50) / 100;
        for (const v of [-50, -25, 0, 25, 50]) text(v === 50 ? '50°' : String(v), ax - 6, Y(v), { font: F_MONO, size: 12, color: C.dim, align: 'right', alpha: a });
        scopeX(ay + ah + 19, a);
        band(ay, ah, a * .7);
        ctx.save(); ctx.beginPath(); ctx.rect(ax, ay, aw, ah); ctx.clip();
        ctx.save(); ctx.globalAlpha = a * .18; ctx.fillStyle = C.bad; ctx.beginPath();      // the gap between the truth and Mahony's yaw
        for (let i = 0; i < GAP.length; i++) { const q = GAP[i]; if (i === 0) ctx.moveTo(Xt(TT[q]), Y(yawT[q])); else ctx.lineTo(Xt(TT[q]), Y(yawT[q])); }
        for (let i = GAP.length - 1; i >= 0; i--) { const q = GAP[i]; ctx.lineTo(Xt(TT[q]), Y(yawM[q])); }
        ctx.closePath(); ctx.fill(); ctx.restore();
        VIZ.wave(ax, ay, aw, ah, [
          { t: TT, v: yawT, color: C.truth, lw: 2.6, to: tau },
          { t: TT, v: yawM, color: C.est, lw: 2.2, to: tau },
          { t: TT, v: yawG, color: C.gyro, lw: 1.8, to: tau, alpha: .8 },
        ], { T, vmin: -50, vmax: 50, gridStep: 25, cursor: tau, alpha: a, pad: 0 });
        ctx.restore();
        VIZ.legend(ax + 4, 392, [['真值', C.truth], ['马霍尼', C.est], ['陀螺积分', C.gyro]], { alpha: a, size: 15, gap: 18 });
        text('重力对偏航没有约束', ax + 12, 364, { size: 17, weight: 600, color: C.bad, align: 'left', alpha: a });
        kpi(ax + aw - 6, 214, '偏航误差 · 20 秒后', fd(yawOff.mah) + '°', { alpha: a, size: 28, gap: 30, color: C.est, align: 'right' });
      }
      // the two fused estimates, on a finer scale, against the half-degree line
      const aB = s(cue(4) - .3, cue(4) + .4);
      if (aB > .004) {
        panel(hx, 456, hw, 244, { alpha: aB, title: 'FUSED ESTIMATES · 融合后的误差' });
        const by = 514, bh = 124, Y = v => by + bh - bh * v / 2;
        for (const v of [0, .5, 1, 1.5, 2]) text(v === 2 ? '2°' : String(v), ax - 6, Y(v), { font: F_MONO, size: 12, color: v === .5 ? C.warn : C.dim, align: 'right', alpha: aB, weight: v === .5 ? 600 : 400 });
        scopeX(by + bh + 19, aB);
        if (aB > .02) band(by, bh, aB);
        ctx.save(); ctx.beginPath(); ctx.rect(ax, by, aw, bh); ctx.clip();
        ctx.save(); ctx.globalAlpha = aB * .85; ctx.strokeStyle = C.warn; ctx.lineWidth = 1.2; ctx.setLineDash([5, 5]);
        ctx.beginPath(); ctx.moveTo(ax, Y(.5)); ctx.lineTo(ax + aw, Y(.5)); ctx.stroke(); ctx.restore();
        VIZ.wave(ax, by, aw, bh, [
          { t: TT, v: compE, color: C.est, lw: 2.6, to: tau, alpha: cComp },
          { t: TT, v: mahE, color: C.estHi, lw: 2.2, to: tau, alpha: cMah },
        ], { T, vmin: 0, vmax: 2, gridStep: .5, cursor: tau, alpha: aB, pad: 0 });
        ctx.restore();
        legendA(ax, 684, [{ s: '互补滤波', color: C.est, alpha: cComp }, { s: '马霍尼', color: C.estHi, alpha: cMah }, { s: '半度线', color: C.warn }], { alpha: aB });
      }
      // the numbers the lines quote
      const aC = s(cue(2) + 2.2, cue(2) + 2.8);
      if (aC > .004) {
        panel(hx, 716, hw, 144, { alpha: aC, title: 'MEAN TILT ERROR · 平均误差' });
        table(1392, 766, [{ label: '', w: 190 }, { label: '晃动 ' + Math.round(vA) + '–' + Math.round(vB) + ' s', w: 124, align: 'right' }, { label: '拿稳 ' + Math.round(vB) + '–' + Math.round(T) + ' s', w: 124, align: 'right' }], [
          { cells: ['加速度计', fd(ERR.acc[0]) + '°', fd(ERR.acc[1]) + '°'], color: C.acc, alpha: 1 },
          { cells: ['互补滤波', fd(ERR.comp[0]) + '°', fd(ERR.comp[1]) + '°'], color: C.est, alpha: cComp },
          { cells: ['马霍尼', fd(ERR.mah[0]) + '°', fd(ERR.mah[1]) + '°'], color: C.estHi, alpha: cMah },
        ], { alpha: aC, rh: 24, hs: 14, fs: 16 });
      }
      S1.dbg = { aGrav, aAcc, aGyro, aComp, aMah, cAcc, cGyro, cComp, cMah, aYaw, aArc, aShake, aHi, aLo, aQ, aNum, aB, aC, tau };   // TEMP-CHECK
    },
  });
})();
