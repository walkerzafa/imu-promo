// ======================================================================== Ⅲ · estimation: preintegration
// Between two keyframes sit dozens of IMU samples; preintegration folds them into three
// deltas that do not depend on the poses at either end, and a first-order Jacobian corrects
// those deltas when the bias estimate changes. Everything on screen is RUN:
//
//   the two keyframes   RUN.flight's pose 0.5 s apart, at the start and the end of the
//                       window the core preintegrated (RUN.pre.fix.i0 … i1)
//   the samples         RUN.imu's gyro and accelerometer over that window (100 of them)
//   the three deltas    RUN.pre.s50: ΔR, Δv, Δp, and their growth sample by sample (hist)
//   the bias correction RUN.pre.fix: the deltas with the biases at zero (base), re-integrated
//                       with the true biases (exact), and corrected to first order (dvLin, dpLin)
//
// Two things here are diagrams, not measurements, and nothing numeric is taken from them:
// the small moves the optimiser makes (lines 1-2) and the rigid motion of line 4. The arc of
// ΔR is drawn with its angle magnified ×8 (3.9° would be invisible); its label gives the true
// angle. The change a bias makes to Δv and Δp is drawn enlarged, by a factor computed from
// RUN so that it is a quarter of the arrow; the panel gives the numbers.
//
// Layout: the world on the left, three panels on the right.
(() => {
  const FL = RUN.flight, IM = RUN.imu, PR = RUN.pre, S = PR.s50, FX = PR.fix, D2R = Math.PI / 180;
  const { add, sub, scl, norm, mulv, mulR, transp, rvOf, rotFromRV, dot, unit } = IMU;
  const i0 = FX.i0, i1 = FX.i1, fA = 2 * i0, fB = 2 * i1;        // the window in IMU samples, and in the flight (400 Hz)
  const PA = FL.p[fA].slice(), PB = FL.p[fB].slice(), RA = FL.R[fA].slice(), RB = FL.R[fB].slice();
  const TW = FX.dt, nS = S.hist.length, IMDT = IM.dt, HZ = Math.round(1 / IMDT);
  const xA = [RA[0], RA[3], RA[6]], zA = [RA[2], RA[5], RA[8]];    // keyframe i's x and z axes in the world
  // the three deltas, as they are drawn: in keyframe i's frame, then in the world
  const dV = mulv(RA, scl(S.dv, 1 / norm(S.dv))), dP = mulv(RA, scl(S.dp, 1 / norm(S.dp)));
  const axR = mulv(RA, scl(rvOf(S.dR), 1 / S.ang)), fR = unit(sub(xA, scl(axR, dot(xA, axR))));
  const SV = .5 / S.speed, SP = .46 / S.dist, KR = 8;              // display scales: half a metre of arrow, and ×8 on the arc
  const angS = S.ang / D2R;
  // the samples of the window, for the panel, and the growth of the deltas
  const TS = [], GX = [], GY = [], GZ = [], AZ = [], hT = [], hAng = [], hSpd = [], hDst = [];
  for (let k = i0; k < i1; k++) { TS.push((k - i0 + .5) * IMDT); GX.push(IM.gyro[k][0] / D2R); GY.push(IM.gyro[k][1] / D2R); GZ.push(IM.gyro[k][2] / D2R); AZ.push(IM.acc[k][2]); }
  for (let k = 0; k < nS; k++) { hT.push((k + 1) * IMDT); hAng.push(S.hist[k].ang / D2R); hSpd.push(S.hist[k].speed); hDst.push(S.hist[k].dist); }
  // where the samples are drawn: along the line from keyframe i to keyframe j, scattered a little about it
  const swarm = [];
  for (let k = 0; k < nS; k++) {
    const u = (k + .5) / nS;
    swarm.push([lerp(PA[0], PB[0], u) + (hash1(k * 3.17 + .5) - .5) * .07, lerp(PA[1], PB[1], u) + (hash1(k * 5.71 + 1.5) - .5) * .07, lerp(PA[2], PB[2], u) + (hash1(k * 7.93 + 2.5) - .5) * .07]);
  }
  // the bias correction, three ways, and what is left over
  const bG = norm(FX.dbg) / D2R, bA = norm(FX.dba);
  const dvMove = norm(sub(FX.exact.dv, FX.base.dv)), dpMove = norm(sub(FX.exact.dp, FX.base.dp));
  const relV = norm(sub(FX.dvLin, FX.exact.dv)) / dvMove, relP = norm(sub(FX.dpLin, FX.exact.dp)) / dpMove;
  const rLin = mulR(FX.base.dR, rotFromRV(mulv(FX.base.JR, FX.dbg)));
  const angB = FX.base.ang / D2R, angE = FX.exact.ang / D2R, angL = norm(rvOf(rLin)) / D2R;
  const relR = norm(rvOf(mulR(transp(FX.exact.dR), rLin))) / Math.max(1e-12, norm(rvOf(mulR(transp(FX.base.dR), FX.exact.dR))));
  const nV3 = [norm(FX.base.dv), norm(FX.exact.dv), norm(FX.dvLin)], nP3 = [norm(FX.base.dp), norm(FX.exact.dp), norm(FX.dpLin)];
  // the change the bias makes, enlarged so that it can be seen: a quarter of the arrow
  const KV = .25 * nV3[0] / dvMove, KP = .25 * nP3[0] / dpMove;
  const eV = add(FX.base.dv, scl(sub(FX.exact.dv, FX.base.dv), KV)), lV = add(FX.dvLin, scl(sub(FX.dvLin, FX.base.dv), KV));
  const eP = add(FX.base.dp, scl(sub(FX.exact.dp, FX.base.dp), KP)), lP = add(FX.dpLin, scl(sub(FX.dpLin, FX.base.dp), KP));
  // where the deltas stand, about keyframe i: laid out across the screen rather than along
  // the airframe's nose, because the camera looks square on at the line from keyframe i to
  // keyframe j (the direction the airframe was flying), not at the airframe
  const Y0 = -107 * D2R, R0w = [-Math.sin(Y0), Math.cos(Y0), 0], A0w = [-Math.cos(Y0), -Math.sin(Y0), 0];   // screen right; away from the camera
  const bV = add(PA, scl(R0w, .10)), bP = add(PA, scl(R0w, -.215)), cR = add(PA, add(scl(R0w, .36), scl(zA, .66)));
  // the optimiser's moves: the mm-th move of one keyframe is a small offset and a small turn (a diagram)
  const offOf = (mm, side) => mm < 0 ? [0, 0, 0, 0] : [0, 1, 2, 3].map(n => (hash1(mm * 12.9898 + side * 78.233 + n * 37.719) - .5) * [.17, .17, .10, 20 * D2R][n]);
  const mixOff = (a, b, t) => a.map((v, i) => lerp(v, b[i], t));
  // a legend whose entries can come in one by one
  const legendAt = (x, y, items) => {
    let cx = x; ctx.font = `600 18px ${F_ZH}`;
    for (const [s, col, a] of items) {
      if (a <= .004) continue;
      ctx.save(); ctx.globalAlpha = a; ctx.fillStyle = col; ctx.fillRect(cx, y - 4, 22, 5); ctx.restore();
      text(s, cx + 30, y, { size: 18, weight: 600, color: C.ink, align: 'left', alpha: a * .95 });
      cx += 30 + ctx.measureText(s).width + 30;
    }
  };
  scene({
    key: 'preint', mb: 1, bloom: .9,
    ch: ['Ⅲ', '估计', 'ESTIMATION'],
    sfx: [{ k: 0, off: 2.6, name: 'tick' }, { k: 3, off: 4.8, name: 'hit' }, { k: 3, off: 5.6, name: 'tick' }, { k: 3, off: 6.4, name: 'tick' }, { k: 6, off: .6, name: 'hit' }, { k: 7, off: .8, name: 'hit' }],
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .7, [.08, .18, .34]);
      // ---- what is revealed when
      const aKey = sstep(cue(0) - .3, cue(0) + .6, lt);                 // the two keyframes
      const aB = sstep(cue(0) + .1, cue(0) + .9, lt);                   // the second of them
      const fS = eio(clamp((lt - cue(0) - 1.0) / 2.4));                 // the samples stream in between
      const aS = sstep(cue(0) + .6, cue(0) + 1.2, lt);
      const aAdj = sstep(cue(1) - .2, cue(1) + .6, lt);                 // the optimiser moves the poses
      const aCost = sstep(cue(2) - .2, cue(2) + .6, lt);                // and every move re-integrates
      const aFold = sstep(cue(3) - .1, cue(3) + .5, lt);                // preintegration
      const fold = eio(clamp((lt - cue(3) - .9) / 3.4));                // the samples fold into the deltas
      const aR = sstep(cue(3) + 4.7, cue(3) + 5.2, lt), aV = sstep(cue(3) + 5.5, cue(3) + 6.0, lt), aP = sstep(cue(3) + 6.3, cue(3) + 6.8, lt);
      const aMove = sstep(cue(4) - .2, cue(4) + .7, lt);                // the poses move, the deltas do not care
      const kTr = sstep(cue(4) + .5, cue(4) + 3.0, lt), kRot = sstep(cue(4) + 3.5, cue(4) + 6.2, lt);
      const aBias = sstep(cue(5) + .1, cue(5) + .8, lt);                // the bias estimate changes
      const aEx = sstep(cue(5) + 1.3, cue(5) + 2.0, lt);                // what re-integrating gives
      const aLin = sstep(cue(6) + .2, cue(6) + 1.0, lt);                // the first-order correction
      const aRes = sstep(cue(7) + .5, cue(7) + 1.3, lt);                // how close it lands
      // ---- the optimiser's moves: a new pair of poses every 1.5 s from line 1, each followed by a
      // sweep over every sample; they stop where the fold begins and the true poses come back
      const t1 = cue(1) + .6, PER = 1.5;
      const adjOn = lt >= t1 && lt < cue(3) + .9;
      const m = adjOn ? Math.floor((lt - t1) / PER) : -1, q = adjOn ? ((lt - t1) % PER) / PER : 0;
      const kBack = 1 - sstep(cue(3) - .3, cue(3) + .7, lt);
      const slide = eout(clamp(q / .22));
      const oA = mixOff(offOf(m - 1, 1), offOf(m, 1), slide), oB = mixOff(offOf(m - 1, 2), offOf(m, 2), slide);
      const sweeping = adjOn && q > .22 && q < .78;
      const sweepK = Math.floor(clamp((q - .22) / .5) * nS);
      const nTot = Math.max(1, Math.floor((cue(3) - .3 - t1) / PER) + 1), nDone = adjOn ? Math.max(0, m) + (q >= .78 ? 1 : 0) : 0;
      // ---- the rigid motion of line 4: both keyframes and everything between them, together
      const cMid0 = T3.mix(PA, PB, .5);
      const camYaw = (-107 + 5 * u) * D2R;
      const away = [-Math.cos(camYaw), -Math.sin(camYaw), 0], right = [-Math.sin(camYaw), Math.cos(camYaw), 0];
      const shift = add(add(scl(right, .16 * kTr), scl(away, .10 * kTr)), [0, 0, -.06 * kTr]);
      const Rc = rotFromRV([0, 0, 36 * D2R * kRot]);
      const X = p => add(add(mulv(Rc, sub(p, cMid0)), cMid0), shift), DX = v => mulv(Rc, v);
      // a moved keyframe: its position shifted and turned about the middle, plus the
      // optimiser's small offset; its attitude turned by the rigid motion and the small turn
      const moved = (P, R, o) => [add(X(add(P, o.slice(0, 3))), [0, 0, 0]), mulR(mulR(Rc, rotFromRV([o[3] * .5, o[3] * .3, o[3]])), R)];
      const [pA, RAq] = moved(PA, RA, oA), [pB, RBq] = moved(PB, RB, oB);
      // ---- the camera: close, looking square on at the line from keyframe i to keyframe j, so
      // that it runs to the right across the screen. By the projection (focal 1766 px, 3.4 m,
      // 28°): 519 px per metre; the keyframes land 218 px apart at about (551, 688) and
      // (769, 670) on screen (j is 4 cm higher), the label of the ΔR arc at y≈257.
      const dist = 3.4, pitch = (28 + 2 * sstep(cue(5), cue(5) + 2, lt)) * D2R;
      const tgt = add(X(cMid0), [0, 0, .28]);
      T3.orbit(tgt, dist, camYaw, pitch, 34);
      ctx.save(); ctx.translate(-300, 20);
      // The ground right under the keyframes is 1000 px below the frame at this range, so the
      // pool of light goes on the floor 3 m behind them, where it is seen: a lit ellipse about
      // 1020 x 480 px (rim to rim) centred at (660, 824), under the keyframes and their labels,
      // its rim from y≈584 down. It has to be a second pass: the floor's far sheet is placed by
      // the mean depth of its ring, which here is nearer than a pool that far back, so in one
      // pass the sheet is painted over it. (By the projection: 285 px per metre at 6.2 m.)
      T3.begin();
      VIZ.floor({ at: [0, 0, 0], pool: 0, step: .5, far: 40 });
      T3.end();
      T3.begin();
      VIZ.floor({ at: [cMid0[0] + 3 * A0w[0], cMid0[1] + 3 * A0w[1], 0], r: 1.6, pool: 1, step: .5, far: .01 });
      // ---- the keyframes, and where they were before they moved
      const fOpt = { len: .17, lw: 2.2, head: .1, size: 15, discR: .022 };
      if (kTr > .01 && kRot < .99) {
        VIZ.frame(RA, PA, { ...fOpt, labels: false, alpha: .32 * aMove * kTr * (1 - kRot) });
        VIZ.frame(RB, PB, { ...fOpt, labels: false, alpha: .32 * aMove * kTr * (1 - kRot) });
      }
      VIZ.frame(RAq, pA, { ...fOpt, alpha: aKey, labels: false });
      VIZ.frame(RBq, pB, { ...fOpt, alpha: aKey * aB, labels: false });
      if (aKey > .004) {
        T3.line([pA, pB], { stroke: C.dim, lw: 1.4, alpha: aKey * .6, noFog: true });
        if (fold > .002) T3.line([pA, pB], { stroke: C.est, lw: 3, alpha: aFold * fold * .75, noFog: true, glow: 'rgba(180,140,255,.35)' });
      }
      // ---- the samples between them
      const kf = Math.min(nS - 1, Math.floor(fold * nS)), hv = S.hist[kf];
      if (aS > .004 && fold < .999) {
        const nIn = Math.floor(fS * nS + 1e-6), rest = [], gone = [];
        for (let k = 0; k < nIn; k++) { if (k <= kf) gone.push(swarm[k]); else rest.push(swarm[k]); }
        const nHot = sweeping ? Math.max(0, sweepK - kf - 1) : 0;
        if (nHot > 0) T3.dots(rest.slice(0, nHot), { stroke: C.bad, r: 2.6, alpha: aS });
        if (rest.length > nHot) T3.dots(rest.slice(nHot), { stroke: C.ink, r: 2.1, alpha: aS * .85 });
        if (gone.length) T3.dots(gone, { stroke: C.dim, r: 1.3, alpha: aS * .35 * (1 - fold) });
      }
      // ---- the three deltas, in keyframe i's frame, grown as the samples fold in
      if (aFold > .004 && fold > .002) {
        const vV = scl(DX(dV), hv.speed * SV), vP = scl(DX(dP), hv.dist * SP);
        VIZ.vec(X(bV), vV, { color: C.acc, lw: 4.2, alpha: aFold, head: .2, glow: 'rgba(255,180,84,.4)' });
        VIZ.vec(X(bP), vP, { color: C.accHi, lw: 3.4, alpha: aFold, head: .2 });
        VIZ.rotArc(X(cR), DX(axR), DX(fR), hv.ang * KR, .2, { color: C.gyro, lw: 3.4, alpha: aFold, head: .2, glow: 'rgba(90,208,230,.4)' });
        // ---- the bias estimate changes: what re-integrating gives, and the first-order
        // correction. The change is drawn enlarged (a quarter of the arrow) so that it can be seen.
        if (aEx > .004) {
          const tE = add(X(bV), DX(mulv(RA, scl(eV, SV)))), tP = add(X(bP), DX(mulv(RA, scl(eP, SP))));
          T3.line([X(bV), tE], { stroke: C.truth, lw: 2, alpha: aEx * .95, noFog: true });
          T3.line([X(bP), tP], { stroke: C.truth, lw: 2, alpha: aEx * .95, noFog: true });
          T3.ring(tE, .03, T3.sub(T3.eye(), tE), { stroke: C.truth, lw: 2.6, alpha: aEx, noFog: true, seg: 20 });
          T3.ring(tP, .03, T3.sub(T3.eye(), tP), { stroke: C.truth, lw: 2.6, alpha: aEx, noFog: true, seg: 20 });
          if (aLin > .004) {
            T3.arrow(X(bV), add(X(bV), DX(mulv(RA, scl(lV, SV)))), { stroke: C.est, lw: 3.6, alpha: aLin, head: .17, noFog: true });
            T3.arrow(X(bP), add(X(bP), DX(mulv(RA, scl(lP, SP)))), { stroke: C.est, lw: 3.2, alpha: aLin, head: .17, noFog: true });
          }
        }
      }
      // ---- the labels of the world
      const lbl = { size: 20, weight: 700, noFog: true, font: F_ZH };
      if (aKey > .004) {
        T3.label('关键帧 i', pA, { ...lbl, dx: 0, dy: 64, color: C.ink, alpha: aKey });
        T3.label('关键帧 j', pB, { ...lbl, dx: 0, dy: 64, color: C.ink, alpha: aKey * aB });
        T3.label('Δt = ' + TW.toFixed(1) + ' s', T3.mix(pA, pB, .5), { ...lbl, dx: 0, dy: -22, color: C.dim, size: 16, weight: 500, alpha: aKey * aB * .95 * (1 - aS), tick: false });
        if (fold < .999) T3.label('惯性测量值  ×' + nS, T3.mix(pA, pB, .5), { ...lbl, dx: 0, dy: -46, color: C.ink, size: 19, alpha: aS * (1 - fold) });
      }
      if (aR > .004) T3.label('转动  ΔR  ' + angS.toFixed(2) + '°', X(cR), { ...lbl, dx: 0, dy: -128, color: C.gyro, size: 22, alpha: aR, tick: false });
      if (aV > .004) T3.label('速度  Δv  ' + S.speed.toFixed(2) + ' m/s', add(X(bV), scl(DX(dV), hv.speed * SV)), { ...lbl, dx: 22, dy: -12, align: 'left', color: C.acc, size: 22, alpha: aV });
      if (aP > .004) T3.label('位置  Δp  ' + S.dist.toFixed(2) + ' m', add(X(bP), scl(DX(dP), hv.dist * SP)), { ...lbl, dx: -22, dy: -12, align: 'right', color: C.accHi, size: 22, alpha: aP });
      if (aEx > .004) {
        const tE = add(X(bV), DX(mulv(RA, scl(eV, SV))));
        T3.label('重新积分', tE, { ...lbl, dx: 26, dy: 30, align: 'left', color: C.truth, size: 19, alpha: aEx });
        if (aLin > .004) T3.label('一阶修正  J·δb', add(X(bV), DX(mulv(RA, scl(lV, SV)))), { ...lbl, dx: 26, dy: 58, align: 'left', color: C.est, size: 19, alpha: aLin });
      }
      T3.end();
      T3.drawLabels();
      ctx.restore();
      // ---- what the lines say, at the top of the world
      const say = (s, col, a) => { if (a > .004) text(s, 660, 172, { size: 21, weight: 700, color: col, alpha: a, ls: 1 }); };
      say('每动一次位姿，' + nS + ' 个采样都要重新积分', C.bad, aCost * (1 - aFold));
      say('位姿怎么变，三个增量都不变', C.est, aMove * (1 - aBias));
      say('零偏估计变了：陀螺 ' + bG.toFixed(2) + ' °/s，加速度计 ' + bA.toFixed(3) + ' m/s²', C.bad, aBias * (1 - aLin));
      // the last two lines of the world take turns at the same place: the second takes over
      // from the first as soon as it starts, so they never sit on top of each other
      const aRes2 = sstep(.12, .5, aRes);
      say('Δ ← Δ + J·δb：一阶修正，不用重新积分', C.est, aLin * (1 - aRes2));
      say('陀螺零偏差 ' + bG.toFixed(2) + ' °/s，修正后的残差只有 ' + pct(relV, 1), C.est, aRes2);
      if (aRes > .004) kpi(150, 716, 'Δv 的一阶修正残差  ÷  零偏引起的改变量', pct(relV, 2), { alpha: aRes, size: 40, gap: 40, color: C.est });
      legendAt(150, 858, [['关键帧', C.dim, aKey], ['惯性测量值', C.ink, aS * (1 - fold)], ['转动 ΔR', C.gyro, aR], ['速度 Δv', C.acc, aV], ['位置 Δp', C.accHi, aP],
        ['重新积分', C.truth, aEx], ['一阶修正', C.est, aLin]]);

      // ---- the panel, on the right
      const hx = 1368, hw = 478, wx = hx + 20, ww = hw - 40;
      const y1 = 150, h1 = 226, y2 = 392, h2 = 226, y3 = 634, h3 = 226;
      const title = (y, s, a) => text(s, hx + 20, y + 27, { font: F_EN, size: 14, weight: 600, ls: 2.6, color: C.dim, align: 'left', alpha: a });
      // the samples of the window
      panel(hx, y1, hw, h1, { alpha: aS, title: 'IMU SAMPLES  ·  ' + HZ + ' Hz  ·  ' + nS + ' IN ' + TW.toFixed(1) + ' s' });
      if (aS > .004) {
        VIZ.wave(wx + 44, y1 + 44, ww - 44, 60, [
          { t: TS, v: GX, color: C.gyro, lw: 1.5, to: fS * TW, alpha: .7 },
          { t: TS, v: GY, color: C.gyroHi, lw: 1.3, to: fS * TW, alpha: .8 },
          { t: TS, v: GZ, color: C.gyro, lw: 2.6, to: fS * TW },
        ], { T: TW, vmin: -10, vmax: 0, alpha: aS, pad: 4 });
        text('ω', wx + 8, y1 + 66, { font: F_MONO, size: 16, color: C.gyro, alpha: aS });
        text('°/s', wx + 4, y1 + 88, { font: F_MONO, size: 12, color: C.dim, alpha: aS });
        VIZ.wave(wx + 44, y1 + 124, ww - 44, 60, [{ t: TS, v: AZ, color: C.acc, lw: 2.4, to: fS * TW }], { T: TW, vmin: 8, vmax: 12, alpha: aS, pad: 4 });
        text('az', wx + 8, y1 + 146, { font: F_MONO, size: 16, color: C.acc, alpha: aS });
        text('m/s²', wx + 2, y1 + 168, { font: F_MONO, size: 12, color: C.dim, alpha: aS });
        text('0', wx + 44, y1 + 204, { font: F_MONO, size: 13, color: C.dim, alpha: aS });
        text(TW.toFixed(1) + ' s', wx + ww - 4, y1 + 204, { font: F_MONO, size: 13, color: C.dim, align: 'right', alpha: aS });
      }
      // what every move costs, then the three deltas: the first is gone before the second comes
      const bOut = 1 - sstep(cue(3) - .9, cue(3) - .35, lt), aB2 = aAdj * bOut;
      panel(hx, y2, hw, h2, { alpha: Math.max(aAdj, aFold) });
      title(y2, 'THE OPTIMISER  ·  EVERY MOVE INTEGRATES AGAIN', aB2);
      title(y2, 'PREINTEGRATED  ·  THE THREE DELTAS', aFold);
      if (aB2 > .004) {
        text('优化器每调整一次位姿', wx + 4, y2 + 60, { size: 19, weight: 700, color: C.ink, align: 'left', alpha: aB2 });
        text('就要把 ' + nS + ' 个采样重新积分一遍', wx + 4, y2 + 92, { size: 19, weight: 700, color: C.bad, align: 'left', alpha: aCost * bOut });
        const pc = ww / nS;
        for (let k = 0; k < nS; k++) {
          const hot = sweeping && k < sweepK;
          ctx.save(); ctx.globalAlpha = (hot ? .95 : .3) * aCost * bOut; ctx.fillStyle = hot ? C.bad : C.dim;
          ctx.fillRect(wx + k * pc, y2 + 114, Math.max(1.5, pc - 1.4), 14); ctx.restore();
        }
        text('累计的积分：每动一次，' + nS + ' 个采样各积分一次', wx + 4, y2 + 160, { size: 15, color: C.dim, align: 'left', alpha: aCost * bOut });
        for (let b = 0; b < nTot; b++) {
          ctx.save(); ctx.globalAlpha = (b < nDone ? .85 : .16) * aCost * bOut; ctx.fillStyle = b < nDone ? C.bad : C.dim;
          ctx.fillRect(wx + b * (ww / nTot), y2 + 176, ww / nTot - 2, 14); ctx.restore();
        }
      }
      if (aFold > .004) {
        barsH(wx + 4, y2 + 56, ww - 4, [
          { label: '转动  ΔR', v: hv.ang / D2R, max: angS, color: C.gyro, note: (hv.ang / D2R).toFixed(2) + '°' },
          { label: '速度  Δv', v: hv.speed, max: S.speed, color: C.acc, note: hv.speed.toFixed(2) + ' m/s' },
          { label: '位置  Δp', v: hv.dist, max: S.dist, color: C.accHi, note: hv.dist.toFixed(2) + ' m' },
        ], { alpha: aFold, rh: 50, lw: 118, rw: 118, size: 18, num: 17 });
        text('在关键帧 i 的坐标系里，随采样逐个长出来', wx + 4, y2 + 212, { size: 15, color: C.dim, align: 'left', alpha: aFold });
      }
      // the bias, and the correction
      if (aBias > .004) {
        panel(hx, y3, hw, h3, { alpha: aBias, title: 'BIAS CHANGED  ·  FIRST-ORDER CORRECTION' });
        kpi(wx + 4, y3 + 50, '陀螺零偏 δb', bG.toFixed(2), { alpha: aBias, size: 28, gap: 30, unit: '°/s', unitDx: 72, color: C.bad });
        kpi(wx + 150, y3 + 50, '加速度计零偏 δb', bA.toFixed(3), { alpha: aBias, size: 28, gap: 30, unit: 'm/s²', unitDx: 78, color: C.bad });
        if (aRes > .004) kpi(wx + 300, y3 + 50, 'Δv 一阶修正残差', pct(relV, 2), { alpha: aRes, size: 28, gap: 30, color: C.est });
        const ty = y3 + 116, rh = 30, cxs = [wx, wx + 94, wx + 180, wx + 266, wx + 352], cwid = [94, 86, 86, 86, 86];
        const head = ['增量', '零偏 = 0', '重新积分', '一阶修正', '残差'], ha = [1, aBias, aEx, aLin, aRes];
        head.forEach((s, j) => text(s, j ? cxs[j] + cwid[j] - 12 : cxs[j], ty, { font: F_ZH, size: 14, weight: 500, color: C.dim, align: j ? 'right' : 'left', alpha: aBias * ha[j] }));
        ctx.save(); ctx.globalAlpha = aBias * .5; ctx.strokeStyle = C.faint; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(wx, ty + 14); ctx.lineTo(wx + ww, ty + 14); ctx.stroke(); ctx.restore();
        [['ΔR  °', angB.toFixed(3), angE.toFixed(3), angL.toFixed(3), pct(relR, 2)], ['|Δv|  m/s', nV3[0].toFixed(4), nV3[1].toFixed(4), nV3[2].toFixed(4), pct(relV, 2)], ['|Δp|  m', nP3[0].toFixed(4), nP3[1].toFixed(4), nP3[2].toFixed(4), pct(relP, 2)]].forEach((row, i) => {
          const yy = ty + 14 + rh * (i + .5) + 6;
          row.forEach((s, j) => text(s, j ? cxs[j] + cwid[j] - 12 : cxs[j], yy, { font: j ? F_MONO : F_ZH, size: j ? 16 : 15, weight: 500, color: j === 4 ? C.est : C.ink, align: j ? 'right' : 'left', alpha: aBias * ha[j] }));
        });
      }
    },
  });
})();
