// ======================================================================== Ⅱ · integration: the drift
// The film's central claim, on screen: integrate the gyro and the accelerometer and the
// pose runs away. Everything here is RUN: the true flight (RUN.flight), and what the
// strap-down integrator makes of the consumer-grade sensor (RUN.integ) and the tactical
// one (RUN.integT). The scene only chooses how much to reveal when, on the lines.
//
// Layout: the world on the left, a panel of plots on the right. The camera pulls back as
// the integrated position runs away, until the true flight - all of three metres of it -
// is a dot, and the integrated position is still leaving the frame: the picture says
// what the numbers say.
(() => {
  const FL = RUN.flight, IN = RUN.integ, IT = RUN.integT, D2R = Math.PI / 180;
  const T = RUN.imu.T, dt = RUN.imu.dt, N = IN.p.length;
  const truth = [], pathC = [], pathT = [];
  for (let k = 0; k < N; k++) {
    truth.push([FL.p[2 * k][0], FL.p[2 * k][1], FL.p[2 * k][2], k * dt]);
    pathC.push([IN.p[k][0], IN.p[k][1], IN.p[k][2], k * dt]);
    pathT.push([IT.p[k][0], IT.p[k][1], IT.p[k][2], k * dt]);
  }
  const rvErr = I => I.R.map((R, k) => IMU.norm(IMU.rvOf(IMU.mulR(IMU.transp(R), FL.R[2 * k]))) / D2R);
  const pErr = I => I.p.map((p, k) => IMU.norm(IMU.sub(p, FL.p[2 * k])));
  const attC = rvErr(IN), attT = rvErr(IT), posC = pErr(IN), posT = pErr(IT);
  const TT = Array.from({ length: N }, (_, k) => k * dt);
  const F = RUN.figures.drift;
  // the range of the integrated path, for the camera
  let reach = 0;
  for (const p of pathC) reach = Math.max(reach, Math.hypot(p[0], p[1]));
  scene({
    key: 'drift', mb: 1, bloom: .9,
    ch: ['Ⅱ', '积分', 'INTEGRATION'],
    sfx: [{ k: 3, off: .2, name: 'hit' }, { k: 6, off: .1, name: 'tick' }, { k: 8, off: .3, name: 'hit' }],
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .7, [.08, .18, .34]);
      // ---- what is revealed when
      const aTruth = sstep(cue(0) - .3, cue(0) + .8, lt);                 // the flight itself
      const aGyro = sstep(cue(1) - .2, cue(1) + .8, lt);                  // the readings, integrated
      const aAtt = sstep(cue(3) - .3, cue(3) + .9, lt);                   // the attitude error
      const aPos = sstep(cue(5) - .3, cue(5) + .9, lt);                   // the position error
      const aTac = sstep(cue(8) - .4, cue(8) + .9, lt);                   // the tactical part
      const aEnd = sstep(cue(7) - .3, cue(7) + .8, lt);                   // the table of figures
      // Before the integration starts (line 1) the flight is shown whole - the path the
      // IMU will have to follow - and the airframe flies it once, so that the frame has
      // something in it from the first second. From line 1 the simulation plays again,
      // this time with the integrator's path growing beside the truth.
      const tShow = aGyro > .5 ? eio(clamp((lt - cue(1) + .2) / (cue(9) - cue(1) - .3))) * T : clamp((lt - .3) / Math.max(.5, cue(1) - .3)) * T;
      const tNow = tShow;
      const kNow = Math.min(N - 1, Math.round(tNow / dt));
      const pNow = IN.p[kNow], howFar = aGyro > .5 ? posC[kNow] : 0;
      // ---- the camera: it backs off as the integrated position runs away, up to a point.
      // The true flight is 3 m across. By 40 m of drift the camera has widened the frame
      // tenfold and the flight is still a visible loop; past that the integrated path is
      // simply allowed to leave the frame, which says more than a dot would.
      const spread = Math.min(40, Math.max(4, howFar * (aPos > .5 ? 1 : 0)));
      const dist = 14 + 2.2 * spread, tgt = T3.mix([0, 0, 1.4], [Math.min(12, pNow[0] * .5), Math.min(12, pNow[1] * .5), 1.4], clamp(howFar / 30));
      T3.orbit(tgt, dist, (-58 + 10 * u) * D2R, (34 + 16 * clamp(howFar / 40)) * D2R, 34);
      ctx.save(); ctx.translate(-300, 20);
      T3.begin();
      // The camera widens its view as the integrator runs off; the pool of light grows with
      // it and keeps most of its strength, so that the frame stays lit when the flight is
      // small in it (the gate's floor is 4 %: with the pool thinned out it fell to 3).
      VIZ.floor({ r: 4.5 + .9 * spread, pool: 1 - .4 * clamp((spread - 10) / 40), step: spread > 30 ? 5 : spread > 10 ? 2 : 1, alpha: aTruth, far: 40 + 4 * spread });
      if (aTruth > .004) VIZ.trail(truth, tNow, { color: C.truth, lw: spread > 30 ? 7 : 4.2, alpha: aTruth, stride: 5, glow: true, noFog: true });
      if (aGyro > .004) VIZ.trail(pathC, tNow, { color: C.bad, lw: spread > 30 ? 5.5 : 3.2, alpha: aGyro * .95, stride: 5, noFog: true, glow: 'rgba(255,92,108,.45)' });
      if (aTac > .004) VIZ.trail(pathT, tNow, { color: C.gyroHi, lw: spread > 30 ? 4.6 : 2.6, alpha: aTac * .95, stride: 5, noFog: true });
      // where the truth is, and where the integrator thinks it is
      const s = clamp(14 / dist, .3, 1);
      if (aTruth > .004) VIZ.drone(FL.p[2 * kNow], FL.R[2 * kNow], s, { alpha: aTruth * .95, glow: true, color: C.truth, body: C.truth, shadow: dist < 20 });
      // gravity, as the integrator sees it: once its attitude is wrong, the gravity it
      // subtracts from the accelerometer points the wrong way, and what is left over
      // looks like horizontal acceleration. Shown from line 4: the true gravity (down)
      // against the gravity the wrong attitude implies, and the angle between them.
      const aG = sstep(cue(4) - .2, cue(4) + .1, lt) * (1 - .0 * kNow) * (aPos > .5 ? 1 : 1);
      if (aG > .004 && howFar < 60) {
        const pt = FL.p[2 * kNow], Re = IN.R[kNow];
        // the specific force the accelerometer reads, and the gravity the integrator
        // takes away from it: g_est = R_est · f − a_true ... in fact the leak is
        // g · sin(attitude error), along the horizontal: drawn as the angle between the
        // two "down" directions
        const gTrue = [0, 0, -1], gEst = IMU.mulv(Re, [0, 0, -1]);         // world-frame "down" by each attitude
        const L = 1.5 * s;
        VIZ.vec(pt, gTrue, { color: C.truth, scale: L, lw: 3.2, alpha: aG * .95, head: .22 });
        VIZ.vec(pt, gEst, { color: C.bad, scale: L, lw: 3.2, alpha: aG * .95, head: .22, glow: 'rgba(255,92,108,.5)' });
        // the arc between them, and the angle
        const ang = Math.acos(clamp(IMU.dot(gTrue, gEst), -1, 1));
        if (ang > .02) {
          VIZ.rotArc(pt, IMU.cross(gTrue, gEst), gTrue, ang, L * .72, { color: C.warn, lw: 2.2, alpha: aG, step: .04, head: .1 });
          T3.label('重力方向偏了 ' + (ang / D2R).toFixed(1) + '°', T3.add(pt, [0, 0, -L * .72]), { dx: 0, dy: 60, color: C.warn, size: 20 * s + 5, weight: 700, alpha: aG, noFog: true, font: F_ZH, tick: false });
        }
      }
      if (aPos > .004 && howFar > .3) {
        // the marker and its label keep their size on screen however far the camera has gone
        const r = Math.max(.12, .028 * dist);
        T3.voxel([pNow[0], pNow[1], pNow[2]], r, { fill: 'rgba(255,92,108,.6)', stroke: C.bad, lw: 1.4, alpha: aPos, noFog: true });
        T3.line([FL.p[2 * kNow], pNow], { stroke: C.bad, lw: 1.4, alpha: aPos * .6, noFog: true });
        // a label that stays on the frame: pinned to the integrated position, but pulled
        // back towards the centre when that is off screen
        const q = T3.proj([pNow[0], pNow[1], pNow[2]]);
        if (q[2] > .5 && q[0] > 60 && q[0] < 1280 && q[1] > 150 && q[1] < 820)
          T3.label('积分出的位置', [pNow[0], pNow[1], pNow[2]], { dx: 0, dy: -46 - 14 * s, color: C.bad, size: 20 * s + 6, weight: 700, alpha: aPos, noFog: true, font: F_ZH, tick: false });
      }
      T3.end();
      T3.drawLabels();
      ctx.restore();
      // the legend under the world
      const entries = [['真值', C.truth]];
      if (aGyro > .004) entries.push(['消费级 IMU 积分', C.bad]);
      if (aTac > .004) entries.push(['战术级 IMU 积分', C.gyroHi]);
      VIZ.legend(150, 858, entries, { alpha: aTruth, size: 19, gap: 34 });
      // how far the integrated position is, as a corner readout on the world
      if (aPos > .004 && howFar > .3) {
        const sc = Math.round(2 * (2 ** Math.ceil(Math.log2(spread / 4)))) ;
        text('比例尺  ' + (dist < 30 ? '1 格 = 1 m' : '1 格 = ' + sc + ' m'), 150, 812, { size: 16, color: C.dim, align: 'left', alpha: aPos * .9 });
        kpi(1000, 786, '积分位置偏离真值', howFar < 100 ? howFar.toFixed(1) : howFar.toFixed(0), { alpha: aPos, size: 34, gap: 38, unit: 'm', unitDx: 96, color: C.bad, align: 'left' });
      }

      // ---- the panel, on the right
      const hx = 1368, hw = 478, wx = hx + 20, ww = hw - 40;
      // the attitude error
      const yA = 150, hA = 236;
      panel(hx, yA, hw, hA, { alpha: aAtt, title: 'ATTITUDE ERROR  ·  ∫ (ω − b) dt' });
      if (aAtt > .004) {
        VIZ.wave(wx, yA + 46, ww, hA - 92, [
          { t: TT, v: attT, color: C.gyroHi, lw: 2, to: tNow, alpha: aTac },
          { t: TT, v: attC, color: C.bad, lw: 2.6, to: tNow, glow: 'rgba(255,92,108,.45)' },
        ], { T, vmin: 0, vmax: 20, ticks: 5, cursor: tNow, alpha: aAtt, pad: 16 });
        text('°', wx + ww - 10, yA + 58, { font: F_MONO, size: 14, color: C.dim, align: 'right', alpha: aAtt });
        text('秒', wx + ww - 10, yA + hA - 30, { font: F_ZH, size: 14, color: C.dim, align: 'right', alpha: aAtt });
        kpi(wx + 4, yA + hA - 62, '消费级', attC[kNow].toFixed(1), { alpha: aAtt, size: 26, gap: 28, unit: '°', unitDx: 60 });
        if (aTac > .004) kpi(wx + 200, yA + hA - 62, '战术级', attT[kNow].toFixed(2), { alpha: aTac, size: 26, gap: 28, color: C.gyroHi, unit: '°', unitDx: 70 });
      }
      // the position error
      const yP = yA + hA + 16, hP = 236;
      panel(hx, yP, hw, hP, { alpha: aPos, title: 'POSITION ERROR  ·  ∝ t³' });
      if (aPos > .004) {
        const vmax = Math.max(4, 2 ** Math.ceil(Math.log2(Math.max(howFar, posT[kNow] || 0) * 1.2)));
        VIZ.wave(wx, yP + 46, ww, hP - 92, [
          { t: TT, v: posT, color: C.gyroHi, lw: 2, to: tNow, alpha: aTac },
          { t: TT, v: posC, color: C.bad, lw: 2.6, to: tNow, glow: 'rgba(255,92,108,.45)' },
        ], { T, vmin: 0, vmax, ticks: 5, cursor: tNow, alpha: aPos, pad: 16 });
        text('m', wx + ww - 10, yP + 58, { font: F_MONO, size: 14, color: C.dim, align: 'right', alpha: aPos });
        text('秒', wx + ww - 10, yP + hP - 30, { font: F_ZH, size: 14, color: C.dim, align: 'right', alpha: aPos });
        kpi(wx + 4, yP + hP - 62, '消费级', howFar < 100 ? howFar.toFixed(1) : howFar.toFixed(0), { alpha: aPos, size: 26, gap: 28, unit: 'm', unitDx: 66 });
        if (aTac > .004) kpi(wx + 200, yP + hP - 62, '战术级', posT[kNow] < 100 ? posT[kNow].toFixed(1) : posT[kNow].toFixed(0), { alpha: aTac, size: 26, gap: 28, color: C.gyroHi, unit: 'm', unitDx: 70 });
      }
      // the numbers the lines quote
      if (aEnd > .004) {
        const yT = yP + hP + 16;
        panel(hx, yT, hw, 150, { alpha: aEnd, title: 'AFTER 3, 10 AND 22 SECONDS  ·  POSITION ERROR' });
        table(wx + 4, yT + 54, [{ label: '位置误差', w: 150 }, { label: '3 秒', w: 90, align: 'right' }, { label: '10 秒', w: 90, align: 'right' }, { label: '22 秒', w: 90, align: 'right' }], [
          { cells: ['消费级', F.consumer[0].toFixed(2), F.consumer[1].toFixed(1), F.consumer[2].toFixed(0)], color: C.bad, alpha: aEnd },
          { cells: ['战术级', F.tactical[0].toFixed(2), F.tactical[1].toFixed(1), F.tactical[2].toFixed(0)], color: C.gyroHi, alpha: aEnd * aTac },
        ], { alpha: aEnd, rh: 36, hs: 14, fs: 17 });
      }
    },
  });
})();
