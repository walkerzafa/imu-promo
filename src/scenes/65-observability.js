// ======================================================================== Ⅲ · estimation: observability
// A position fix has a blind spot: it cannot see yaw. In two halves, all of it RUN.
//
// Half one is a diagram. The drone turns a full circle on the spot, at the hover the flight
// starts from (RUN.flight's first pose, turned about the vertical by an angle that is a
// function of the narration - the one number here that is not a measurement), while the
// position it reports is RUN's and never moves.
//
// Half two is the filter. The flight of 40-drift flies again, and beside its true heading
// stand two estimates of yaw: RUN.eskf, corrected by position fixes alone, and RUN.eskfAtt,
// with a visual attitude fix as well. The yaw error, the attitude error at the end and the
// mean position error are read from those runs and from RUN.figures.
//
// Layout: the world on the left; on the right three panels - the yaw, the yaw error, and
// the figures at the end.
(() => {
  const FL = RUN.flight, E = RUN.eskf, A = RUN.eskfAtt, IM = RUN.imu, D2R = Math.PI / 180;
  const dt = E.dt, N = E.eul.length, T = IM.T, kEnd = N - 1;
  const P0 = FL.p[0].slice(), R0 = FL.R[0].slice(), n0 = [R0[0], R0[3], R0[6]];   // the hover, and where its nose points
  const TT = Array.from({ length: N }, (_, k) => k * dt);
  const yawT = E.eulTruth.map(e => e[2] * DEG), yawP = E.eul.map(e => e[2] * DEG), yawA = A.eul.map(e => e[2] * DEG);
  const yErrP = E.eul.map((e, k) => IMU.wrapPi(e[2] - E.eulTruth[k][2]) * DEG);
  const yErrA = A.eul.map((e, k) => IMU.wrapPi(e[2] - A.eulTruth[k][2]) * DEG);
  // the flight, thinned for the trail
  const truth = [];
  for (let k = 0; k < FL.p.length; k += 5) truth.push([FL.p[k][0], FL.p[k][1], FL.p[k][2], FL.t[k]]);
  // the position fixes the filter took, with their times
  const fixP = [], fixT = [];
  for (let k = 0; k < E.update.length; k++) if (E.update[k]) { fixP.push(E.z[k].slice()); fixT.push(IM.t[k]); }
  // how good the visual attitude fix is: the angle between what it reports and the flight's attitude
  const attErr = [];
  for (let k = 0, j = 0; k < A.updateAtt.length; k++) if (A.updateAtt[k]) { attErr.push(IMU.norm(IMU.rvOf(IMU.mulR(IMU.transp(A.zAtt[j]), FL.R[Math.round(IM.t[k] * 400)]))) * DEG); j++; }
  const attRms = Math.sqrt(attErr.reduce((s, v) => s + v * v, 0) / attErr.length);
  // the diagram of the turn: the position against the angle turned, 0…360°
  const TA = Array.from({ length: 25 }, (_, i) => i * 15), flat = i => TA.map(() => P0[i]);
  const F = RUN.figures, AE = F.attitudeAtEnd, FI = F.filter;
  const sgn = (v, n) => (v < 0 ? '−' : '+') + Math.abs(v).toFixed(n);
  // how many of a sorted list of times are not after t
  const countUp = (times, t) => { let lo = 0, hi = times.length; while (lo < hi) { const m = (lo + hi) >> 1; if (times[m] <= t) lo = m + 1; else hi = m; } return lo; };
  // a legend whose entries can come in one by one
  const legendAt = (x, y, items) => {
    let cx = x; ctx.font = `600 19px ${F_ZH}`;
    for (const [s, col, a] of items) {
      if (a <= .004) continue;
      ctx.save(); ctx.globalAlpha = a; ctx.fillStyle = col; ctx.fillRect(cx, y - 4, 22, 5); ctx.restore();
      text(s, cx + 30, y, { size: 19, weight: 600, color: C.ink, align: 'left', alpha: a * .95 });
      cx += 30 + ctx.measureText(s).width + 34;
    }
  };
  scene({
    key: 'observability', mb: 1, bloom: .9,
    ch: ['Ⅲ', '估计', 'ESTIMATION'],
    sfx: [{ k: 1, off: 1.3, name: 'whoosh', dur: 1.6 }, { k: 1, off: 4.5, name: 'tick' }, { k: 3, off: .3, name: 'hit' }, { k: 4, off: .5, name: 'hit' }],
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .7, [.08, .18, .34]);
      // ---- what is revealed when
      const aFix = sstep(cue(0) - .2, cue(0) + .7, lt);                 // the fix under the hovering drone
      const aBlind = sstep(cue(0) + 1.0, cue(0) + 1.9, lt);             // its blind spot
      const aYaw = sstep(cue(1) - .1, cue(1) + .7, lt);                 // the yaw, named
      const spin = eio(clamp((lt - cue(1) - 1.3) / 3.2));               // one revolution on the spot
      const th = TAU * spin;
      const aRun = sstep(cue(2) - .05, cue(2) + .7, lt);                // the filter flies the flight
      // the diagram of the turn leaves before line 2 starts, so the two never sit on top of each other
      const hOut = 1 - sstep(cue(2) - .85, cue(2) - .3, lt), aH = (1 - aRun) * hOut;
      const aAtt = sstep(cue(3) - .1, cue(3) + .9, lt);                 // the visual attitude fix
      const aEnd = sstep(cue(4) - .1, cue(4) + .9, lt);                 // the figures at the end
      const aSum = sstep(cue(5) - .1, cue(5) + .9, lt);                 // the closing line
      // the flight plays from line 2 and is over before line 4 ends, so its end is on screen
      // while "the error at the end" is spoken
      const tA = cue(2) - .2, tB = cue(4) + .62 * CUR.lines[4].dur;
      const tNow = T * clamp((lt - tA) / Math.max(2, tB - tA));
      const kNow = Math.min(kEnd, Math.round(tNow / dt)), fNow = Math.min(FL.p.length - 1, Math.round(tNow * 400));
      // ---- the camera: close on the hover, then wide enough for the whole flight.
      // By the projection (focal 1766 px): at 8.6 m and 30° the airframe sits at y≈470 with
      // its heading ring inside x 370–950; at 14.8 m and 40° the figure-eight (3.6 × 4.5 m)
      // is about 690 × 470 px, inside x 280–1040, clear of the panel at 1340.
      const kz = sstep(cue(1) + 4.9, cue(2) + 1.0, lt);
      const dist = lerp(8.6, 14.8, kz), pitch = lerp(30, 40, kz) * D2R, yaw = (-62 + 8 * u) * D2R;
      const tgt = T3.mix([0, 0, .75], [1.25, 0, 1.45], kz);
      T3.orbit(tgt, dist, yaw, pitch, 34);
      ctx.save(); ctx.translate(-300, 20);
      T3.begin();
      VIZ.floor({ at: [tgt[0], 0, 0], r: lerp(2.3, 4.6, kz), pool: 1, alpha: 1, far: 40 });
      // ---- before the flight: the hover, and the turn on the spot
      if (aRun < .999) {
        const a = 1 - aRun, R = IMU.mulR(IMU.rotFromRV([0, 0, th]), R0);       // turned about the vertical
        // the blind spot: a dashed ring around the airframe, in the plane it turns in
        if (aBlind > .004) {
          const rB = 1.05;
          for (let i = 0; i < 36; i += 2) {
            const pts = [];
            for (let j = 0; j <= 3; j++) { const a0 = (i + j / 3) / 36 * TAU; pts.push([P0[0] + rB * Math.cos(a0), P0[1] + rB * Math.sin(a0), P0[2]]); }
            T3.line(pts, { stroke: C.bad, lw: 2.2, alpha: aBlind * .8 * hOut, noFog: true });
          }
          const near = [P0[0] + rB * Math.cos(yaw), P0[1] + rB * Math.sin(yaw), P0[2]];
          T3.label(aYaw > .5 ? '偏航：看不见' : '盲区', near, { dx: 0, dy: 44, color: C.bad, size: 22, weight: 700, alpha: aBlind * hOut, noFog: true, font: F_ZH, tick: false });
        }
        // the position fix: a mark on the ground under the airframe. It does not turn with it.
        if (aFix * hOut > .004) {
          const aF = aFix * hOut, g = [P0[0], P0[1], .02];
          T3.ring(g, .3, [0, 0, 1], { stroke: C.ink, lw: 2, alpha: aF, noFog: true, seg: 40 });
          T3.line([[g[0] - .44, g[1], .02], [g[0] + .44, g[1], .02]], { stroke: C.ink, lw: 1.4, alpha: aF * .75, noFog: true });
          T3.line([[g[0], g[1] - .44, .02], [g[0], g[1] + .44, .02]], { stroke: C.ink, lw: 1.4, alpha: aF * .75, noFog: true });
          T3.line([[g[0], g[1], .06], P0], { stroke: C.ink, lw: 1, alpha: aF * .3, noFog: true });
          T3.label('位置观测', [g[0], g[1], .02], { dx: 0, dy: 44, color: C.ink, size: 21, weight: 700, alpha: aF, noFog: true, font: F_ZH, tick: false });
        }
        VIZ.drone(P0, R, 1.3, { alpha: a, glow: true, color: C.gyro, body: C.gyroHi, shadow: true });
        // its body frame: the red x axis is the nose
        VIZ.frame(R, P0, { len: .95, alpha: a * (.5 + .5 * aYaw) * hOut, lw: 2.6, head: .22, size: 20, discR: .05 });
        // where the nose pointed before the turn, and the yaw turned through since
        T3.line([P0, T3.add(P0, T3.scl(n0, 1.5))], { stroke: C.dim, lw: 1.3, alpha: a * aYaw * .7 * hOut, noFog: true });
        if (aYaw * hOut > .004 && th > .02) VIZ.rotArc(P0, [0, 0, 1], n0, th, 1.5, { color: C.gyro, lw: 3.4, alpha: aYaw * hOut, head: .2, glow: 'rgba(90,208,230,.45)' });
        // the yaw, named on its line: pinned to the upper left of the ring it sweeps, clear of the z axis
        if (aYaw * hOut > .004) {
          const exw = [-Math.sin(yaw), Math.cos(yaw), 0], aww = [-Math.cos(yaw), -Math.sin(yaw), 0];   // screen right, and away from the camera
          T3.label('偏航' + (th > .02 ? '  ' + (th / D2R).toFixed(0) + '°' : ''), T3.add(P0, T3.scl(T3.sub(aww, exw), 1.5 * Math.SQRT1_2)),
            { dx: 0, dy: -30, color: C.gyro, size: 24, weight: 700, alpha: aYaw * a * hOut, noFog: true, font: F_ZH, tick: false });
        }
      }
      // ---- the flight, with the filter running
      if (aRun > .004) {
        VIZ.trail(truth, tNow, { color: C.truth, lw: 3.4, alpha: aRun * .9, stride: 4, glow: true, noFog: true });
        // the position fixes as they arrive
        const nFix = countUp(fixT, tNow);
        if (nFix > 0) {
          T3.dots(fixP.slice(0, nFix), { stroke: C.ink, r: 2.5, alpha: aRun * .8 });
          T3.ring(fixP[nFix - 1], .13, [0, 0, 1], { stroke: C.ink, lw: 1.6, alpha: aRun, noFog: true, seg: 24 });
        }
        const s = clamp(14 / dist, .3, 1), pn = FL.p[fNow];
        VIZ.drone(pn, FL.R[fNow], s, { alpha: aRun, glow: true, color: C.truth, body: C.truth, shadow: dist < 20 });
        // the heading: the flight's own, and what the two filters make of it. The colours are
        // named in the legend under the world; only the error and the fix are labelled here.
        const base = [pn[0], pn[1], pn[2] + .05], L = 1.15;
        const dir = y => [Math.cos(y / DEG), Math.sin(y / DEG), 0];
        const yT = yawT[kNow], yP = yawP[kNow], yA = yawA[kNow], dE = yP - yT;
        const lbl = { size: 20, weight: 700, noFog: true, font: F_ZH, alpha: aRun };
        VIZ.vec(base, dir(yT), { color: C.truth, scale: L, lw: 3.4, alpha: aRun, head: .24 });
        VIZ.vec(base, dir(yP), { color: C.est, scale: L, lw: 3.4, alpha: aRun, head: .24, glow: 'rgba(180,140,255,.45)' });
        if (Math.abs(dE) > .7) VIZ.rotArc(base, [0, 0, 1], dir(yT), dE / DEG, L * .8, { color: C.bad, lw: 2.4, alpha: aRun, head: .14 });
        if (aAtt > .004) VIZ.vec(base, dir(yA), { color: C.estHi, scale: L * 1.07, lw: 2.2, alpha: aAtt, head: .2 });
        T3.label('偏航误差 ' + Math.abs(dE).toFixed(1) + '°', base, { ...lbl, dx: 0, dy: -134, color: C.bad });
        if (nFix > 0) T3.label('位置观测', fixP[nFix - 1], { ...lbl, dx: -70, dy: 84, align: 'right', color: C.ink, size: 19 });
      }
      T3.end();
      T3.drawLabels();
      ctx.restore();
      // ---- the legend under the world
      legendAt(150, 858, [['位置观测', C.ink, Math.max(aFix * hOut, aRun * .95)], ['偏航', C.gyro, aYaw * hOut],
        ['真值航向', C.truth, aRun], ['仅位置修正', C.est, aRun], ['+ 视觉姿态 ' + attRms.toFixed(2) + '°', C.estHi, aAtt]]);
      // ---- the closing line: what a visual-inertial odometry has to fuse
      if (aSum > .004) {
        const y = 782;
        tag(150, y, 'IMU 传播', { color: C.gyro, fill: 'rgba(90,208,230,.12)', font: F_ZH, size: 21, alpha: aSum });
        text('+', 322, y, { font: F_EN, size: 26, weight: 600, color: C.ink, alpha: aSum });
        tag(366, y, '位置观测', { color: C.ink, fill: 'rgba(233,238,245,.10)', stroke: C.dim, font: F_ZH, size: 21, alpha: aSum });
        text('+', 540, y, { font: F_EN, size: 26, weight: 600, color: C.ink, alpha: aSum });
        tag(584, y, '视觉姿态', { color: C.warn, fill: 'rgba(255,209,102,.12)', font: F_ZH, size: 21, alpha: aSum });
        text('→', 752, y, { font: F_EN, size: 30, weight: 600, color: C.ink, alpha: aSum });
        text('偏航可观测', 1060, y, { size: 34, weight: 900, color: C.truth, alpha: aSum, ls: 5 });
      }

      // ---- the panel, on the right
      const hx = 1368, hw = 478, wx = hx + 20, ww = hw - 40;
      const y1 = 150, h1 = 300, y2 = 466, h2 = 196, y3 = 678, h3 = 182;
      const a0 = aH, aBox = Math.max(a0, aRun, sstep(cue(0) - .2, cue(0) + .6, lt));     // the boxes stay once they are up
      const f1 = v => (Math.abs(v) < .05 ? 0 : v).toFixed(1);
      const title = (y, s, a) => text(s, hx + 20, y + 27, { font: F_EN, size: 14, weight: 600, ls: 2.6, color: C.dim, align: 'left', alpha: a });
      const unit = (y, s, a) => text(s, wx + ww - 10, y, { font: F_MONO, size: 14, color: C.dim, align: 'right', alpha: a });
      // the yaw: first the position against the turn, then the estimates against the flight
      panel(hx, y1, hw, h1, { alpha: aBox });
      title(y1, 'POSITION FIX  ·  AGAINST THE TURN', a0);
      title(y1, 'YAW  ·  ESTIMATED AGAINST THE FLIGHT', aRun);
      if (a0 > .004) {
        for (let i = 0; i < 3; i++) {
          const yy = y1 + 54 + i * 60;
          // the reading sits in a margin to the right of the strip, where the cursor never reaches
          VIZ.wave(wx + 40, yy, ww - 48 - 100, 38, [{ t: TA, v: flat(i), color: C.ink, lw: 2.6, to: th / D2R }],
            { T: 360, vmin: P0[i] - .05, vmax: P0[i] + .05, alpha: a0, pad: 3, grid: false, cursor: th / D2R });
          text('xyz'[i], wx + 16, yy + 19, { font: F_MONO, size: 17, weight: 600, color: C.dim, alpha: a0 });
          text(P0[i].toFixed(2) + ' m', wx + ww - 8, yy + 19, { font: F_MONO, size: 17, weight: 600, color: C.ink, align: 'right', alpha: a0 });
        }
        text('横轴：原地转过的角度  0 → 360°', wx + 4, y1 + 240, { size: 15, color: C.dim, align: 'left', alpha: a0 });
        text('转了一圈，读数没有动', wx + 4, y1 + 272, { size: 21, weight: 700, color: C.ink, align: 'left', alpha: a0 * sstep(cue(1) + 4.4, cue(1) + 5.0, lt) });
      }
      if (aRun > .004) {
        VIZ.wave(wx, y1 + 46, ww, h1 - 46 - 64, [
          { t: TT, v: yawP, color: C.est, lw: 2.6, to: tNow, glow: 'rgba(180,140,255,.45)' },
          { t: TT, v: yawA, color: C.estHi, lw: 6, to: tNow, alpha: aAtt * .5 },
          { t: TT, v: yawT, color: C.truth, lw: 2, to: tNow },
        ], { T, vmin: -50, vmax: 50, ticks: 5, cursor: tNow, alpha: aRun, pad: 16 });
        unit(y1 + 58, '°', aRun); unit(y1 + h1 - 30, '秒', aRun);
        kpi(wx + 4, y1 + h1 - 62, '偏航 · 真值', f1(yawT[kNow]), { alpha: aRun, size: 26, gap: 28, unit: '°', unitDx: 74, color: C.truth });
        kpi(wx + 150, y1 + h1 - 62, '仅位置修正', f1(yawP[kNow]), { alpha: aRun, size: 26, gap: 28, unit: '°', unitDx: 100, color: C.est });
        if (aAtt > .004) kpi(wx + 286, y1 + h1 - 62, '+ 视觉姿态', f1(yawA[kNow]), { alpha: aAtt, size: 26, gap: 28, unit: '°', unitDx: 104, color: C.estHi });
      }
      // the yaw error: first the turn seen from above, then the error against the flight
      panel(hx, y2, hw, h2, { alpha: aBox });
      title(y2, 'TOP VIEW  ·  THE TURN ON THE SPOT', a0);
      title(y2, 'YAW ERROR  ·  ESTIMATE − TRUTH', aRun);
      if (a0 > .004) {
        const cx = wx + 98, cy = y2 + 108, r = 62, k = th / D2R;
        // seen from above: the ring the blind spot sits on, and where the nose started
        ctx.save(); ctx.globalAlpha = a0 * .9; ctx.strokeStyle = C.faint; ctx.lineWidth = 1.2; ctx.setLineDash([4, 5]);
        ctx.beginPath(); ctx.arc(cx, cy, r, 0, TAU); ctx.stroke();
        ctx.strokeStyle = C.dim; ctx.setLineDash([3, 4]); ctx.beginPath(); ctx.moveTo(cx + 14, cy); ctx.lineTo(cx + r, cy); ctx.stroke(); ctx.restore();
        // the yaw turned through, as the arc it is (positive yaw is anti-clockwise from above)
        if (k > .5) {
          ctx.save(); ctx.globalAlpha = a0; ctx.strokeStyle = C.gyro; ctx.lineWidth = 3; ctx.lineCap = 'round';
          ctx.beginPath(); ctx.arc(cx, cy, r * .78, 0, -k * D2R, true); ctx.stroke(); ctx.restore();
        }
        // the nose
        ctx.save(); ctx.globalAlpha = a0; ctx.strokeStyle = C.gyro; ctx.lineWidth = 3.2; ctx.lineCap = 'round';
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + r * .92 * Math.cos(th), cy - r * .92 * Math.sin(th)); ctx.stroke(); ctx.restore();
        // the position fix: a dot at the centre that does not move
        ctx.save(); ctx.globalAlpha = a0; ctx.strokeStyle = C.ink; ctx.lineWidth = 1.4; ctx.beginPath(); ctx.arc(cx, cy, 11, 0, TAU); ctx.stroke();
        ctx.fillStyle = C.ink; ctx.beginPath(); ctx.arc(cx, cy, 4.5, 0, TAU); ctx.fill(); ctx.restore();
        text('俯视', cx, y2 + 186, { size: 14, color: C.dim, alpha: a0 });
        kpi(wx + 216, y2 + 54, '原地转过的偏航', k.toFixed(0), { alpha: a0, size: 30, gap: 30, unit: '°', unitDx: 64, color: C.gyro });
        kpi(wx + 216, y2 + 122, '位置观测  x , y', P0[0].toFixed(2) + ' , ' + P0[1].toFixed(2), { alpha: a0, size: 26, gap: 30, unit: 'm', unitDx: 184, color: C.ink });
      }
      if (aRun > .004) {
        VIZ.wave(wx, y2 + 46, ww, h2 - 46 - 64, [
          { t: TT, v: yErrA, color: C.estHi, lw: 3.4, to: tNow, alpha: aAtt },
          { t: TT, v: yErrP, color: C.bad, lw: 2.4, to: tNow, glow: 'rgba(255,92,108,.4)' },
        ], { T, vmin: -20, vmax: 20, ticks: 5, cursor: tNow, alpha: aRun, pad: 12 });
        unit(y2 + 58, '°', aRun); unit(y2 + h2 - 30, '秒', aRun);
        kpi(wx + 4, y2 + h2 - 62, '仅位置修正', sgn(yErrP[kNow], 2), { alpha: aRun, size: 26, gap: 28, unit: '°', unitDx: 104, color: C.bad });
        if (aAtt > .004) kpi(wx + 230, y2 + h2 - 62, '+ 视觉姿态', sgn(yErrA[kNow], 2), { alpha: aAtt, size: 26, gap: 28, unit: '°', unitDx: 120, color: C.estHi });
      }
      // the figures the last lines quote
      if (aEnd > .004) {
        panel(hx, y3, hw, h3, { alpha: aEnd, title: 'AT THE END OF ' + T + ' s  ·  POSITION: MEAN 4–' + T + ' s' });
        kpi(wx + 4, y3 + 54, '末端姿态误差 · 仅位置', (AE.pos * DEG).toFixed(2), { alpha: aEnd, size: 34, gap: 32, unit: '°', unitDx: 92, color: C.bad });
        kpi(wx + 232, y3 + 54, '末端 · 加视觉姿态', (AE.withAtt * DEG).toFixed(2), { alpha: aEnd, size: 34, gap: 32, unit: '°', unitDx: 92, color: C.estHi });
        kpi(wx + 4, y3 + 124, '位置误差均值 · 仅位置', FI.pos10.toFixed(3), { alpha: aEnd, size: 28, gap: 30, unit: 'm', unitDx: 110 });
        kpi(wx + 232, y3 + 124, '位置误差均值 · 加姿态', FI.withAtt.toFixed(3), { alpha: aEnd, size: 28, gap: 30, unit: 'm', unitDx: 110, color: C.estHi });
      }
    },
  });
})();
