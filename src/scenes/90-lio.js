// ======================================================================== Ⅳ · applications: lidar-inertial odometry
// Two jobs for the IMU in a lidar-inertial system, both out of RUN.lidar: the guess a sweep's
// registration starts from, and the undoing of the sweep's motion distortion. The robot drives a
// figure-eight at 0.9 m/s (slow) and at 4.6 m/s (fast); the lidar turns ten times a second, so a
// sweep takes 100 ms and the robot is elsewhere by its end. Three estimators carry their own
// trajectory (still: assume no motion; const; imu), and deskew additionally turns every point
// back to the pose at the start of the sweep. Every point cloud on screen is a sweep of RUN's,
// put in the world once at load; every number is a figure of RUN's.
//
// Layout: the room from above on the left (a camera looking almost straight down), a panel on
// the right. Lines 1–3: the sweep's clock and the basin a guess has to fall in. Lines 4–7: the
// slow lap, then the fast one, with the still trajectory running off and the IMU's holding. Lines
// 8–13: one sweep - the one that turns most - first as measured, then un-distorted by the gyro.
//
// Convention of the core: a sweep's rays are fired over 100 ms from the sweep's start; each point
// is stored in the frame of the instant it was fired in, but the sweep is treated as if every
// point had been measured at the start pose - that is the distortion. sweeps[j].t is the END of
// sweep j, so its start is t - 0.1 and its start pose is path(t - 0.1), heading(t - 0.1).
(() => {
  const LI = RUN.lidar, FAST = LI.fast, SLOW = LI.slow, D2R = Math.PI / 180;
  const HZ = IMU.LIDAR.sweepHz, NR = IMU.LIDAR.nRays, TSW = FAST.figures.sweepTime;   // 10 Hz, 180 rays, one sweep in seconds
  // Everything of the room is lifted ten centimetres off the floor. The camera looks down at a
  // one-degree tilt, so depth changes by 1.7 cm per metre of y across the room (8 cm from the
  // bottom wall to the top): with centimetre offsets the far half of the room sorts BEHIND the
  // floor's sheet and is covered by it. Ten centimetres clears that; seen from above it moves
  // nothing on the screen (1.7 mm).
  const Z = .1;
  const rot2 = (th, q) => [Math.cos(th) * q[0] - Math.sin(th) * q[1], Math.sin(th) * q[0] + Math.cos(th) * q[1]];
  // Every sweep's points in the world, three ways, once at load:
  //   raw  placed at the start pose, uncorrected - what a system that ignores the motion sees
  //   fix  each point turned back by the angle the robot had turned since the sweep began. This
  //        is the gyro's job; here the angle comes from the true heading, for the demonstration
  //        (a real system integrates its gyro). The translation over the sweep is left, as the
  //        core's deskew estimator leaves it.
  //   hit  where the ray really landed, at its own instant
  function place(L) {
    return L.sweeps.map(sw => {
      const t0 = sw.t - TSW, p0 = L.path(t0), th0 = L.heading(t0), c = Math.cos(th0), s = Math.sin(th0);
      const raw = [], fix = [], hit = [], rel = [];
      for (let r = 0; r < NR; r++) {
        const q = sw.sweep[r], a = IMU.wrapPi(L.heading(t0 + sw.sweepT[r]) - th0);
        rel.push(a);
        if (!q) { raw.push(null); fix.push(null); hit.push(null); continue; }
        raw.push([p0[0] + c * q[0] - s * q[1], p0[1] + s * q[0] + c * q[1], Z + .04]);
        const u = rot2(th0 + a, q), pr = L.path(t0 + sw.sweepT[r]);        // the same world point, from where the robot was then
        fix.push([p0[0] + u[0], p0[1] + u[1], Z + .06]);
        hit.push([pr[0] + u[0], pr[1] + u[1], Z + .02]);
      }
      return { t0, p0, th0, raw, fix, hit, rel, turn: Math.abs(rel[NR - 1]) };
    });
  }
  const PF = place(FAST), PS = place(SLOW);
  const kTurn = PF.reduce((b, sw, i) => sw.turn > PF[b].turn ? i : b, 0);          // the sweep that turns most
  const SW = PF[kTurn], SWR = FAST.sweeps[kTurn];
  const maxTurn = FAST.figures.maxTurn;                                            // the core's figure for the same thing
  // the corners: the sweeps that turn over half of that; what de-skewing does to their residual
  const kCorner = PF.map((_, i) => i).filter(i => i > 0 && PF[i].turn > .5 * maxTurn);
  const corner = name => kCorner.reduce((s, i) => s + FAST.est[name].results[i].residual, 0) / kCorner.length;
  const RES = FAST.figures.resid, RESC = { imu: corner('imu'), deskew: corner('deskew') };
  const pathPts = L => { const P = []; for (let k = 0; k < L.truth.length; k += 4) P.push([L.truth[k].pose[0], L.truth[k].pose[1], Z + .02, L.truth[k].t]); return P; };
  const TF = pathPts(FAST), TS = pathPts(SLOW);
  const trajPts = e => e.traj.map(r => [r.pose[0], r.pose[1], Z + .03, r.t]);
  const STILL = trajPts(FAST.est.still), IMUP = trajPts(FAST.est.imu);
  const guess = (L, name) => { const R = L.est[name].results; return { t: R.map(r => r.t), v: R.map(r => Math.log10(r.guessErr)) }; };
  const GS = { fast: { still: guess(FAST, 'still'), imu: guess(FAST, 'imu') }, slow: { still: guess(SLOW, 'still'), imu: guess(SLOW, 'imu') } };
  const FSlow = SLOW.figures, FFast = FAST.figures;
  // the robot's positions over the chosen sweep, for the ghost that moves while it is scanned
  const GHOST = SWR.sweepT.map((ts, r) => [FAST.path(SW.t0 + ts)[0], FAST.path(SW.t0 + ts)[1], Z + .12, ts]);
  const BASIN = 0.2;         // the core's criterion for a failed registration (its error over 20 cm), in metres

  scene({
    key: 'lio', mb: 1, bloom: .9,
    ch: ['Ⅳ', '应用', 'APPLICATIONS'],
    sfx: [{ k: 1, off: .2, name: 'tick' }, { k: 5, off: .2, name: 'hit' }, { k: 6, off: .3, name: 'hit' }, { k: 11, off: .6, name: 'hit' }],
    draw(lt, d) {
      bg(lt, .7, [.08, .18, .34]);
      // ---- what is revealed when
      const a0 = sstep(cue(0) - .3, cue(0) + .8, lt);
      const a1 = sstep(cue(1) - .2, cue(1) + .6, lt);
      const a2 = sstep(cue(2) - .2, cue(2) + .6, lt);
      const a3 = sstep(cue(3) - .2, cue(3) + .6, lt);
      const a4 = sstep(cue(4) - .2, cue(4) + .6, lt);
      const a5 = sstep(cue(5) - .2, cue(5) + .6, lt);
      const a6 = sstep(cue(6) - .2, cue(6) + .6, lt);
      const a7 = sstep(cue(7) - .2, cue(7) + .6, lt);
      const a8 = sstep(cue(8) - .2, cue(8) + .6, lt);
      const a9 = sstep(cue(9) - .2, cue(9) + .6, lt);
      const a10 = sstep(cue(10) - .2, cue(10) + .6, lt);
      const a11 = sstep(cue(11) - .2, cue(11) + .6, lt), a11b = sstep(cue(11) + .6, cue(11) + 2.6, lt);
      const a12 = sstep(cue(12) - .2, cue(12) + .6, lt);
      const a13 = sstep(cue(13) - .2, cue(13) + .6, lt);
      // the hand-overs of the panel's two places: [gone by, arriving from], each after the last
      const out2 = sstep(cue(2) - .2, cue(2) + .1, lt), in2 = sstep(cue(2) + .1, cue(2) + .6, lt);
      const out4 = sstep(cue(4) - .2, cue(4) + .1, lt), in4 = sstep(cue(4) + .1, cue(4) + .6, lt);
      const out8 = sstep(cue(8) - .2, cue(8) + .1, lt), in8 = sstep(cue(8) + .1, cue(8) + .6, lt);
      const out13 = sstep(cue(13) - .2, cue(13) + .1, lt), in13 = sstep(cue(13) + .1, cue(13) + .6, lt);
      const aDrive = 1 - in8;                                           // the robot drives until the second job
      // ---- where the robot is: the slow lap from the start, the fast lap from line 5, picked up
      // at the same point of the path so it does not jump; then the chosen sweep, held
      const pmod = (x, m) => ((x % m) + m) % m;
      const tS = pmod(lt - .3, SLOW.T);
      const tF = pmod(pmod(cue(5) - .2 - .3, SLOW.T) / SLOW.T * FAST.T + (lt - cue(5) + .2), FAST.T);
      const fast = a5 > .5, L = fast ? FAST : SLOW;
      let tNow = fast ? tF : tS, j = Math.min(L.sweeps.length - 1, Math.floor(tNow / TSW)), P = fast ? PF[j] : PS[j];
      let rp = L.path(tNow), rth = L.heading(tNow);
      // the chosen sweep: its points are scanned one by one over line 9, then un-distorted over line 11
      const fScan = eio(ph(9, lt));
      if (!aDrive) { P = SW; j = kTurn; rp = P.p0; rth = P.th0; }
      const aFix = eout(a11b), nShown = Math.max(1, Math.round(fScan * NR));
      const aDeskew = 1 - aDrive;

      // ---- the world, from above
      T3.orbit([0, 0, 0], 21.5, -Math.PI / 2, 89 * D2R, 34);
      ctx.save(); ctx.translate(-300, 20);
      T3.begin();
      // The floor's grid is centred on the room, not on the robot: anchored to a moving point its
      // one-pixel lines shimmer as the point moves. The pool of light is the floor's own, drawn
      // here under the robot instead (a 3 m pool: seen from above, a small one is a speck), at the
      // heights the floor itself uses (its sheet is at -.01, its grid at .005).
      VIZ.floor({ at: [0, 0, 0], r: 3, pool: 0, alpha: a0, step: 2, far: 30 });
      if (a0 > .004) {
        T3.disc([rp[0], rp[1], Z], 3.36, [0, 0, 1], { fill: 'rgba(24,84,118,.60)', stroke: null, alpha: a0, noFog: true, seg: 60 });
        T3.disc([rp[0], rp[1], Z + .001], 2.04, [0, 0, 1], { fill: 'rgba(44,138,172,.46)', stroke: null, alpha: a0, noFog: true, seg: 52 });
        T3.ring([rp[0], rp[1], Z + .01], 3.36, [0, 0, 1], { stroke: '#3fb6dc', lw: 1.5, alpha: .45 * a0, noFog: true, seg: 64 });
      }
      // The walls stand above the floor's grid (z = .005): seen from above, anything lower is drawn
      // under it. They are the dim grey of line work, not white: the sweep's points are cyan and
      // have to stand out on them.
      for (const [a, b] of L.world) T3.line([[a[0], a[1], Z + .02], [b[0], b[1], Z + .02]], { stroke: C.dim, lw: 2.4, alpha: a0 * .9, noFog: true });
      VIZ.path(fast ? TF : TS, { color: C.truth, lw: 2, alpha: a0 * lerp(.32, .14, aDeskew), noFog: true });
      if (aDrive > .004) VIZ.trail(fast ? TF : TS, tNow, { color: C.truth, lw: 3, alpha: .9 * a0 * aDrive, stride: 3, noFog: true });
      if (a6 > .004 && aDrive > .004) VIZ.trail(STILL, tNow, { color: C.bad, lw: 2.6, alpha: a6 * aDrive, stride: 1, noFog: true, glow: 'rgba(255,92,108,.35)' });
      if (a7 > .004 && aDrive > .004) VIZ.trail(IMUP, tNow, { color: C.est, lw: 2.2, alpha: a7 * aDrive, stride: 1, noFog: true });
      // the last completed sweep, whole: what the lidar measured, put where a system that assumes no
      // motion within a sweep puts it. It is replaced ten times a second, as a lidar does; a sweep
      // is shown growing only in slow motion, on line 9.
      if (aDrive > .004 && j >= 1) {
        const pts = (fast ? PF[j - 1] : PS[j - 1]).raw.filter(p => p);
        T3.dots(pts, { stroke: C.gyro, r: 2.2, alpha: a0 * aDrive * .9, noFog: true });
      }
      // the second job: the chosen sweep, as measured (wrung out of shape), then turned back
      const dir = Math.sign(SW.rel[NR - 1]) || 1;
      if (aDeskew > .004) {
        const ghostN = Math.max(1, Math.round(fScan * NR));
        const pts = P.raw.map((a, r) => { const b = P.fix[r]; return a ? [lerp(a[0], b[0], aFix), lerp(a[1], b[1], aFix), lerp(Z + .04, Z + .06, aFix)] : null; });
        const rawA = aDeskew * (1 - aFix);
        // line 8: the whole sweep as measured. Line 9: scanned again in slow motion, point by point,
        // early rays pale and late rays amber (each remembers when it was measured), the robot's own
        // positions over the sweep following it. Line 10: the wrung-out shape, in red.
        if (rawA * (1 - a9) > .004) T3.dots(pts.filter(Boolean), { stroke: C.warn, r: 3, alpha: rawA * (1 - a9), noFog: true });
        if (rawA * a9 > .004) {
          if (fScan < 1) VIZ.trail(GHOST, SWR.sweepT[ghostN - 1] + 1e-6, { color: C.truth, lw: 3, alpha: a9 * aDeskew * (1 - aFix), stride: 9, noFog: true });
          const cols = a10 > .5 ? [C.bad, C.bad, C.bad] : [C.gyroHi, C.gyro, C.warn];
          for (let b = 0; b < 3; b++) {
            const bin = []; for (let r = b * 60; r < Math.min((b + 1) * 60, nShown); r++) if (pts[r]) bin.push(pts[r]);
            if (bin.length) T3.dots(bin, { stroke: cols[b], r: 3, alpha: rawA * a9, noFog: true });
          }
        }
        if (aFix > .004) T3.dots(pts.filter(Boolean), { stroke: C.gyro, r: 3, alpha: aFix * aDeskew, noFog: true });
        // what the gyro cannot do: the translation over the sweep, left as a short tick towards where the ray really hit
        if (a12 > .004) { const seg = []; for (let r = 0; r < NR; r += 2) { const a = P.fix[r], b = P.hit[r]; if (a && b) seg.push([a, b]); } for (const s of seg) T3.line(s, { stroke: C.acc, lw: 1.2, alpha: a12 * .8, noFog: true }); }
        // the turn the robot makes over the sweep, about the robot
        if (a10 > .004) VIZ.rotArc([P.p0[0], P.p0[1], Z + .12], [0, 0, 1], [Math.cos(P.th0), Math.sin(P.th0), 0], SW.turn * dir, 1.1, { color: C.gyro, lw: 2.6, alpha: a10 * aDeskew, step: .03, head: .12 });
      }
      // the robot, and the basin a guess has to start in
      const rb = [rp[0], rp[1], Z + .14];
      T3.voxel(rb, .15, { fill: 'rgba(111,227,160,.95)', stroke: C.truthHi, lw: 1.2, alpha: a0, noFog: true });
      T3.arrow([rp[0], rp[1], Z + .2], [rp[0] + .55 * Math.cos(rth), rp[1] + .55 * Math.sin(rth), Z + .2], { stroke: C.truthHi, lw: 3, alpha: a0, head: .2, noFog: true });
      if (a2 > .004 && aDrive > .004) T3.ring([rp[0], rp[1], Z + .03], BASIN, [0, 0, 1], { stroke: C.warn, lw: 1.8, alpha: a2 * aDrive * .95, seg: 40, noFog: true });
      if (a5 > .004 && a6 < .5 && aDrive > .004) {                 // how far it went since the last sweep began
        const q = L.path(j * TSW);
        T3.line([[q[0], q[1], Z + .08], [rp[0], rp[1], Z + .08]], { stroke: C.warn, lw: 5, alpha: a5 * aDrive * (1 - a6) * .95, noFog: true, glow: 'rgba(255,209,102,.5)' });
        T3.ring([q[0], q[1], Z + .08], .12, [0, 0, 1], { stroke: C.warn, lw: 2, alpha: a5 * aDrive * (1 - a6), seg: 20, noFog: true });
      }
      if (a10 > .5 && aDeskew > .5) T3.label((SW.turn / D2R).toFixed(1) + '°', [P.p0[0] + 1.15 * Math.cos(P.th0 + SW.turn * dir), P.p0[1] + 1.15 * Math.sin(P.th0 + SW.turn * dir), Z + .12], { dx: 0, dy: 42, color: C.gyroHi, size: 22, weight: 700, font: F_ZH, alpha: a10 * aDeskew, noFog: true, tick: false });
      T3.end();
      T3.drawLabels();
      ctx.restore();

      // ---- the panel, on the right: the two jobs, the plot, the figures. The plot's place and the
      // figures' place each hand over in sequence: the old content is gone before the next comes in.
      const hx = 1368, hw = 478, wx = hx + 20, ww = hw - 40;
      const yJ = 150, hJ = 112;
      panel(hx, yJ, hw, hJ, { alpha: a0, title: 'THE IMU IN LIO  ·  惯性测量单元的两件事' });
      const jobs = [['①', '配准初值', 'INITIAL GUESS', a3 * (1 - in8), C.est], ['②', '去畸变', 'DE-SKEW', in8, C.gyro]];
      jobs.forEach(([n, zh, en, hi, col], i) => {
        if (hi > .004) { ctx.save(); ctx.globalAlpha = hi * .9; rr(wx + 4, yJ + 40 + i * 34, ww - 8, 30, 8); ctx.fillStyle = i ? 'rgba(90,208,230,.14)' : 'rgba(180,140,255,.14)'; ctx.fill(); ctx.restore(); }
        const al = a0 * lerp(.45, 1, hi);
        text(n + '  ' + zh, wx + 14, yJ + 55 + i * 34, { size: 21, weight: 700, color: hi > .5 ? col : C.ink, align: 'left', alpha: al });
        text(en, wx + 150, yJ + 56 + i * 34, { font: F_EN, size: 13, weight: 600, ls: 2.5, color: C.dim, align: 'left', alpha: al });
      });

      const yP = 278, hP = 330, py = yP + 52, pltH = hP - 52 - 44, x0 = wx + 46, w0 = ww - 46, pad = 16;
      // (1) the lidar's clock: ten sweeps a second, the current one filling
      const aClock = a1 * (1 - out2);
      if (aClock > .004) {
        panel(hx, yP, hw, hP, { alpha: aClock, title: 'LIDAR  ·  ' + HZ + ' 圈/秒  ·  每圈 ' + Math.round(TSW * 1000) + ' ms' });
        const k = Math.floor(tNow * HZ) % HZ, fk = tNow * HZ - Math.floor(tNow * HZ), bw = (ww - 30) / HZ;
        for (let i = 0; i < HZ; i++) {
          ctx.save(); ctx.globalAlpha = aClock * (i === k ? 1 : .8); rr(wx + 10 + i * bw + 3, py + 30, bw - 6, 54, 8); ctx.fillStyle = i === k ? 'rgba(90,208,230,.30)' : 'rgba(133,149,171,.10)'; ctx.fill(); ctx.strokeStyle = i === k ? C.gyro : C.faint; ctx.lineWidth = 1.2; ctx.stroke();
          if (i === k) { rr(wx + 10 + i * bw + 3, py + 30, (bw - 6) * fk, 54, 8); ctx.fillStyle = 'rgba(194,243,251,.55)'; ctx.fill(); }
          ctx.restore();
          text(String(i + 1), wx + 10 + i * bw + bw / 2, py + 104, { font: F_MONO, size: 14, color: i === k ? C.gyroHi : C.dim, alpha: aClock });
        }
        text('一秒内的十圈扫描 · 亮处是正在扫描的一圈', wx + 10, py + 140, { size: 16, color: C.ink, align: 'left', alpha: aClock });
        text('每圈之间，机器人前进 ' + (fast ? FFast.perSweep : FSlow.perSweep).toFixed(2) + ' m', wx + 10, py + 172, { size: 16, color: C.warn, align: 'left', alpha: aClock * a5 });
      }
      // (2) the guess error of every sweep, the still guess against the IMU's, with the basin
      const aGuess = in2 * (1 - out8);
      if (aGuess > .004) {
        panel(hx, yP, hw, hP, { alpha: aGuess, title: 'INITIAL GUESS ERROR  ·  每圈扫描的初值偏差' });
        const vmin = Math.log10(.03), vmax = Math.log10(6), Y = v => py + pltH - pad - (pltH - 2 * pad) * (Math.log10(v) - vmin) / (vmax - vmin);
        ctx.save(); ctx.beginPath(); ctx.rect(x0, py, w0, pltH); ctx.clip();
        const plot = (Lr, g, a, t) => VIZ.wave(x0, py, w0, pltH, [
          { t: g.still.t, v: g.still.v, color: C.bad, lw: 2.2, to: t, alpha: a * (Lr === SLOW ? a4 : a6), head: false },
          { t: g.imu.t, v: g.imu.v, color: C.est, lw: 2.2, to: t, alpha: a * (Lr === SLOW ? a4 : a7), head: false },
        ], { T: Lr.T, vmin, vmax, pad, grid: false, alpha: aGuess });
        if (a5 < .99) plot(SLOW, GS.slow, 1 - a5, tS);
        if (a5 > .004) plot(FAST, GS.fast, a5, tF);
        ctx.restore();
        ctx.save(); ctx.globalAlpha = aGuess * .9; ctx.strokeStyle = C.warn; ctx.lineWidth = 1.4; ctx.setLineDash([6, 5]);
        ctx.beginPath(); ctx.moveTo(x0 + 2, Y(BASIN)); ctx.lineTo(x0 + w0 - 2, Y(BASIN)); ctx.stroke(); ctx.restore();
        for (const [v, lab] of [[.05, '5 cm'], [.2, '20 cm'], [1, '1 m'], [5, '5 m']]) text(lab, x0 - 6, Y(v), { font: F_MONO, size: 13, color: v === BASIN ? C.warn : C.dim, align: 'right', alpha: aGuess });
        text('收敛域 ≈ ' + (BASIN * 100).toFixed(0) + ' cm：起点太远，配准收敛到错误的地方', x0 + 8, py + 18, { size: 14, color: C.warn, align: 'left', alpha: aGuess });
        const T = fast ? FAST.T : SLOW.T;
        for (const s of (fast ? [1, 2, 3] : [5, 10, 15])) text(String(s), x0 + pad + (w0 - 2 * pad) * s / T, py + pltH + 12, { font: F_MONO, size: 13, color: C.dim, alpha: aGuess });
        text((fast ? FFast.speed : FSlow.speed).toFixed(1) + ' m/s', wx + ww - 10, py + pltH + 12, { size: 13, color: C.dim, align: 'right', alpha: aGuess });
        const rows = [['假设没动', C.bad, fast ? a6 : a4], ['IMU 积分', C.est, fast ? a7 : a4]];
        let cx = wx + 6; for (const [s, c, a] of rows) { if (a > .004) { ctx.save(); ctx.globalAlpha = a * aGuess; ctx.fillStyle = c; ctx.fillRect(cx, yP + hP - 22, 22, 5); ctx.restore(); text(s, cx + 30, yP + hP - 20, { size: 16, weight: 600, color: C.ink, align: 'left', alpha: a * aGuess }); } cx += 130; }
      }
      // (3) the turn inside one sweep
      if (in8 > .004) {
        panel(hx, yP, hw, hP, { alpha: in8, title: 'ONE SWEEP  ·  一圈 ' + Math.round(TSW * 1000) + ' ms 内机器人转过的角度' });
        const vmin = 0, vmax = maxTurn / D2R * 1.15, Y = v => py + pltH - pad - (pltH - 2 * pad) * (v - vmin) / (vmax - vmin);
        ctx.save(); ctx.beginPath(); ctx.rect(x0, py, w0, pltH); ctx.clip();
        VIZ.wave(x0, py, w0, pltH, [{ t: Array.from(SWR.sweepT), v: Array.from(SW.rel, v => Math.abs(v) / D2R), color: C.gyro, lw: 2.6, to: fScan * TSW, head: fScan < 1 }], { T: TSW, vmin, vmax, pad, grid: false, alpha: in8 });
        ctx.restore();
        for (const v of [0, 10, 20, 30]) text(v + '°', x0 - 6, Y(v), { font: F_MONO, size: 13, color: C.dim, align: 'right', alpha: in8 * .9 });
        for (const m of [0, 25, 50, 75, 100]) text(m === 100 ? '100 ms' : String(m), x0 + pad + (w0 - 2 * pad) * m / 100, py + pltH + 12, { font: F_MONO, size: 13, color: C.dim, alpha: in8 * .9, align: m === 100 ? 'right' : 'center' });
        text('一圈扫描里机器人一直在动、在转  ·  这就是运动畸变', x0 + 8, py + 18, { size: 14, color: C.ink, align: 'left', alpha: in8 * (1 - a9) });
        text('每个点在不同的时刻测到 · 越晚的点，机器人转得越多', x0 + 8, py + 18, { size: 14, color: C.ink, align: 'left', alpha: in8 * a9 * (1 - a10) });
        text('转弯的一圈：转了 ' + (SW.turn / D2R).toFixed(1) + '°', x0 + 8, py + 18, { size: 14, color: C.gyroHi, align: 'left', alpha: in8 * a10 });
      }

      // the figures the lines quote
      const yR = 624, hR = 236;
      const aR1 = a1 * (1 - out4), aR2 = in4 * (1 - out8), aR3 = in8 * (1 - out13);
      if (aR1 > .004) {
        const a = aR1;
        panel(hx, yR, hw, hR, { alpha: a, title: 'A SWEEP  ·  一圈扫描' });
        kpi(wx + 10, yR + 48, '每秒转', String(HZ), { alpha: a, size: 40, gap: 44, unit: '圈', unitDx: 70 });
        kpi(wx + 170, yR + 48, '每圈耗时', Math.round(TSW * 1000).toString(), { alpha: a, size: 40, gap: 44, unit: 'ms', unitDx: 100 });
        kpi(wx + 10, yR + 160, '起点偏差要在', (BASIN * 100).toFixed(0), { alpha: a * a2, size: 40, gap: 44, unit: 'cm 以内', unitDx: 70, color: C.warn });
      }
      if (aR2 > .004) {
        const a = aR2, F = fast ? FFast : FSlow, aF = a5, aS = 1 - a5;
        panel(hx, yR, hw, hR, { alpha: a, title: 'FIRST JOB  ·  第一件事：给出起点' });
        kpi(wx + 10, yR + 44, '机器人速度', F.speed.toFixed(1), { alpha: a, size: 34, gap: 38, unit: 'm/s', unitDx: 86 });
        kpi(wx + 180, yR + 44, '每圈之间移动', F.perSweep.toFixed(2), { alpha: a, size: 34, gap: 38, unit: 'm', unitDx: 86, color: fast ? C.warn : C.ink });
        const rows = fast
          ? [{ cells: ['假设没动', FFast.still.meanGuess.toFixed(2) + ' m', FFast.still.failed + ' / ' + FFast.n], color: C.bad, alpha: a * a6 }, { cells: ['IMU 积分', FFast.imu.meanGuess.toFixed(2) + ' m', FFast.imu.failed + ' / ' + FFast.n], color: C.est, alpha: a * a7 }]
          : [{ cells: ['假设没动', FSlow.still.meanGuess.toFixed(2) + ' m', FSlow.still.failed + ' / ' + FSlow.n], color: C.bad, alpha: a * aS }, { cells: ['IMU 积分', FSlow.imu.meanGuess.toFixed(2) + ' m', FSlow.imu.failed + ' / ' + FSlow.n], color: C.est, alpha: a * aS }];
        table(wx + 4, yR + 132, [{ label: '初值的平均偏差', w: 180 }, { label: '', w: 130, align: 'right' }, { label: '配准失败', w: 124, align: 'right' }], rows, { alpha: a, rh: 38, hs: 14, fs: 18 });
      }
      if (aR3 > .004) {
        // line 10: the turn; line 11: the residual before and after; line 12: the gyro alone, in their place
        const a = aR3, aRes = a * a11 * (1 - a12);
        panel(hx, yR, hw, hR, { alpha: a, title: 'SECOND JOB  ·  第二件事：去畸变' });
        if (aRes > .004) {
          kpi(wx + 10, yR + 40, '转弯的一圈转了', (SW.turn / D2R).toFixed(1), { alpha: a * a10 * (1 - a12), size: 34, gap: 38, unit: '°', unitDx: 100, color: C.gyroHi });
          barsH(wx + 10, yR + 118, ww - 20, [
            { label: '配准残差 · 不去畸变', v: RES.imu, max: RES.imu * 1.15, color: C.warn, note: RES.imu.toFixed(3) + ' m', alpha: a11 * (1 - a12) },
            { label: '配准残差 · 陀螺去畸变', v: RES.deskew, max: RES.imu * 1.15, color: C.gyro, note: RES.deskew.toFixed(3) + ' m', alpha: a11b * (1 - a12) },
          ], { alpha: a, rh: 42, lw: 210, rw: 100, size: 16, num: 17 });
          text('弯道里的残差  ' + RESC.imu.toFixed(2) + ' → ' + RESC.deskew.toFixed(2) + ' m', wx + 10, yR + 212, { size: 16, color: C.dim, align: 'left', alpha: a * a11b * (1 - a12) });
        }
        if (a12 > .004) {
          text('只用陀螺仪就够了', wx + 10, yR + 74, { size: 30, weight: 700, color: C.gyroHi, align: 'left', alpha: a * a12 });
          text('剩下的平移畸变  ≪  转动畸变', wx + 10, yR + 136, { size: 19, color: C.acc, align: 'left', alpha: a * a12 });
          text('而加速度计的积分，反而不准', wx + 10, yR + 176, { size: 19, color: C.dim, align: 'left', alpha: a * a12 });
        }
      }
      if (in13 > .004) {
        panel(hx, yR, hw, hR, { alpha: in13, title: 'THE SAME SPLIT  ·  同样的分工' });
        table(wx + 4, yR + 56, [{ label: '系统', w: 90 }, { label: '观测', w: 150 }, { label: 'IMU 的两件事', w: 194 }], [
          { cells: ['LIO', '激光点云', '配准初值 · 去畸变'], color: C.gyro, alpha: in13 },
          { cells: ['VIO', '图像特征', '初值 · 去畸变'], color: C.est, alpha: in13 },
        ], { alpha: in13, rh: 44, hs: 15, fs: 19 });
        text('换的只是观测，惯性测量单元做的还是这两件事', wx + 10, yR + 196, { size: 17, color: C.dim, align: 'left', alpha: in13 });
      }
    },
  });
})();

