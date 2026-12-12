// ======================================================================== finale
// Back to the hover the film opened on, with everything the film established on screen at
// once: the two things the IMU measures, the drift they fall into alone, and the one line
// every navigation system is built on. The airframe, its vectors and the floor are the
// cold open's, so the film closes where it opened.
(() => {
  const FL = RUN.flight, D2R = Math.PI / 180, G = IMU.G;
  const P = FL.p[0].slice(), R = FL.R[0].slice();
  const F = RUN.figures;
  scene({
    key: 'finale', mb: 1, bloom: 1.1, wide: true,
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .8, [.07, .22, .36]);
      const k1 = sstep(.4, 1.6, lt);                             // the airframe and what it measures
      const k2 = sstep(cue(1) - .3, cue(1) + .9, lt);            // the drift, as a number
      const k3 = sstep(cue(2) - .3, cue(2) + .9, lt);            // but it is fast
      const k4 = sstep(cue(3) - .2, cue(3) + 1.1, lt);           // the line
      // the camera of the cold open, turning a little more
      const dist = 10 - 1.0 * sstep(0, 4, lt), yaw = (-64 + 10 * u) * D2R, pitch = 26 * D2R;
      T3.orbit(T3.add(P, [0, 0, -.9]), dist, yaw, pitch, 34);
      T3.begin();
      // the cold open's floor: a small pool on a dark floor, at the same low camera (the
      // generic 8 m pool with a 50 m sheet lit 36 % of this frame)
      VIZ.floor({ at: [P[0], P[1], 0], r: 3.6, pool: 1, alpha: k1, far: 14 });
      const bob = .03 * Math.sin(lt * 2.1), pp = [P[0], P[1], P[2] + bob];
      VIZ.drone(pp, R, 1.35, { alpha: k1, glow: true, color: C.gyro, body: C.gyroHi, lift: 0 });
      if (k1 > .004) {
        VIZ.frame(R, pp, { len: 1.05, alpha: k1, lw: 2.6, head: .22, size: 20, discR: .05 });
        const w = FL.w[0], f = FL.specific[0];
        VIZ.vec(pp, [f[0] / G, f[1] / G, f[2] / G], { color: C.acc, scale: .95, lw: 4, alpha: k1, label: '比力', dx: 230, dy: 70, size: 22, glow: 'rgba(255,180,84,.5)' });
        const wl = Math.hypot(w[0], w[1], w[2]);
        if (wl > .002) VIZ.vec(pp, [w[0], w[1], w[2]], { color: C.gyro, scale: 6, lw: 4, alpha: k1, label: (wl / D2R).toFixed(1) + '°/s', dx: -230, dy: 70, size: 22, glow: 'rgba(90,208,230,.5)', align: 'right' });
        else T3.label('角速度', pp, { dx: -230, dy: 80, color: C.gyro, size: 22, weight: 700, alpha: k1, noFog: true, font: F_ZH, align: 'right' });
      }
      T3.end();
      T3.drawLabels();
      // the name, top left, small
      text('惯性测量单元', 150, 160, { size: 26, weight: 700, color: C.gyro, alpha: k1 * .9, align: 'left', ls: 4 });
      // what it measures, and what it does with it: three lines, the last one the film's own
      const lines = [
        [cue(0) + .2, '测的不是位置，是转动和比力。', C.ink, 1],
        [cue(1) + .1, '有噪声，有零偏，积分了就发散。', C.bad, 1],
        [cue(2) + .1, '但它快，而且永远在线。', C.gyroHi, 1],
      ];
      // The three lines sit at y 640-764. When the film's own line arrives (line 3) they
      // step back and dim, and it takes their place below them: only one of the two is
      // read at a time.
      const aAll = 1 - .8 * k4;
      let y = 640 - 26 * k4;
      for (const [t0, s, col] of lines) {
        const a = eout(clamp((lt - t0) / .7)) * aAll;
        if (a > .004) text(s, W / 2, y, { size: 40, weight: 700, color: col, alpha: a, ls: 4 });
        y += 62;
      }
      // the numbers of the film, small, under the airframe: the drift, the fix
      if (k2 > .004) {
        const dc = F.drift.consumer[2], dtl = F.drift.tactical[2], fx = F.filter.pos10;
        text(`22 秒，纯积分：消费级 ${dc.toFixed(0)} m   战术级 ${dtl.toFixed(0)} m`, 150, 560, { size: 19, color: C.dim, align: 'left', alpha: k2 * k2 * .95 * (1 - .6 * k4) });
        text(`加上每秒十次的位置修正：${fx.toFixed(2)} m`, 150, 592, { size: 19, color: C.dim, align: 'left', alpha: k3 * .95 * (1 - .6 * k4) });
      }
      // the line every navigation system is built on, in a band of its own
      if (k4 > .004) {
        ctx.save(); ctx.globalAlpha = k4 * .9; ctx.strokeStyle = C.gyro; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(W / 2 - 560, 800); ctx.lineTo(W / 2 - 470, 800); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(W / 2 + 470, 800); ctx.lineTo(W / 2 + 560, 800); ctx.stroke(); ctx.restore();
        text('让它来传播，让别的传感器来修正。', W / 2, 850, { size: 44, weight: 900, color: C.ink, alpha: k4, ls: 5, glow: 'rgba(90,208,230,.35)', blur: 28 });
      }
      void u;
    },
  });
})();
