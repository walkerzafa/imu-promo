// ======================================================================== title
// The film's name, over a slow fly-through of the flight it is about, with the three
// quantities the film is about written on the airframe as it flies: the rate, the
// specific force, and the pose. Everything moves because RUN.flight does.
(() => {
  const FL = RUN.flight, D2R = Math.PI / 180;
  scene({
    key: 'title', mb: 1, bloom: 1.2, wide: true,
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .9, [.07, .24, .38]);
      // the flight plays from its hover, over the length of the scene
      const k = Math.min(FL.p.length - 1, Math.round(eio(clamp(lt / (d - .4))) * (FL.p.length - 1) * .55));
      const P = FL.p[k], R = FL.R[k];
      const k1 = eout(clamp((lt - .3) / 2.2)), k2 = sstep(cue(1) - .2, cue(1) + 1.2, lt);
      // The camera flies alongside, a little above and behind, and aims well above the
      // airframe, so that the airframe keeps to the lower half of the frame: the name is
      // written across the middle (y 392-578) and the airframe's labels must never reach
      // it. Aim 3.4 m up at 9.5 m: the body sits at about y = 650 on screen.
      const ahead = FL.p[Math.min(FL.p.length - 1, k + 160)];
      T3.orbit(T3.add(T3.mix(ahead, P, .35), [0, 0, 3.4]), 9.5 - 1.5 * u, (-50 + 20 * u) * D2R, (25 + 4 * Math.sin(u * Math.PI)) * D2R, 36);
      T3.begin();
      VIZ.floor({ at: [P[0], P[1], 0], r: 7, pool: 1, alpha: 1, far: 50, step: 1 });
      VIZ.trail(FL.p.map((p, i) => [p[0], p[1], p[2], FL.t[i]]), FL.t[k], { color: C.truth, lw: 4, alpha: .9, stride: 6, glow: true, noFog: true });
      VIZ.drone(P, R, 1.3, { glow: true, color: C.gyro, body: C.gyroHi });
      // what it measures, written where it happens
      const w = FL.w[k], f = FL.specific[k];
      const wl = Math.hypot(w[0], w[1], w[2]);
      // the labels go up and to the left, into the half of the frame the name is not in
      // (the name is at y 392-578; the subtitle at 916-1008): below the airframe is the
      // subtitle, so nothing may hang under it
      if (wl > .004) VIZ.vec(P, w, { color: C.gyro, scale: .9, lw: 4, alpha: .95 * k1, glow: 'rgba(90,208,230,.55)' });
      VIZ.vec(P, [f[0] / IMU.G, f[1] / IMU.G, f[2] / IMU.G], { color: C.acc, scale: .7, lw: 4, alpha: .95 * k1, glow: 'rgba(255,180,84,.55)' });
      const top = T3.add(P, [0, 0, .55]);
      if (wl > .004) T3.label((wl / D2R).toFixed(1) + '°/s', T3.add(top, w), { dx: -60, dy: -20, align: 'right', color: C.gyro, size: 22, weight: 700, alpha: .95 * k1, noFog: true, font: F_EN });
      T3.label('1.0 g', T3.add(top, [0, 0, .7]), { dx: 150, dy: -6, align: 'left', color: C.acc, size: 22, weight: 700, alpha: .95 * k1, noFog: true, font: F_EN });
      T3.end();
      T3.drawLabels();

      // the name
      const a = k1;
      text('惯性测量单元', W / 2, 458, { size: 132, weight: 900, color: C.ink, alpha: a, ls: 26, glow: 'rgba(90,208,230,.45)', blur: 44 });
      text('INERTIAL MEASUREMENT UNIT', W / 2, 566, { font: F_EN, size: 24, weight: 600, ls: 13, color: C.dim, alpha: a * .95 });
      // the subtitle of the film: its three parts
      if (k2 > .004) {
        const parts = [['硬件原理', 'CORIOLIS'], ['估计', 'ESTIMATION'], ['应用', 'FLIGHT  ·  ODOMETRY']];
        const ws = [300, 300, 520], gap = 60, total = ws.reduce((x, y) => x + y, 0) + gap * 2;
        let x = W / 2 - total / 2;
        parts.forEach(([zh, en], i) => {
          const kk = eout(clamp((lt - cue(1) - .1 - i * .35) / .8));
          if (kk > .004) {
            text(zh, x + ws[i] / 2, 708, { size: 36, weight: 700, color: [C.acc, C.est, C.gyro][i], alpha: kk * k2, ls: 6 });
            text(en, x + ws[i] / 2, 756, { font: F_EN, size: 15, weight: 600, ls: 5, color: C.dim, alpha: kk * k2 * .9 });
          }
          x += ws[i] + gap;
        });
      }
    },
  });
})();
