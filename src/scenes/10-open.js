// ======================================================================== cold open
// A drone hovers over a dark floor with nothing under it but its own IMU. The body frame
// turns with it, and the two things the IMU measures - the angular rate and the specific
// force - are drawn live from the simulation. Nothing here is drawn by hand: the pose is
// RUN.flight's, the vectors are the flight's own rate and specific force, which is what
// RUN.imu measures.
//
// Layout: the airframe sits in the upper third of the frame, under the cinema bar, with
// room above it for the body's z axis and the force that holds it up. The question is
// written below it. The part is named in the top left, where no 3D label goes.
(() => {
  const FL = RUN.flight, D2R = Math.PI / 180, G = IMU.G;
  const P = FL.p[0].slice(), R = FL.R[0].slice();             // the hover at the very start
  const samples = [];                                          // the flown path, for the reveal at the end
  for (let k = 0; k < FL.p.length; k += 8) samples.push([FL.p[k][0], FL.p[k][1], FL.p[k][2], FL.t[k]]);
  scene({
    key: 'open', mb: 1, bloom: 1.1, wide: true,
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .85, [.07, .26, .40]);
      const k1 = sstep(cue(3) - .1, cue(3) + 2.4, lt);       // the pull-back for the path
      const k2 = sstep(cue(1) - .4, cue(1) + 1.4, lt);       // the chip is named: the vectors come out
      // The camera is placed by the layout, not by eye (findcam.mjs solved for it): with
      // the target 0.9 m under the airframe, a pitch of 26° and a distance of 10 m, the
      // body sits at y≈390 on screen and the top of its z axis at y≈200 - clear of the
      // cinema bar at 92, and of the question at 700. It then rises and pulls back for the
      // path.
      const dist = 10 - 1.2 * sstep(0, 5, lt) + 30 * k1, yaw = (-64 + 8 * u) * D2R, pitch = (26 + 3 * u + 17 * k1) * D2R;
      const tgt = T3.mix(T3.add(P, [0, 0, -.9]), [0, 0, 1.2], k1);
      T3.orbit(tgt, dist, yaw, pitch, 34);
      T3.begin();
      // A small pool of light on a dark floor: the cold open is a machine hovering in the
      // dark, and the floor is only there to say where "down" is. The pool is 5 m across
      // and the sheet beyond it fades out within 16 m, which keeps the frame at the
      // brightness of the finished films (the generic floor lit 37 % of this low camera).
      VIZ.floor({ at: [P[0], P[1], 0], r: 3.6, pool: (1 - .45 * k1) * (1 - .3 * k2), alpha: 1, far: 14 });
      // the path it will fly, drawn while the last line is spoken
      if (k1 > .004) VIZ.trail(samples, 22 * eout(k1), { color: C.truth, lw: 3.4, alpha: k1 * .95, stride: 6, glow: true });
      // the airframe: its rotor rings glow cyan, a body lit from within
      const bob = .03 * Math.sin(lt * 2.1), pp = [P[0], P[1], P[2] + bob];
      VIZ.drone(pp, R, 1.35, { alpha: 1 - .55 * k1, body: C.gyroHi, color: C.gyro, lift: 0, shadow: k1 < .5, glow: true });
      // the body frame, and what the IMU measures in it: the specific force (one g, up
      // the body's z axis) and the angular rate (zero at a hover) - both straight from
      // the simulation. They fade out completely as the camera pulls back.
      if (k2 > .004 && k1 < .99) {
        const a = k2 * (1 - k1);
        VIZ.frame(R, pp, { len: 1.05, alpha: a, lw: 2.6, head: .22, size: 20, discR: .05 });
        const w = FL.w[0], f = FL.specific[0];
        // the specific force, one g along the body's z: what keeps it up. Its label goes
        // out to the right, below the x axis, clear of the axis letters
        VIZ.vec(pp, [f[0] / G, f[1] / G, f[2] / G], { color: C.acc, scale: .95, lw: 4, alpha: a, label: '比力  1 g', dx: 230, dy: 70, glow: 'rgba(255,180,84,.5)', size: 22 });
        // the angular rate, scaled up so that a degree a second is visible
        const wl = Math.hypot(w[0], w[1], w[2]);
        if (wl > .002) VIZ.vec(pp, [w[0], w[1], w[2]], { color: C.gyro, scale: 6, lw: 4, alpha: a, label: (wl / D2R).toFixed(1) + '°/s', dx: -230, dy: 70, glow: 'rgba(90,208,230,.5)', size: 22, align: 'right' });
        else T3.label('角速度 ≈ 0', pp, { dx: -230, dy: 80, color: C.gyro, size: 22, weight: 700, alpha: a, noFog: true, font: F_ZH, align: 'right' });
      }
      T3.end();
      T3.drawLabels();

      // the question, below the airframe, inside the cinema frame
      const aT = win(lt, .8, cue(3) + .4, .9, .7);
      if (aT > .004) {
        text('它知道自己在哪吗？', W / 2, 700, { size: 60, weight: 900, color: C.ink, alpha: aT, ls: 8, glow: 'rgba(90,208,230,.4)', blur: 34 });
        text('DOES IT KNOW WHERE IT IS?', W / 2, 764, { font: F_EN, size: 19, weight: 600, ls: 8, color: C.dim, alpha: aT * .9 });
      }
      // the part, named on its line, at the top left of the picture
      const aI = win(lt, cue(1) - .2, cue(3) + .6, .6, .5);
      if (aI > .004) {
        tag(250, 172, 'IMU  ·  200 Hz', { color: C.gyro, size: 22, alpha: aI });
        text('惯性测量单元', 150, 232, { size: 32, weight: 700, color: C.gyroHi, alpha: aI, ls: 4, align: 'left' });
      }
      // what the episode is about, on the last line
      const aE = win(lt, cue(3) + 1.2, d, .7, .3);
      if (aE > .004) text('怎么测   ·   怎么错   ·   怎么用', W / 2, 846, { size: 40, weight: 700, color: C.ink, alpha: aE, ls: 6 });
    },
  });
})();
