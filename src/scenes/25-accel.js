// ======================================================================== Ⅰ · principle: the accelerometer
// The same spring and proof mass as the gyroscope, with no drive. Accelerate the frame
// and the mass lags behind it; the capacitance changes. But what it reads is not the
// acceleration: it is the specific force. On a table it reads one g, pointing up - the
// table pushing on it. In free fall it reads zero. The film's whole trouble starts here.
//
// What is drawn comes from the core: the readings are IMU.Sensor's own measurement model,
// asked at load time for the three cases (at rest, in free fall, accelerating level), so
// the numbers on screen are what the part would report. The mass, the springs and the
// plates are a drawing of the mechanism - the only thing in the film that is a diagram
// rather than a simulation - and it is driven by the same displacement the readings imply.
(() => {
  const G = IMU.G, D2R = Math.PI / 180;
  // the three readings, from the sensor model itself (each its own sensor: measure()
  // advances the bias drift, so they must not share one)
  const read = (w, f, seed) => IMU.Sensor('tactical', { dt: 1 / 200, seed }).measure(w, f, 25).acc;
  const REST = read([0, 0, 0], [0, 0, G], 2);              // on a table: +1 g on z
  const FALL = read([0, 0, 0], [0, 0, 0], 3);              // in free fall: zero
  const PUSH = read([0, 0, 0], [2.0, 0, G], 4);            // pushed sideways at 2 m/s² while resting
  const restG = IMU.norm(REST) / G, fallG = IMU.norm(FALL) / G;
  // the mechanism: a mass between two springs, between two fixed plates. Its displacement
  // for a specific force f is x = f / k (in the frame's steady state); drawn in metres on
  // the chip's scale: the proof mass moves a few nanometres for a g, which cannot be drawn
  // to scale, so the displacement is exaggerated by a fixed factor and says so on screen.
  const K = 1.0, EXAG = 0.055;                             // drawn metres per m/s²
  const disp = f => [f[0] / K * EXAG, f[1] / K * EXAG, f[2] / K * EXAG];
  scene({
    key: 'accel', mb: 1, bloom: .9,
    ch: ['Ⅰ', '原理', 'THE PRINCIPLE'],
    sfx: [{ k: 3, off: .2, name: 'hit' }, { k: 5, off: .2, name: 'drop' }],
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .55, [.20, .14, .08]);
      // ---- what is revealed when
      const aM = sstep(cue(0) - .3, cue(0) + .9, lt);                     // the mechanism
      const aMove = sstep(cue(1) - .2, cue(1) + .9, lt);                  // accelerated: the mass lags
      const aF = sstep(cue(2) - .3, cue(2) + .9, lt);                     // specific force, the word
      const aTable = sstep(cue(3) - .5, cue(3) + .9, lt);                 // on the table
      const aSup = sstep(cue(4) - .2, cue(4) + .8, lt);                   // the support force
      const aFall = sstep(cue(5) - .6, cue(5) + 1.0, lt);                 // free fall
      const aBoth = sstep(cue(6) - .3, cue(6) + .9, lt);                  // side by side
      const aWorry = sstep(cue(7) - .2, cue(7) + .9, lt);                 // it stays with us
      // the phase the mechanism is in: 0 held still (before), 1 pushed, 2 on the table, 3 falling
      const phase = aFall > .5 ? 3 : aTable > .5 ? 2 : aMove > .5 ? 1 : 0;
      // the fall: the whole apparatus drops, accelerating, for the length of line 5
      const kFall = clamp((lt - (cue(5) - .3)) / Math.max(.6, CUR.lines[5].dur));
      const drop = phase === 3 ? 2.6 * kFall * kFall : 0;
      // which reading is on the dial
      const shown = phase === 3 ? FALL : phase === 2 ? REST : phase === 1 ? PUSH : REST;
      const shownN = IMU.norm(shown) / G;
      // ---- the apparatus, on the left: a frame with a mass on springs between two plates
      const C0 = [0, 0, 1.6 - drop], D2 = D2R;
      // aimed 0.9 above the apparatus so that it sits in the lower half of the world (the
      // world column is x < 1340 - 330 = 1010 in screen terms, with room above for labels)
      T3.orbit(T3.add(C0, [0, 0, .9]), 7.6 - .4 * u, (-70 + 8 * u) * D2, (24 + 2 * Math.sin(u * 6.28)) * D2, 34);
      ctx.save(); ctx.translate(-330, 60);
      T3.begin();
      if (phase !== 3) VIZ.floor({ at: [C0[0], C0[1], 0], r: 3.2, pool: 1 - .7 * aFall, alpha: 1, step: 1, far: 30 });
      else VIZ.floor({ at: [0, 0, 0], r: 4, pool: 1, alpha: 1 - .5 * kFall, step: 1, far: 30 });
      // the table (a slab) when the thing rests on one
      if (aTable > .004 && phase !== 3) {
        const y0 = C0[2] - .42;
        T3.box([-1.5, -1.1, y0 - .12, 1.5, 1.1, y0], { fill: [58, 44, 36], stroke: 'rgba(255,180,84,.5)', lw: 1.2, alpha: aTable });
        T3.box([-1.5, -1.1, y0 - 1.1, 1.5, 1.1, y0 - .12], { fill: [30, 24, 22], stroke: null, alpha: aTable * .8 });
      }
      // the frame: a chip package, open on the near side so the mass shows
      const hw = .62, hh = .46;
      const slab = (c, h, col, a, st) => T3.box([c[0] - h[0], c[1] - h[1], c[2] - h[2], c[0] + h[0], c[1] + h[1], c[2] + h[2]], { fill: col, stroke: st || 'rgba(233,238,245,.55)', lw: 1.1, alpha: a });
      slab(C0, [hw, hw, .05], [26, 30, 40], aM);                                   // the floor of the package
      slab([C0[0], C0[1] - hw + .04, C0[2]], [hw, .04, hh], [26, 30, 40], aM);      // back wall
      slab([C0[0] - hw + .04, C0[1], C0[2]], [.04, hw, hh], [26, 30, 40], aM);      // left wall
      // the fixed plates on the two side walls (inner faces), and the proof mass between them
      const pL = [C0[0] - hw + .12, C0[1], C0[2]], pR = [C0[0] + hw - .12, C0[1], C0[2]];
      const aPl = sstep(cue(1) - .2, cue(1) + .8, lt);
      slab(pL, [.035, .30, .30], [90, 150, 170], aPl, 'rgba(194,243,251,.8)');
      slab(pR, [.035, .30, .30], [90, 150, 170], aPl, 'rgba(194,243,251,.8)');
      // the proof mass, displaced by the specific force the frame feels (x, in the body frame)
      const dp = disp(shown);
      const mc = [C0[0] + dp[0], C0[1], C0[2] + .06];
      slab(mc, [.17, .26, .22], [255, 180, 84], aM, 'rgba(255,233,194,.85)');
      // the springs: from the mass to the left and right walls
      for (const sx of [-1, 1]) {
        const a0 = [mc[0] + sx * .17, mc[1], mc[2]], a1 = [C0[0] + sx * (hw - .05), C0[1], mc[2]];
        const n = 14, pts = [];
        for (let i = 0; i <= n; i++) { const t = i / n, z = Math.sin(t * Math.PI * 6) * .05; pts.push([a0[0] + (a1[0] - a0[0]) * t, a0[1], a0[2] + z]); }
        T3.line(pts, { stroke: '#c9d4e0', lw: 1.6, alpha: aM * .9, noFog: true });
      }
      T3.end();
      // second pass: the vectors and the labels, on top of the package
      T3.begin();
      // the frame's acceleration, when it is pushed
      if (phase === 1) { VIZ.vec(T3.add(C0, [-.3, 0, .75]), [1.0, 0, 0], { color: C.est, scale: .7, lw: 4, alpha: aMove, glow: 'rgba(180,140,255,.5)' });
        T3.label('a = 2 m/s²', T3.add(C0, [.42, 0, .75]), { dx: -6, dy: -26, align: 'right', color: C.est, size: 21, weight: 700, alpha: aMove, noFog: true, font: F_ZH }); }
      // the specific force the sensor reads, as a vector on the mass: what it reports
      if (aF > .004) {
        const fN = shownN;
        // the label sits beside the vector, level with the top of the package, not above it
        const top = T3.add(C0, [0, 0, .62]);
        if (fN > .02) { VIZ.vec(mc, [shown[0] / G, shown[1] / G, shown[2] / G], { color: C.acc, scale: .95, lw: 4.4, alpha: aF, glow: 'rgba(255,180,84,.6)' });
          T3.label('比力  ' + fN.toFixed(2) + ' g', T3.add(top, [shown[0] / G * .95, 0, shown[2] / G * .95]), { dx: -40, dy: -6, align: 'right', color: C.acc, size: 23, weight: 700, alpha: aF, noFog: true, font: F_ZH }); }
        else T3.label('比力  0.00 g', top, { dx: -40, dy: -6, align: 'right', color: C.acc, size: 23, weight: 700, alpha: aF, noFog: true, font: F_ZH });
      }
      // the support force of the table, on line 4: it is this that the sensor feels
      if (aSup > .004 && phase === 2) { VIZ.vec([C0[0], C0[1], C0[2] - .44], [0, 0, 1], { color: C.truth, scale: .8, lw: 4.4, alpha: aSup, glow: 'rgba(111,227,160,.5)' });
        T3.label('桌面的支撑力', [C0[0] - .7, C0[1] + .3, C0[2] - .1], { dx: -30, dy: 40, align: 'right', color: C.truth, size: 21, weight: 700, alpha: aSup, noFog: true, font: F_ZH }); }
      // gravity itself, for contrast: always there, never what is read
      if (aSup > .004) { VIZ.vec(mc, [0, 0, -1], { color: C.dim, scale: .5, lw: 2.4, alpha: aSup * .8 * (phase === 2 ? 1 : .7) });
        T3.label('重力 g', T3.add(mc, [0, 0, -.5]), { dx: -30, dy: 24, align: 'right', color: C.dim, size: 17, weight: 600, alpha: aSup * .8, noFog: true, font: F_ZH }); }
      T3.label('质量块', T3.add(mc, [0, -.3, 0]), { dx: -36, dy: 36, align: 'right', color: C.accHi, size: 18, weight: 600, alpha: aM * .9, noFog: true, font: F_ZH, tick: false });
      if (aPl > .004) T3.label('固定极板', pR, { dx: 44, dy: 70, align: 'left', color: C.gyroHi, size: 17, weight: 600, alpha: aPl * .85, noFog: true, font: F_ZH, tick: false });
      T3.end();
      T3.drawLabels();
      ctx.restore();

      // ---- the readout, right: the dial and the three cases
      const hx = 1368, hw2 = 478, wx = hx + 22, ww = hw2 - 44;
      const aD = aF;
      panel(hx, 150, hw2, 250, { alpha: aD, title: 'ACCELEROMETER  ·  读数 |f| / g' });
      if (aD > .004) {
        // the dial: 0 at the left, 2 g at the right; the needle swings between the cases
        VIZ.needle(wx + 96, 150 + 128, 74, 0, { alpha: 0 });
        const cx = wx + 96, cy = 150 + 132, r = 74, ang = -Math.PI * .78 + Math.PI * 1.56 * clamp(shownN / 2);
        ctx.save(); ctx.globalAlpha = aD;
        ctx.strokeStyle = C.faint; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(cx, cy, r, -Math.PI * .78, Math.PI * .78); ctx.stroke();
        ctx.strokeStyle = C.acc; ctx.lineWidth = 3.2; ctx.lineCap = 'round';
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + r * .84 * Math.sin(ang), cy - r * .84 * Math.cos(ang)); ctx.stroke();
        ctx.fillStyle = C.ink; ctx.beginPath(); ctx.arc(cx, cy, 5, 0, TAU); ctx.fill(); ctx.restore();
        text('0', cx - r * .95, cy + 22, { font: F_MONO, size: 15, color: C.dim, alpha: aD });
        text('1 g', cx, cy - r - 14, { font: F_MONO, size: 15, color: C.dim, alpha: aD });
        text('2 g', cx + r * .95, cy + 22, { font: F_MONO, size: 15, color: C.dim, alpha: aD });
        kpi(wx + 230, 190, '此刻的读数', shownN.toFixed(2), { alpha: aD, size: 58, gap: 62, unit: 'g', unitDx: 150, color: C.acc });
        const where = phase === 3 ? '自由落体中' : phase === 2 ? '静止在桌上' : phase === 1 ? '被推的一刻' : '静止';
        text(where, wx + 230, 330, { size: 21, weight: 600, color: C.ink, align: 'left', alpha: aD });
      }
      // the comparison, on line 6: the two cases side by side, and the one thing they share
      const aC = aBoth;
      panel(hx, 420, hw2, 290, { alpha: aC, title: 'THE AMBIGUITY  ·  加速度计分不清的两种情况' });
      if (aC > .004) {
        const cols = [['静止在桌上', '没有加速度，桌面推着它', restG, C.truth], ['自由落体中', '有加速度 g，什么也不推它', fallG, C.bad]];
        cols.forEach(([t, s, v, col], i) => {
          const x = wx + i * (ww / 2 + 6), w = ww / 2 - 12, y = 420 + 58;
          const a = aC * eout(clamp((lt - cue(6) - .1 - i * .4) / .7));
          if (a <= .004) return;
          ctx.save(); ctx.globalAlpha = a; rr(x, y, w, 150, 10); ctx.fillStyle = 'rgba(255,255,255,.045)'; ctx.fill();
          ctx.strokeStyle = col; ctx.lineWidth = 1.4; ctx.stroke(); ctx.restore();
          text(t, x + 16, y + 30, { size: 21, weight: 700, color: col, align: 'left', alpha: a });
          text(s, x + 16, y + 60, { size: 15, weight: 500, color: C.dim, align: 'left', alpha: a });
          text(v.toFixed(2), x + 16, y + 112, { font: F_MONO, size: 44, weight: 600, color: C.ink, align: 'left', alpha: a });
          text('g', x + 16 + (v >= 1 ? 108 : 100), y + 122, { font: F_MONO, size: 17, color: C.dim, align: 'left', alpha: a });
        });
        text('读数相同的一个量：比力 = a − g', wx, 420 + 240, { size: 19, weight: 600, color: C.warn, alpha: aC * sstep(cue(6) + 1.0, cue(6) + 1.8, lt) });
      }
      // the remark of line 7
      if (aWorry > .004) {
        const e = eout(clamp((lt - cue(7) - .1) / .8));
        text('它测的是比力。', 150, 760, { size: 28, weight: 700, color: C.ink, align: 'left', alpha: e, ls: 2 });
        text('要求加速度，得先知道重力在哪——', 150, 804, { size: 22, weight: 600, color: C.ink, align: 'left', alpha: e });
        text('也就是姿态。', 150, 838, { size: 22, weight: 600, color: C.warn, align: 'left', alpha: e });
      }
      // the exaggeration note, honest about the drawing
      text('示意图：质量块位移已放大', 150, 872, { size: 14, color: C.dim, align: 'left', alpha: aM * .7 * (1 - aWorry) });
    },
  });
})();
