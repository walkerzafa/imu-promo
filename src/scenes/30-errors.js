// ======================================================================== Ⅰ · principle: where the errors come from
// A real part is not clean. Standing still, the gyro still reads a rate - the bias. The
// die warms up and the bias wanders with it. White noise sits on the reading, and scale
// factor and axis misalignment bend it. Everything on screen is RUN.imu (consumer grade)
// and RUN.imuT (tactical): the readings themselves, against what a perfect sensor would
// have read of the same flight (gyroTrue, accTrue).
//
// The first three lines are the bench: a sensor standing still. RUN.imu is a sensor on a
// moving airframe, so for the bench the scene asks the core's own measurement model for
// the readings of a part at rest - at load time, never inside draw.
(() => {
  const D2R = Math.PI / 180, G = IMU.G;
  // a part at rest for 10 s, both grades: what it reads, and what the die does
  const bench = grade => {
    const S = IMU.Sensor(grade, { dt: 1 / 200, seed: 7 }), n = 2000, out = { t: [], g: [], gz: [], gzNoNoise: [], bias: [], temp: [], az: [] };
    for (let k = 0; k < n; k++) {
      const t = k / 200, temp = 25 + 14 * (1 - Math.exp(-t / 6));           // the die warms over the ten seconds
      const m = S.measure([0, 0, 0], [0, 0, G], temp);
      out.t.push(t); out.g.push(m.gyro.map(v => v / D2R)); out.gz.push(m.gyro[2] / D2R); out.gzNoNoise.push(m.gyroIdeal[2] / D2R);
      out.bias.push(m.biasG[2] / D2R); out.temp.push(temp); out.az.push(m.acc[2]);
    }
    return out;
  };
  const BC = bench('consumer'), BT = bench('tactical');
  // the noise: the reading against its own ideal value, as a density
  const arw = (imu, ax) => { let s = 0; for (let k = 0; k < imu.gyro.length; k++) { const d = imu.rawG[k][ax] - imu.idealG[k][ax]; s += d * d; } return Math.sqrt(s / imu.gyro.length * imu.dt) / D2R; };
  const ARW = { c: [arw(RUN.imu, 0), arw(RUN.imu, 1), arw(RUN.imu, 2)], t: [arw(RUN.imuT, 0), arw(RUN.imuT, 1), arw(RUN.imuT, 2)] };
  const biasOf = (imu, ax) => Math.sqrt(imu.bias0.gyro.reduce((s, v, i) => s + (i === ax ? v * v : 0), 0)) / D2R;
  const BIAS = { c: biasOf(RUN.imu, 2), t: biasOf(RUN.imuT, 2) };
  const SF = { c: RUN.imu.grade.gyroSF * 100, t: RUN.imuT.grade.gyroSF * 100 }, MIS = { c: RUN.imu.grade.gyroMis / D2R, t: RUN.imuT.grade.gyroMis / D2R };
  // the gyro's z axis over the flight, both grades, against the truth: for the last line
  const FL = RUN.flight, N = RUN.imu.gyro.length;
  const TZ = Array.from({ length: N }, (_, k) => k * RUN.imu.dt), GZ = RUN.imu.gyro.map(g => g[2] / D2R), GZT = RUN.imuT.gyro.map(g => g[2] / D2R), GZZ = RUN.imu.gyroTrue.map(g => g[2] / D2R);
  scene({
    key: 'errors', mb: 1, bloom: .9,
    ch: ['Ⅰ', '原理', 'THE PRINCIPLE'],
    sfx: [{ k: 1, off: .2, name: 'hit' }, { k: 3, off: .2, name: 'tick' }],
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .5, [.10, .16, .30]);
      const aBench = sstep(cue(0) - .3, cue(0) + .8, lt);
      const aBias = sstep(cue(1) - .2, cue(1) + .8, lt);
      const aTemp = sstep(cue(2) - .2, cue(2) + .8, lt);
      const aNoise = sstep(cue(3) - .2, cue(3) + .7, lt);
      const aGrade = sstep(cue(4) - .3, cue(4) + .9, lt);
      const aT = 1 - sstep(cue(3) + .6, cue(3) + 1.5, lt);                  // the bench gives way to the flight's readings
      // the bench runs its ten seconds from line 1 to line 3
      const kB = Math.min(BC.t.length - 1, Math.round(eio(clamp((lt - cue(1) + .3) / (cue(3) + 2.6 - cue(1)))) * (BC.t.length - 1)));
      // ---- the bench, on the left: a chip on a stand, standing perfectly still
      T3.orbit([0, 0, 1.0], 5.2, (-62 + 6 * u) * D2R, 26 * D2R, 34);
      ctx.save(); ctx.translate(-330, 20);
      T3.begin();
      VIZ.floor({ r: 3, pool: aBench, alpha: aBench, far: 14, step: 1 });
      // the stand and the chip
      T3.box([-1.2, -.7, 0, 1.2, .7, .05], { fill: [34, 40, 54], stroke: 'rgba(233,238,245,.4)', lw: 1.1, alpha: aBench });
      T3.box([-.35, -.35, .05, .35, .35, .5], { fill: [28, 32, 44], stroke: 'rgba(233,238,245,.4)', lw: 1.1, alpha: aBench });
      T3.box([-.22, -.22, .5, .22, .22, .56], { fill: [40, 46, 62], stroke: C.gyroHi, lw: 1.4, alpha: aBench });
      T3.end();
      T3.begin();
      T3.label('静止不动', [0, 0, .62], { dx: 0, dy: -34, color: C.ink, size: 22, weight: 700, alpha: aBench * aT, noFog: true, font: F_ZH, tick: false });
      // what it reads: the bias as a turning arrow above the chip, even though nothing moves
      if (aBias > .004) {
        const g = BC.g[kB], gl = Math.hypot(...g), k = clamp(gl / 3);
        if (gl > .01) {
          const ax = IMU.unit(g), c0 = [0, 0, 1.1];
          VIZ.rotArc(c0, ax, [1 * (ax[2] < .9 ? 0 : 1), ax[2] < .9 ? 0 : 1, ax[2] < .9 ? 1 : 0], 2.2 * eout(k) * (lt > cue(1) ? 1 : 0), .45, { color: C.bad, lw: 3, alpha: aBias, step: .06 });
          T3.label('读数  ' + gl.toFixed(2) + ' °/s', [0, 0, 1.55], { dx: 0, dy: -30, color: C.bad, size: 22, weight: 700, alpha: aBias * aT, noFog: true, font: F_ZH, tick: false });
          T3.label('零偏', [0, 0, 1.55], { dx: 0, dy: 2, color: C.dim, size: 17, weight: 600, alpha: aBias * (1 - aTemp) * aT, noFog: true, font: F_ZH, tick: false });
        }
      }
      // the die warms: the chip's colour goes from cool to warm with RUN's temperature
      if (aTemp > .004) {
        const tc = clamp((BC.temp[kB] - 25) / 14);
        T3.ring([0, 0, .57], .5 + .1 * tc, [0, 0, 1], { stroke: C.acc, lw: 2.2, alpha: aTemp * .9, noFog: true, seg: 48 });
        T3.label('芯片  ' + BC.temp[kB].toFixed(1) + ' °C', [0, .5, .57], { dx: 40, dy: 44, align: 'left', color: C.acc, size: 20, weight: 700, alpha: aTemp * aT, noFog: true, font: F_ZH });
      }
      T3.end(); T3.drawLabels();
      ctx.restore();

      // ---- the panel: the gyro's z reading against time, on the bench
      const hx = 1368, hw = 478, wx = hx + 20, ww = hw - 40;
      const yP = 150, hP = 250;
      panel(hx, yP, hw, hP, { alpha: aBench * aT, title: 'GYRO z  ·  静止时的读数（消费级）' });
      if (aBench * aT > .004) {
        const a = aBench * aT;
        VIZ.wave(wx, yP + 46, ww, hP - 96, [
          { t: BC.t, v: BC.gz, color: C.bad, lw: 1.6, to: BC.t[kB], glow: 'rgba(255,92,108,.4)' },
          { t: BC.t, v: BC.gzNoNoise, color: C.accHi, lw: 2.2, to: BC.t[kB], alpha: aNoise },
          { t: BC.t, v: BC.bias, color: C.warn, lw: 2.6, to: BC.t[kB], alpha: aTemp, dash: [6, 6] },
        ], { T: 10, vmin: -.5, vmax: 3.5, ticks: 2, alpha: a, cursor: BC.t[kB], pad: 16 });
        text('°/s', wx + ww - 4, yP + 58, { font: F_MONO, size: 14, color: C.dim, align: 'right', alpha: a });
        text('秒', wx + ww - 4, yP + hP - 30, { font: F_ZH, size: 14, color: C.dim, align: 'right', alpha: a });
        if (aNoise > .004) VIZ.legend(wx + 4, yP + hP - 52, [['读数', C.bad], ['去掉白噪声', C.accHi], ['零偏', C.warn]], { alpha: a, size: 15, gap: 22 });
      }
      // what the three errors are, each on its line
      const yE = yP + hP + 16;
      panel(hx, yE, hw, 190, { alpha: aBench * aT, title: 'THREE KINDS OF ERROR  ·  三类误差' });
      if (aBench * aT > .004) {
        const a = aBench * aT;
        const rows = [
          ['零偏', aBias, BIAS.c.toFixed(2), '°/s', C.bad],
          ['温漂', aTemp, (BC.bias[BC.bias.length - 1] - BC.bias[0]).toFixed(3), '°/s', C.warn],
          ['白噪声', aNoise, ARW.c[2].toFixed(3), '°/√s', C.accHi],
        ];
        rows.forEach(([name, al, v, un, col], i) => {
          if (al <= .004) return;
          const y = yE + 58 + i * 44;
          ctx.save(); ctx.globalAlpha = al * a * .5; ctx.fillStyle = col; ctx.fillRect(wx + 4, y - 5, 10, 10); ctx.restore();
          text(name, wx + 26, y, { size: 20, weight: 700, color: C.ink, align: 'left', alpha: al * a });
          text(v, wx + 180, y, { font: F_MONO, size: 24, weight: 600, color: col, align: 'left', alpha: al * a });
          text(un, wx + 320, y, { font: F_MONO, size: 16, color: C.dim, align: 'left', alpha: al * a });
        });
      }

      // ---- the last two lines: the flight's readings, both grades against the truth, and
      //      under them the table of the two parts. The panels stay where they are put - they
      //      do not take turns in one place, which had their titles printed on top of each
      //      other while one faded out and the other in.
      const aF = sstep(cue(3) + 1.8, cue(3) + 2.6, lt);            // the flight's readings come in at the end of line 3
      const aG = sstep(cue(4) - .2, cue(4) + .6, lt);              // the table, on line 4
      if (aF > .004) {
        panel(150, 150, 1180, 250, { alpha: aF, title: 'GYRO z ON THE FLIGHT  ·  飞行中的读数，对真值' });
        VIZ.wave(170, 196, 1140, 154, [
          { t: TZ, v: GZZ, color: C.truth, lw: 2.6, glow: 'rgba(111,227,160,.4)' },
          { t: TZ, v: GZ, color: C.bad, lw: 1.2 },
          { t: TZ, v: GZT, color: C.gyroHi, lw: 1.8, alpha: aG },
        ], { T: 22, vmin: -20, vmax: 20, ticks: 5, alpha: aF, pad: 16 });
        text('°/s', 1290, 208, { font: F_MONO, size: 14, color: C.dim, align: 'right', alpha: aF });
        text('秒', 1290, 334, { font: F_ZH, size: 14, color: C.dim, align: 'right', alpha: aF });
        VIZ.legend(170, 372, [['真值', C.truth], ['消费级', C.bad], ['战术级', C.gyroHi]], { alpha: aF, size: 17, gap: 26 });
      }
      if (aG > .004) {
        const yT = 430;
        panel(150, yT, 1180, 250, { alpha: aG, title: 'CONSUMER AGAINST TACTICAL  ·  消费级对战术级' });
        table(190, yT + 54, [{ label: '误差', w: 220 }, { label: '消费级', w: 300, align: 'right' }, { label: '战术级', w: 300, align: 'right' }, { label: '相差', w: 240, align: 'right' }], [
          { cells: ['零偏', BIAS.c.toFixed(2) + ' °/s', BIAS.t.toFixed(3) + ' °/s', '×' + (BIAS.c / BIAS.t).toFixed(0)], alpha: aG },
          { cells: ['白噪声', ARW.c[2].toFixed(3) + ' °/√s', ARW.t[2].toFixed(4) + ' °/√s', '×' + (ARW.c[2] / ARW.t[2]).toFixed(1)], alpha: aG },
          { cells: ['刻度因子', SF.c.toFixed(1) + ' %', SF.t.toFixed(2) + ' %', '×' + (SF.c / SF.t).toFixed(0)], alpha: aG },
          { cells: ['轴间失准', MIS.c.toFixed(1) + '°', MIS.t.toFixed(2) + '°', '×' + (MIS.c / MIS.t).toFixed(0)], alpha: aG },
        ], { alpha: aG, rh: 42, hs: 15, fs: 18 });
      }
    },
  });
})();
