// ======================================================================== Ⅳ · applications: the rate loop
// The flight controller's innermost loop closes on the gyro. Everything on screen is one of
// RUN.fly's runs: live, dead (the gyro's feedback cut), noisy and slow (a 50 Hz gyro), and the
// delay sweep, twelve runs with the gyro 0…80 ms late. The loop is fine with noise, with 50
// samples a second, and with twenty milliseconds of delay; it comes apart between two of the
// swept delays, and that interval - read from the runs' own `stable` flags - is the figure the
// last line is about. Nothing here is a typed number: the curves are the runs, the readouts
// are their rms and hold, the loop rate is the reciprocal of the run's dt.
//
// Layout: the world on the left, a panel on the right. Lines 1–3 build the cascade around the
// airframe as three nested loops, the innermost one the gyro feeds. Line 4 cuts that feedback
// and the airframe flies the dead run; lines 4–5 put its roll against the command. From line 6
// the panel shows the delay sweep, curve by curve, over the hunting-versus-delay plot.
(() => {
  const FL = RUN.fly, D2R = Math.PI / 180, dt = FL.live.dt;
  const TT = Array.from(FL.live.t);                                   // 0…6 s: the loop's own clock
  const dg = a => a.map(v => v / D2R);                                // the core is in radians; the screen shows degrees
  const ROLL = { live: dg(FL.live.roll), dead: dg(FL.dead.roll), noisy: dg(FL.noisy.roll), slow: dg(FL.slow.roll) };
  const CMD = dg(FL.live.rollCmd);
  const RMS = { live: FL.live.rms / D2R, dead: FL.dead.rms / D2R, noisy: FL.noisy.rms / D2R, slow: FL.slow.rms / D2R };
  const SW = FL.delaySweep, MS = SW.map(r => r.delay * 1000), HOLD = SW.map(r => r.hold / D2R);
  const MSsec = MS.map(m => m / 1000), LOGHOLD = HOLD.map(v => Math.log10(v));     // the hunting-versus-delay curve, sampled once
  const runAt = m => SW.reduce((a, r) => Math.abs(r.delay * 1000 - m) < Math.abs(a.delay * 1000 - m) ? r : a);
  const DEL = [20, 40, 60].map(m => ({ ms: m, roll: dg(runAt(m).roll), hold: runAt(m).hold / D2R }));
  const kBreak = SW.findIndex(r => !r.stable);                        // the first late run that hunts
  const COLLAPSE = [MS[kBreak - 1], MS[kBreak]];                      // it comes apart between these two delays
  const RATE = Math.round(1 / dt);                                    // the loop rate, from the run's own time step
  const at = (arr, t) => { const k = clamp(t / dt, 0, arr.length - 1.001), i = Math.floor(k); return arr[i] + (arr[i + 1] - arr[i]) * (k - i); };

  // the cascade, in screen pixels under the translated world: three nested loops
  const RING = [[90, 190, 1250, 870], [180, 270, 1160, 800], [270, 350, 1070, 724]];
  const BLK = [312, 512, 492, 580];                                   // the rate loop, as a block inside the innermost ring
  const FB = 664;                                                     // the y of the gyro's feedback path
  const ring = (b, col, a, lw) => { if (a <= .004) return; ctx.save(); ctx.globalAlpha = a; ctx.strokeStyle = col; ctx.lineWidth = lw; rr(b[0], b[1], b[2] - b[0], b[3] - b[1], 28); ctx.stroke(); ctx.restore(); };
  const arrow2 = (x0, y0, x1, y1, col, a, lw) => {
    if (a <= .004) return;
    const th = Math.atan2(y1 - y0, x1 - x0), hl = 14;
    ctx.save(); ctx.globalAlpha = a; ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1);
    ctx.moveTo(x1, y1); ctx.lineTo(x1 - hl * Math.cos(th - .42), y1 - hl * Math.sin(th - .42));
    ctx.moveTo(x1, y1); ctx.lineTo(x1 - hl * Math.cos(th + .42), y1 - hl * Math.sin(th + .42)); ctx.stroke(); ctx.restore();
  };
  // a legend whose entries can come in one by one
  const legend = (x, y, entries, a) => {
    let cx = x;
    for (const [s, col, e] of entries) {
      if (e <= .004) continue;
      ctx.save(); ctx.globalAlpha = a * e; ctx.fillStyle = col; ctx.fillRect(cx, y - 3, 22, 5); ctx.restore();
      text(s, cx + 30, y, { size: 16, weight: 600, color: C.ink, align: 'left', alpha: a * e * .95 });
      ctx.font = `600 16px ${F_ZH}`; cx += 30 + ctx.measureText(s).width + 18;
    }
  };

  scene({
    key: 'flight', mb: 1, bloom: .9,
    ch: ['Ⅳ', '应用', 'APPLICATIONS'],
    sfx: [{ k: 2, off: 2.8, name: 'tick' }, { k: 4, off: .4, name: 'hit' }, { k: 6, off: .1, name: 'hit' }, { k: 8, off: 3.1, name: 'hit' }],
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .7, [.08, .18, .34]);
      // ---- what is revealed when. Where in a line its second half is spoken is a share of the
      // line's duration (the lines were re-laid from the recorded speech once; shares survive that)
      const o1b = .39 * CUR.lines[1].dur, o2b = .49 * CUR.lines[2].dur, o5b = .46 * CUR.lines[5].dur, o7b = .51 * CUR.lines[7].dur, o8b = .43 * CUR.lines[8].dur;
      const a0 = sstep(cue(0) - .3, cue(0) + .8, lt);                 // the airframe
      const a1 = sstep(cue(1) - .3, cue(1) + .6, lt), a1b = sstep(cue(1) + o1b, cue(1) + o1b + .7, lt);   // outer loop, inner loop
      const a2 = sstep(cue(2) - .2, cue(2) + .6, lt), a2b = sstep(cue(2) + o2b, cue(2) + o2b + .8, lt);   // the rate loop, the gyro's feedback
      const a3 = sstep(cue(3) - .2, cue(3) + .6, lt);                 // its rate
      const a4 = sstep(cue(4) - .2, cue(4) + .5, lt);                 // the feedback cut
      const a5 = sstep(cue(5) - .2, cue(5) + .6, lt), a5b = sstep(cue(5) + o5b, cue(5) + o5b + .6, lt);  // noisy, 50 Hz
      const aAout = sstep(cue(6) - .2, cue(6) + .3, lt);               // the first panel leaves before the second comes
      const a6 = sstep(cue(6) + .3, cue(6) + .9, lt);                 // delay
      const a7 = sstep(cue(7) - .3, cue(7) + .5, lt), a7b = sstep(cue(7) + o7b, cue(7) + o7b + .7, lt);  // 0 ms, 20 ms
      const a8a = sstep(cue(8) - .2, cue(8) + .5, lt), a8b = sstep(cue(8) + o8b, cue(8) + o8b + .6, lt); // 40 ms, 60 ms
      const a9 = sstep(cue(9) - .2, cue(9) + .6, lt);                 // SPI against I2C
      const aCascade = a1 * (1 - .72 * a4) * (1 - aAout), aPanelA = a4 * (1 - aAout), aPanelB = a6;
      const aFb = a2b * (1 - a4);                                      // the gyro's feedback path, whole
      // which run the airframe flies, and where in it
      let run = ROLL.live, tRun = lt - .3, col = C.truth, body = C.truth;
      if (a4 > .5) { run = ROLL.dead; tRun = clamp((lt - cue(4) - .3) / 6) * 6; col = C.bad; body = C.bad; }   // plays once: it ends upside down
      if (a5 > .5) { run = ROLL.noisy; tRun = (lt - cue(5)) % 6; col = C.warn; body = C.warn; }
      if (a5b > .5) { run = ROLL.slow; tRun = (lt - cue(5) - o5b) % 6; col = C.gyro; body = C.gyro; }
      if (a6 > .5) { run = ROLL.live; tRun = (lt - cue(6)) % 6; col = C.truth; body = C.truth; }
      if (a7b > .5) { run = DEL[0].roll; tRun = (lt - cue(7) - o7b) % 6; col = C.gyro; body = C.gyro; }
      if (a8a > .5) { run = DEL[1].roll; tRun = (lt - cue(8)) % 6; col = C.warn; body = C.warn; }
      if (a8b > .5) { run = DEL[2].roll; tRun = (lt - cue(8) - o8b) % 6; col = C.bad; body = C.bad; }
      if (a9 > .5) { run = ROLL.live; tRun = (lt - cue(9)) % 6; col = C.truth; body = C.truth; }
      const rollNow = at(run, tRun) * D2R;

      // ---- the world
      T3.orbit([0, 0, 1.12], 10, (-58 + 6 * u) * D2R, 26 * D2R, 34);
      ctx.save(); ctx.translate(-300, 20); ctx.translate(140, -16);
      T3.begin();
      VIZ.floor({ at: [0, 0, 0], r: lerp(1.7, 2.1, a6), pool: 1, alpha: a0, step: 1 });
      if (a0 > .004) VIZ.drone([0, 0, 1.25], IMU.rotFromEuler(rollNow, 0, 0), 1.15, { alpha: a0, glow: true, color: col, body, lift: 0, shadow: false });
      T3.end();
      T3.drawLabels();
      ctx.restore();
      // how late the gyro is, over the airframe, while each delayed run flies
      tag(800, 392, '陀螺晚 ' + DEL[0].ms + ' ms', { font: F_ZH, color: C.gyro, stroke: C.gyro, fill: 'rgba(90,208,230,.14)', size: 20, alpha: a7b * (1 - a8a), align: 'center' });
      tag(800, 392, '陀螺晚 ' + DEL[1].ms + ' ms · 开始抖', { font: F_ZH, color: C.warn, stroke: C.warn, fill: 'rgba(255,209,102,.12)', size: 20, alpha: a8a * (1 - a8b), align: 'center' });
      tag(800, 392, '陀螺晚 ' + DEL[2].ms + ' ms · 振荡', { font: F_ZH, color: C.badHi, stroke: C.bad, fill: 'rgba(255,92,108,.16)', size: 20, alpha: a8b * (1 - a9), align: 'center' });

      // the cascade, drawn over the world
      ring(RING[0], C.axis, aCascade * a1, 2);
      ring(RING[1], C.dim, aCascade * a1b, 2);
      ring(RING[2], C.gyro, aCascade * a2, 2.6);
      if (aCascade * a1 > .004) {
        text('位置环', 120, 224, { size: 28, weight: 700, color: C.ink, align: 'left', alpha: aCascade * a1 });
        text('POSITION LOOP  ·  位置误差 → 期望姿态', 120, 258, { size: 15, color: C.dim, align: 'left', alpha: aCascade * a1 });
      }
      if (aCascade * a1b > .004) {
        text('姿态环', 210, 304, { size: 28, weight: 700, color: C.ink, align: 'left', alpha: aCascade * a1b });
        text('ATTITUDE LOOP  ·  姿态误差 → 期望角速度', 210, 338, { size: 15, color: C.dim, align: 'left', alpha: aCascade * a1b });
      }
      if (aCascade * a2 > .004) {
        const a = aCascade * a2;
        // the innermost loop as a block: the rate loop, and the rate it runs at
        ctx.save(); ctx.globalAlpha = a * .9; rr(BLK[0], BLK[1], BLK[2] - BLK[0], BLK[3] - BLK[1], 14); ctx.fillStyle = 'rgba(90,208,230,.13)'; ctx.fill(); ctx.strokeStyle = C.gyro; ctx.lineWidth = 2; ctx.stroke(); ctx.restore();
        text('角速度环', (BLK[0] + BLK[2]) / 2, BLK[1] + 26, { size: 26, weight: 700, color: C.gyroHi, alpha: a });
        const pulse = a3 * (.7 + .3 * Math.sin(lt * TAU * 2.2));
        text(RATE + ' Hz', (BLK[0] + BLK[2]) / 2, BLK[1] + 55, { font: F_MONO, size: 20, weight: 600, color: a3 > .004 ? C.ink : C.dim, alpha: a * lerp(1, pulse, a3) });
        // a pulse running round the innermost ring while its rate is spoken
        if (a3 > .004) {
          ctx.save(); ctx.globalAlpha = a * a3; ctx.strokeStyle = C.gyroHi; ctx.lineWidth = 5; ctx.setLineDash([70, 2300]); ctx.lineDashOffset = -lt * 640;
          rr(RING[2][0], RING[2][1], RING[2][2] - RING[2][0], RING[2][3] - RING[2][1], 28); ctx.stroke(); ctx.restore();
        }
        // the forward path: the loop drives the motors, the motors the airframe
        arrow2(BLK[2] + 4, 546, BLK[2] + 44, 546, C.dim, a, 2.4);
        tag(BLK[2] + 50, 546, '电机', { font: F_ZH, color: C.ink, stroke: C.dim, fill: 'rgba(133,149,171,.12)', size: 17, alpha: a });
        arrow2(BLK[2] + 126, 546, BLK[2] + 168, 546, C.dim, a, 2.4);
        // the gyro's feedback: from the airframe back into the innermost loop. It is cut on line 4.
        const cut = a4 * (1 - a6), aPath = Math.max(aFb * aCascade, cut);
        ctx.save(); ctx.globalAlpha = aPath * (cut > .5 ? 1 : .95); ctx.strokeStyle = cut > .5 ? C.bad : C.gyro; ctx.lineWidth = cut > .5 ? 2 : 3;
        if (cut > .5) ctx.setLineDash([9, 7]);
        ctx.beginPath(); ctx.moveTo(800, 612); ctx.lineTo(800, FB); ctx.lineTo(BLK[0] + 70, FB); ctx.lineTo(BLK[0] + 70, BLK[3] + 6); ctx.stroke(); ctx.restore();
        if (aPath > .004 && cut < .5) arrow2(BLK[0] + 70, FB + 14, BLK[0] + 70, BLK[3] + 4, C.gyro, aPath, 3);
        text('陀螺仪', 824, FB, { size: 21, weight: 700, color: cut > .5 ? C.bad : C.gyro, align: 'left', alpha: aPath, glow: 'rgba(0,0,0,.9)', blur: 6 });
        if (cut > .004) {
          ctx.save(); ctx.globalAlpha = cut; ctx.strokeStyle = C.bad; ctx.lineWidth = 5; ctx.lineCap = 'round';
          ctx.beginPath(); ctx.moveTo(588, FB - 12); ctx.lineTo(612, FB + 12); ctx.moveTo(612, FB - 12); ctx.lineTo(588, FB + 12); ctx.stroke(); ctx.restore();
          tag(600, FB + 36, '反馈切断', { font: F_ZH, color: C.badHi, stroke: C.bad, fill: 'rgba(255,92,108,.16)', size: 18, alpha: cut, align: 'center' });
        }
      }

      // "delay", the word, while line 6 is spoken; then the two buses on the last line
      const aWord = a6 * (1 - a7);
      if (aWord > .004) {
        text('真正不能忍的：延迟', 150, 262, { size: 48, weight: 900, color: C.bad, align: 'left', alpha: aWord, ls: 4 });
        text('DELAY', 152, 312, { font: F_EN, size: 18, weight: 600, ls: 8, color: C.dim, align: 'left', alpha: aWord });
      }
      if (a9 > .004) {
        tag(150, 248, 'SPI  串行外设接口   ≈ 10 MHz', { color: C.gyro, stroke: C.gyro, fill: 'rgba(90,208,230,.14)', size: 24, alpha: a9 });
        tag(150, 318, 'I²C  两线总线   400 kHz – 3.4 MHz', { color: C.dim, stroke: C.dim, fill: 'rgba(133,149,171,.12)', size: 24, alpha: a9 });
        text('SPI  而不是  I²C', 152, 390, { size: 24, weight: 700, color: C.ink, align: 'left', alpha: a9 });
        text(COLLAPSE[0] + '–' + COLLAPSE[1] + ' ms', 150, 470, { font: F_MONO, size: 54, weight: 600, color: C.bad, align: 'left', alpha: a9 });
        text('环在这段延迟之间崩溃 · 省下的就是这几毫秒', 152, 518, { size: 22, weight: 500, color: C.ink, align: 'left', alpha: a9 });
      }

      // ---- the panel, on the right
      const hx = 1368, hw = 478, wx = hx + 20, ww = hw - 40;
      const yA = 150, hA = 340, py = yA + 50, pltH = hA - 50 - 112;
      // A: the roll against the command, with the feedback cut, then with noise and at 50 Hz
      if (aPanelA > .004) {
        panel(hx, yA, hw, hA, { alpha: aPanelA, title: 'ROLL  ·  指令 → 实际横滚' });
        ctx.save(); ctx.beginPath(); ctx.rect(wx, py, ww, pltH); ctx.clip();
        VIZ.wave(wx, py, ww, pltH, [
          { t: TT, v: CMD, color: C.dim, lw: 1.6, dash: [7, 6], head: false },
          { t: TT, v: ROLL.live, color: C.truth, lw: 2.6, head: false },
          { t: TT, v: ROLL.dead, color: C.bad, lw: 2.6, head: false, glow: 'rgba(255,92,108,.45)', alpha: a4 },
          { t: TT, v: ROLL.noisy, color: C.warn, lw: 2, head: false, alpha: a5 },
          { t: TT, v: ROLL.slow, color: C.gyro, lw: 2.2, head: false, alpha: a5b },
        ], { T: 6, vmin: -25, vmax: 25, ticks: 1, cursor: tRun, alpha: aPanelA, pad: 14 });
        ctx.restore();
        text('°', wx + 16, py + 12, { font: F_MONO, size: 14, color: C.dim, align: 'left', alpha: aPanelA });
        text('+25', wx + 16, py + 30, { font: F_MONO, size: 13, color: C.dim, align: 'left', alpha: aPanelA * .8 });
        text('−25', wx + 16, py + pltH - 22, { font: F_MONO, size: 13, color: C.dim, align: 'left', alpha: aPanelA * .8 });
        for (const s of [1, 2, 3, 4, 5]) text(String(s), wx + 14 + (ww - 28) * s / 6, py + pltH + 11, { font: F_MONO, size: 13, color: C.dim, alpha: aPanelA * .8 });
        text('秒', wx + ww - 14, py + pltH + 11, { size: 13, color: C.dim, align: 'right', alpha: aPanelA * .8 });
        legend(wx + 4, yA + hA - 58, [['指令', C.dim, 1], ['正常', C.truth, 1], ['无反馈', C.bad, a4], ['噪声', C.warn, a5], ['50 Hz', C.gyro, a5b]], aPanelA);
      }
      if (aPanelA > .004) {
        // the numbers the lines quote
        const yT = yA + hA + 16, hT = 150 + 100 * a5;
        panel(hx, yT, hw, hT, { alpha: aPanelA, title: 'TRACKING ERROR  ·  RMS 跟踪误差' });
        kpi(hx + hw - 22, yT + 14, '误差涨了', '×' + Math.round(RMS.dead / RMS.live), { alpha: aPanelA, size: 34, gap: 36, color: C.bad, align: 'right' });
        table(wx + 4, yT + 54, [{ label: '陀螺仪', w: 190 }, { label: 'rms 误差', w: 120, align: 'right' }, { label: '', w: 120, align: 'right' }], [
          { cells: ['正常', RMS.live.toFixed(1) + '°', ''], alpha: aPanelA },
          { cells: ['无反馈', RMS.dead.toFixed(0) + '°', '飞掉'], color: C.bad, alpha: aPanelA },
          { cells: ['噪声更大', RMS.noisy.toFixed(1) + '°', '还能用'], color: C.warn, alpha: aPanelA * a5 },
          { cells: ['每秒 50 次', RMS.slow.toFixed(1) + '°', '也够'], color: C.gyro, alpha: aPanelA * a5b },
        ], { alpha: aPanelA, rh: 34, hs: 15, fs: 18 });
      }
      // B: the delay sweep
      if (aPanelB > .004) {
        panel(hx, yA, hw, hA, { alpha: aPanelB, title: 'ROLL  ·  陀螺仪晚到多少毫秒' });
        ctx.save(); ctx.beginPath(); ctx.rect(wx, py, ww, pltH); ctx.clip();
        VIZ.wave(wx, py, ww, pltH, [
          { t: TT, v: CMD, color: C.dim, lw: 1.6, dash: [7, 6], head: false },
          { t: TT, v: ROLL.live, color: C.truth, lw: 2.4, head: false, alpha: a7 },
          { t: TT, v: DEL[0].roll, color: C.gyro, lw: 2.2, head: false, alpha: a7b },
          { t: TT, v: DEL[1].roll, color: C.warn, lw: 2.2, head: false, alpha: a8a },
          { t: TT, v: DEL[2].roll, color: C.bad, lw: 2.4, head: false, alpha: a8b, glow: 'rgba(255,92,108,.45)' },
        ], { T: 6, vmin: -36, vmax: 36, ticks: 1, cursor: tRun, alpha: aPanelB, pad: 14 });
        ctx.restore();
        text('+36°', wx + 16, py + 12, { font: F_MONO, size: 13, color: C.dim, align: 'left', alpha: aPanelB * .8 });
        text('−36°', wx + 16, py + pltH - 12, { font: F_MONO, size: 13, color: C.dim, align: 'left', alpha: aPanelB * .8 });
        for (const s of [1, 2, 3, 4, 5]) text(String(s), wx + 14 + (ww - 28) * s / 6, py + pltH + 11, { font: F_MONO, size: 13, color: C.dim, alpha: aPanelB * .8 });
        text('秒', wx + ww - 14, py + pltH + 11, { size: 13, color: C.dim, align: 'right', alpha: aPanelB * .8 });
        legend(wx + 4, yA + hA - 58, [['指令', C.dim, 1], ['0 ms', C.truth, a7], ['20 ms', C.gyro, a7b], ['40 ms', C.warn, a8a], ['60 ms', C.bad, a8b]], aPanelB);

        // the hunting while the command is held, against the gyro's delay (a log axis: three decades)
        const yH = yA + hA + 16, hH = 354, hy = yH + 54, hh = 214, pad = 18, x0 = wx + 40, w0 = ww - 40;
        const vmin = -2.4, vmax = 1.7;
        const X = m => x0 + pad + (w0 - 2 * pad) * m / 80, Y = v => hy + hh - pad - (hh - 2 * pad) * (Math.log10(v) - vmin) / (vmax - vmin);
        panel(hx, yH, hw, hH, { alpha: aPanelB, title: 'HUNTING vs DELAY  ·  指令保持时的最大误差' });
        // the curve is revealed delay by delay, with the lines that name each delay
        const toMs = 20 * a7 + 20 * a7b + 20 * a8a + 20 * a8b + 20 * a9;
        VIZ.wave(x0, hy, w0, hh, [{ t: MSsec, v: LOGHOLD, color: C.dim, lw: 2.2, head: false, to: toMs / 1000 }], { T: .08, vmin, vmax, pad, grid: false, alpha: aPanelB });
        for (const [v, lab] of [[.01, '0.01°'], [.1, '0.1°'], [1, '1°'], [10, '10°']]) text(lab, x0 - 6, Y(v), { font: F_MONO, size: 13, color: C.dim, align: 'right', alpha: aPanelB * .85 });
        for (const m of [0, 20, 40, 60, 80]) text(m ? String(m) : '0', X(m), hy + hh + 11, { font: F_MONO, size: 13, color: C.dim, alpha: aPanelB * .85 });
        text('陀螺延迟 (ms)', x0 + w0 / 2, hy + hh + 30, { size: 13, color: C.dim, alpha: aPanelB * .85 });
        // where it comes apart: named to the left of the band, above the flat part of the curve
        if (a8b > .004) {
          ctx.save(); ctx.globalAlpha = a8b * .22; ctx.fillStyle = C.bad; ctx.fillRect(X(COLLAPSE[0]), hy + 6, X(COLLAPSE[1]) - X(COLLAPSE[0]), hh - 12); ctx.restore();
          text('崩溃 ' + COLLAPSE[0] + '–' + COLLAPSE[1] + ' ms', X(COLLAPSE[0]) - 10, hy + 18, { size: 17, weight: 700, color: C.bad, align: 'right', alpha: a8b });
        }
        // each delay's point and its figure, placed on the side of the curve that is empty:
        // above-left of 20 ms, right of 40 ms, below the steep rise for 60 ms
        const marks = [[DEL[0], a7b, C.gyro, -12, -34, 'right'], [DEL[1], a8a, C.warn, 12, -16, 'left'], [DEL[2], a8b, C.bad, 12, 22, 'left']];
        for (const [e, a, c, dx, dy, al] of marks) {
          if (a <= .004) continue;
          ctx.save(); ctx.globalAlpha = a; ctx.fillStyle = c; ctx.beginPath(); ctx.arc(X(e.ms), Y(e.hold), 6, 0, TAU); ctx.fill(); ctx.restore();
          text(e.ms + ' ms   ' + e.hold.toFixed(e.hold < 2 ? 2 : 1) + '°', X(e.ms) + dx, Y(e.hold) + dy, { font: F_ZH, size: 17, weight: 700, color: c, align: al, alpha: a });
        }
      }
    },
  });
})();
