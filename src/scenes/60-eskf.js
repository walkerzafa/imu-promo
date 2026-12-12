// ======================================================================== Ⅲ · estimation: the error-state Kalman filter
// The complementary filter finds an attitude. To estimate position, velocity and the
// biases together takes a Kalman filter, and the one inertial navigation uses is the
// error-state form (Sola, 2017): the IMU drives a nominal state, and the filter estimates
// the small error between it and the truth, which it folds back after every fix.
//
// Everything is RUN: eskfNoUp (no fix), eskfSlow (2 Hz), eskf (10 Hz), eskfFast (50 Hz),
// eskfAtt (with a visual attitude fix), integ (the bare integration), flight (the truth).
// The first five lines are the structure, drawn as a diagram; the rest is what it does.
//
// Layout of the diagram (screen px): a row of three boxes at y 380-520 - the IMU at
// x 150, the nominal state at x 590, the error state at x 1030, the injection at x 1470
// (300 wide each) - and the observation box under the error state at y 640-780.
(() => {
  const FL = RUN.flight, N = RUN.eskf.p.length, dt = RUN.eskf.dt, T = RUN.imu.T, D2R = Math.PI / 180;
  const TT = Array.from({ length: N }, (_, k) => k * dt);
  const F = RUN.figures;
  const pErr = { eskfNoUp: RUN.eskfNoUp.pErr, eskfSlow: RUN.eskfSlow.pErr, eskf: RUN.eskf.pErr, eskfFast: RUN.eskfFast.pErr };
  const bgN = RUN.eskf.bg.map(v => IMU.norm(v) / D2R), bgT = RUN.eskf.bgTruth.map(v => IMU.norm(v) / D2R);
  scene({
    key: 'eskf', mb: 1, bloom: .9,
    ch: ['Ⅲ', '估计', 'ESTIMATION'],
    sfx: [{ k: 4, off: .2, name: 'hit' }, { k: 6, off: .1, name: 'tick' }, { k: 7, off: .2, name: 'tick' }, { k: 7, off: 1.6, name: 'tick' }],
    draw(lt, d) {
      const u = clamp(lt / d);
      bg(lt, .75, [.16, .12, .32]);
      const aHz = sstep(cue(1) - .2, cue(1) + .7, lt);
      const aErr = sstep(cue(2) - .2, cue(2) + .7, lt);
      const aLin = sstep(cue(3) - .2, cue(3) + .7, lt);
      const aFix = sstep(cue(4) - .2, cue(4) + .7, lt);
      const aRes = sstep(cue(5) - .5, cue(5) + .9, lt);                    // the results
      const aBias = sstep(cue(8) - .2, cue(8) + .8, lt);
      const aT = 1 - sstep(cue(5) - .9, cue(5) - .2, lt);                  // the diagram leaves
      // the simulation plays from line 5 to line 8
      const tNow = eio(clamp((lt - cue(5) + .4) / (cue(8) - cue(5) - .2))) * T;
      const kNow = Math.min(N - 1, Math.round(tNow / dt));
      const which = lt < cue(6) - .1 ? 'eskfNoUp' : lt < cue(7) + 1.4 ? 'eskfSlow' : lt < cue(7) + 3.6 ? 'eskf' : 'eskfFast';

      // ================= the structure, for the first five lines: full width
      if (aT > .004) {
        const y0 = 380, h = 140, wb = 300, xs = [150, 590, 1030, 1470];
        // a lit board behind the diagram: the boxes and arrows alone are too thin to light
        // the frame, and a diagram on a lit surface reads as a panel, which it is
        const aB = sstep(cue(0) - .4, cue(0) + .8, lt) * aT;
        if (aB > .004) {
          ctx.save(); ctx.globalAlpha = aB; rr(110, 300, 1700, 560, 22); ctx.fillStyle = 'rgba(22,30,58,.82)'; ctx.fill();
          ctx.strokeStyle = 'rgba(133,149,171,.4)'; ctx.lineWidth = 1.2; ctx.stroke(); ctx.restore();
          text('THE ERROR-STATE KALMAN FILTER', 150, 340, { font: F_EN, size: 16, weight: 600, ls: 4, color: C.dim, align: 'left', alpha: aB });
        }
        const box = (x, y, zh, en, col, a, hot) => {
          if (a <= .004) return;
          ctx.save(); ctx.globalAlpha = a; rr(x, y, wb, h, 14); ctx.fillStyle = 'rgba(255,255,255,.06)'; ctx.fill();
          ctx.strokeStyle = col; ctx.lineWidth = hot ? 3 : 1.6; if (hot) { ctx.shadowColor = col; ctx.shadowBlur = 22; } ctx.stroke(); ctx.restore();
          text(zh, x + wb / 2, y + 54, { size: 30, weight: 700, color: C.ink, alpha: a });
          text(en, x + wb / 2, y + 100, { font: F_EN, size: 17, weight: 600, ls: 2, color: col, alpha: a * .95 });
        };
        const arrow = (x0, y0, x1, y1, col, a) => {
          if (a <= .004) return;
          ctx.save(); ctx.globalAlpha = a; ctx.strokeStyle = col; ctx.lineWidth = 2.4; ctx.lineCap = 'round';
          ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
          const an = Math.atan2(y1 - y0, x1 - x0);
          ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x1 - 13 * Math.cos(an - .42), y1 - 13 * Math.sin(an - .42)); ctx.lineTo(x1 - 13 * Math.cos(an + .42), y1 - 13 * Math.sin(an + .42)); ctx.closePath();
          ctx.fillStyle = col; ctx.fill(); ctx.restore();
        };
        box(xs[0], y0, '惯性测量单元', 'IMU  ·  200 Hz', C.gyro, aB, aHz > .5 && aHz < .99);
        box(xs[1], y0, '名义状态', 'p · v · R · b', C.est, aB * sstep(cue(1) - .1, cue(1) + .6, lt), aErr > .5 && aErr < .99);
        box(xs[2], y0, '误差状态 δx', 'δp δv δθ δb_g δb_a  ·  15 维', C.acc, aErr * aT, aErr > .5 && aLin < .99);
        box(xs[3], y0, '注回名义状态', 'x ← x ⊕ δx', C.estHi, aFix * aT, aFix > .5 && aFix < .99);
        const cy = y0 + h / 2;
        arrow(450, cy, 590, cy, C.gyro, aB * aT);
        text('推进', 520, cy - 26, { size: 18, weight: 600, color: C.gyro, alpha: aB * aT * aHz });
        arrow(890, cy, 1030, cy, C.acc, aErr * aT);
        arrow(1330, cy, 1470, cy, C.estHi, aFix * aT);
        text('增益 K', 1400, cy - 26, { size: 18, weight: 600, color: C.estHi, alpha: aFix * aT });
        // the observation: a box under the error state, its arrow up into the correction
        const yO = 660;
        box(xs[2], yO, '外部观测 z', 'POSITION FIX  ·  位置', C.truth, aFix * aT, aFix > .5 && aFix < .99);
        arrow(xs[2] + wb / 2, yO, xs[2] + wb / 2, y0 + h + 2, C.truth, aFix * aT);
        text('残差  z − p', xs[2] + wb / 2 + 20, yO - 56, { font: F_ZH, size: 18, weight: 600, color: C.truth, align: 'left', alpha: aFix * aT });
        // the feedback loop: the injection feeds the nominal state
        if (aFix > .004) {
          ctx.save(); ctx.globalAlpha = aFix * aT * .9; ctx.strokeStyle = C.estHi; ctx.lineWidth = 2.2; ctx.setLineDash([9, 9]);
          ctx.beginPath(); ctx.moveTo(xs[3] + wb / 2, y0 + h); ctx.lineTo(xs[3] + wb / 2, 800); ctx.lineTo(xs[1] + wb / 2, 800); ctx.lineTo(xs[1] + wb / 2, y0 + h + 2); ctx.stroke(); ctx.restore();
          text('每次修正后，误差归零', xs[2] + wb / 2, 824, { size: 18, weight: 600, color: C.estHi, alpha: aFix * aT });
        }
        // why it is linear, on line 3
        if (aLin > .004) text('误差小 → 可线性化', xs[1] + wb / 2, y0 - 34, { size: 24, weight: 700, color: C.warn, alpha: aLin * aT * (1 - aFix) });
      }

      // ================= what it does, from line 5: the world and the panel
      if (aRes > .004) {
        // ---- the world
        T3.orbit([0, 0, 1.2], 24, (-58 + 8 * u) * D2R, 34 * D2R, 34);
        ctx.save(); ctx.translate(-300, 20);
        T3.begin();
        VIZ.floor({ r: 8, pool: 1, alpha: aRes, step: 2, far: 50 });
        VIZ.trail(FL.p.map((p, i) => [p[0], p[1], p[2], FL.t[i]]), tNow, { color: C.truth, lw: 4.6, alpha: aRes, stride: 5, glow: true, noFog: true });
        // the bare integration, drawn only while it is inside the frame's reach: past that
        // its label says how far, instead of the camera following it
        const reach = 11;
        VIZ.trail(RUN.integ.p.map((p, k) => [p[0], p[1], Math.max(.05, p[2]), k * dt]), tNow, { color: C.bad, lw: 3.2, alpha: aRes * .9, stride: 5, noFog: true, glow: 'rgba(255,92,108,.4)' });
        VIZ.trail(RUN.eskf.p.map((p, k) => [p[0], p[1], p[2], k * dt]), tNow, { color: C.est, lw: 3.4, alpha: aRes, stride: 5, noFog: true });
        const kp = Math.min(FL.p.length - 1, kNow * 2);
        VIZ.drone(FL.p[kp], FL.R[kp], 1, { alpha: aRes, glow: true, color: C.truth, body: C.truth });
        const zs = [];
        for (let k = 0; k <= kNow; k++) if (RUN.eskf.update[k]) zs.push(RUN.eskf.z[k].slice());
        if (zs.length) T3.dots(zs, { stroke: C.truthHi, size: .09, alpha: aRes * .8, noFog: true });
        T3.end();
        // the integrator's mark: where it leaves the frame, clamped to the edge of the world
        T3.begin();
        const pi = RUN.integ.p[kNow], dr = IMU.norm(pi), eI = pErr.eskfNoUp[kNow];
        const qc = T3.proj(pi);
        if (qc[2] > .5 && dr > 6) {
          // clamp the mark to a ring around the truth, along the direction the integrator went
          const dir = [pi[0] / dr, pi[1] / dr, .1];
          const pm = T3.add([0, 0, 1.2], T3.scl(dir, reach));
          T3.line([T3.add([0, 0, 1.2], T3.scl(dir, reach * .55)), pm], { stroke: C.bad, lw: 2, alpha: aRes * .7, noFog: true });
          T3.voxel(pm, .22, { fill: 'rgba(255,92,108,.5)', stroke: C.bad, lw: 1.3, alpha: aRes, noFog: true });
          T3.label('纯积分  ' + (eI < 10 ? eI.toFixed(1) : eI.toFixed(0)) + ' m', pm, { dx: 0, dy: 40, color: C.bad, size: 20, weight: 700, alpha: aRes, noFog: true, font: F_ZH, tick: false });
        } else if (dr > .5) T3.voxel([pi[0], pi[1], Math.max(.08, pi[2])], .16, { fill: 'rgba(255,92,108,.5)', stroke: C.bad, lw: 1.3, alpha: aRes, noFog: true });
        T3.end(); T3.drawLabels();
        ctx.restore();
        VIZ.legend(150, 858, [['真值', C.truth], ['卡尔曼滤波', C.est], ['纯积分', C.bad], ['位置观测', C.truthHi]], { alpha: aRes, size: 19, gap: 30 });

        // ---- the panel: the error against time, on a log scale
        const hx = 1368, hw = 478, wx = hx + 20, ww = hw - 40, yP = 150, hP = 270;
        panel(hx, yP, hw, hP, { alpha: aRes, title: 'POSITION ERROR  ·  位置误差（对数）' });
        const L = arr => arr.map(v => Math.log10(Math.max(.01, v)));
        const s = [['eskfNoUp', C.dim, 2], ['eskfSlow', C.warn, 2], ['eskf', C.est, 2.4], ['eskfFast', C.estHi, 2.4]];
        const on = { eskfNoUp: 1, eskfSlow: sstep(cue(6) - .3, cue(6) + .5, lt), eskf: sstep(cue(7) - .2, cue(7) + .5, lt), eskfFast: sstep(cue(7) + 1.3, cue(7) + 1.9, lt) };
        const yW = yP + 44, hW = hP - 86;
        VIZ.wave(wx, yW, ww, hW, s.map(([k, col, lw]) => ({ t: TT, v: L(pErr[k]), color: col, lw, to: tNow, alpha: on[k], glow: k === which ? 'rgba(180,140,255,.5)' : null })),
          { T, vmin: -2, vmax: 2, alpha: aRes, cursor: tNow, pad: 34 });
        for (const [v, lab] of [[-2, '1 cm'], [-1, '10 cm'], [0, '1 m'], [1, '10 m'], [2, '100 m']]) {
          const y = yW + hW - 12 - (v + 2) / 4 * (hW - 24);
          text(lab, wx + ww - 2, y, { font: F_MONO, size: 13, color: C.dim, align: 'right', alpha: aRes * .9 });
        }
        text('秒', wx + ww - 2, yW + hW + 14, { font: F_ZH, size: 14, color: C.dim, align: 'right', alpha: aRes });
        // the four runs, as bars that come in on their lines
        const names = [['eskfNoUp', '没有观测', C.dim, 1], ['eskfSlow', '每秒 2 次', C.warn, sstep(cue(6) - .2, cue(6) + .5, lt)], ['eskf', '每秒 10 次', C.est, sstep(cue(7) - .1, cue(7) + .5, lt)], ['eskfFast', '每秒 50 次', C.estHi, sstep(cue(7) + 1.4, cue(7) + 1.9, lt)]];
        const yB = yP + hP + 16, hB = 286;
        panel(hx, yB, hw, hB, { alpha: aRes, title: '4–22 秒平均位置误差' });
        names.forEach(([k, lab, col, a], i) => {
          if (a <= .004) return;
          const y = yB + 56 + i * 46, v = F.filter[k === 'eskfNoUp' ? 'none' : k === 'eskfSlow' ? 'pos2' : k === 'eskf' ? 'pos10' : 'pos50'];
          const frac = (Math.log10(Math.max(.01, v)) + 2) / 4;
          text(lab, wx + 4, y, { size: 18, weight: 600, color: col, align: 'left', alpha: a * aRes });
          ctx.save(); ctx.globalAlpha = a * aRes * .25; ctx.fillStyle = C.dim; rr(wx + 136, y - 9, ww - 276, 18, 9); ctx.fill(); ctx.restore();
          ctx.save(); ctx.globalAlpha = a * aRes; ctx.fillStyle = col; rr(wx + 136, y - 9, Math.max(8, (ww - 276) * frac), 18, 9); ctx.fill(); ctx.restore();
          text(v < 1 ? v.toFixed(3) : v.toFixed(1), wx + ww - 4, y, { font: F_MONO, size: 19, weight: 600, color: C.ink, align: 'right', alpha: a * aRes });
        });
        text('m', wx + ww + 14, yB + 56, { font: F_MONO, size: 14, color: C.dim, align: 'left', alpha: aRes });
        // the bias it was never told, on line 8
        if (aBias > .004) {
          const yG = yB + hB - 34;
          text('陀螺零偏  ·  从未告诉滤波器', wx + 4, yG, { size: 15, weight: 600, color: C.dim, align: 'left', alpha: aBias });
          text('估计 ' + bgN[kNow].toFixed(2) + ' °/s', wx + 250, yG, { font: F_ZH, size: 15, weight: 700, color: C.estHi, align: 'left', alpha: aBias });
          text('真值 ' + bgT[kNow].toFixed(2) + ' °/s', wx + 372, yG, { font: F_ZH, size: 15, weight: 700, color: C.truth, align: 'left', alpha: aBias });
        }
      }
    },
  });
})();
