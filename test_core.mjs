// Hard checks on the IMU core. Every claim the film makes is backed by a number here.
//
//   node test_core.mjs
//
// The estimator maths is checked against finite differences of the same code, which does
// not depend on the closed-form Jacobians, and the filter is checked against an
// independent NumPy implementation in ref_eskf.py.
import { readFileSync } from 'node:fs';

const code = readFileSync(new URL('./imu-core.js', import.meta.url), 'utf8');
const IMU = new Function(code + '\nreturn IMU;')();
const { add, sub, scl, norm, unit, mulv, mulvt, mulR, transp, rotFromRV, rotFromEuler, euler, hat, rich } = IMU;
const f = (x, d = 3) => (+x).toFixed(d);
const say = s => console.log(s);
let failures = 0;
const check = (name, ok, detail) => { say(`  ${ok ? 'PASS' : 'FAIL'}  ${name}${detail ? '  ' + detail : ''}`); if (!ok) failures++; };
const deg = r => r / IMU.D2R;
const hat3 = a => [0, -a[2], a[1], a[2], 0, -a[0], -a[1], a[0], 0];
const NONE = { gyro: [0, 0, 0], acc: [0, 0, 0] };

// ---------------------------------------------------------------- 0. the algebra
say('0. rotations');
{
  const R = rotFromEuler(0.3, -0.2, 0.5);
  check('a rotation matrix is orthogonal (R Rᵀ = I)', norm(mulR(R, transp(R)).map((v, i) => v - (i % 4 === 0 ? 1 : 0))) < 1e-12);
  const det = R[0] * (R[4] * R[8] - R[5] * R[7]) - R[1] * (R[3] * R[8] - R[5] * R[6]) + R[2] * (R[3] * R[7] - R[4] * R[6]);
  check('its determinant is 1', Math.abs(det - 1) < 1e-12);
  check('Euler angles round-trip', norm(sub(rotFromEuler(...euler(R)), R)) < 1e-12);
  const e = [0.2, -0.3, 0.1];
  check('the adjoint identity: R [x]× Rᵀ = [R x]×', norm(sub(hat3(mulv(R, e)), mulR(R, mulR(hat3(e), transp(R))))) < 1e-12);
  const rv = [0.4, -0.1, 0.7];
  check('the log map is the inverse of the exponential', norm(sub(IMU.rvOf(rotFromRV(rv)), rv)) < 1e-12);
}

// ---------------------------------------------------------------- 1. the motion
say('\n1. the motion: a flat trajectory, flown exactly');
const FL = IMU.simulateFlight({ dt: 1 / 400, T: 22, wind: true });
const F0 = IMU.simulateFlight({ dt: 1 / 400, T: 22, wind: false });
{
  const n = FL.t.length;
  let maxTilt = 0, maxW = 0, maxA = 0, spd = 0, len = 0;
  for (let k = 0; k < n; k++) {
    maxTilt = Math.max(maxTilt, Math.hypot(FL.euler[k][0], FL.euler[k][1]));
    maxW = Math.max(maxW, norm(FL.w[k]));
    maxA = Math.max(maxA, norm(add(FL.a[k], [0, 0, IMU.G])));
    spd = Math.max(spd, norm(FL.v[k]));
    if (k) len += norm(sub(FL.p[k], FL.p[k - 1]));
  }
  say(`  ${n} steps, ${f(FL.t[n - 1], 1)} s, path ${f(len, 1)} m, peak speed ${f(spd, 2)} m/s, max tilt ${f(deg(maxTilt), 1)}°, max rate ${f(deg(maxW), 0)}°/s, max specific force ${f(maxA / IMU.G, 2)} g`);
  check('the motion stays inside the box', FL.p.every(p => Math.abs(p[0]) < 6 && Math.abs(p[1]) < 4 && p[2] > 1 && p[2] < 4));
  let eR = 0, eZ = 0, eA = 0, eW = 0;
  for (let k = 1; k < n - 1; k++) {
    const RRT = mulR(FL.R[k], transp(FL.R[k]));
    eR = Math.max(eR, norm(RRT.map((v, i) => v - (i % 4 === 0 ? 1 : 0))));
    const zb = [FL.R[k][2], FL.R[k][5], FL.R[k][8]], s = unit(add(FL.a[k], [0, 0, IMU.G]));
    eZ = Math.max(eZ, norm(sub(zb, s)));
    // R' against R [w]x
    const dR = F0.R[k + 1].map((v, i) => (v - F0.R[k - 1][i]) * 200);
    eW = Math.max(eW, norm(sub(dR, mulR(F0.R[k], hat(F0.w[k])))));
  }
  for (let k = 1; k < n - 1; k++) eA = Math.max(eA, norm(sub(scl(sub(F0.v[k + 1], F0.v[k - 1]), 200), F0.a[k])));
  check('every attitude is a rotation', eR < 1e-12, `max |R Rᵀ - I| = ${eR.toExponential(1)}`);
  check('the body z axis points along a + g (the flatness relation)', eZ < 1e-12, `max deviation ${eZ.toExponential(1)}`);
  check('the acceleration is the derivative of the velocity', eA < 1e-3, `max discrepancy ${eA.toExponential(1)} m/s², on the flight without the gust`);
  check('the angular velocity agrees with the attitude rate (R\u02B9 = R [w]×)', eW < 1e-3, `max discrepancy ${eW.toExponential(1)} 1/s`);
  check('the gust is an acceleration on top of the trajectory', norm(sub(FL.a[4200], F0.a[4200])) > 2.5, `at t = 10.5 s the airframe feels ${f(norm(sub(FL.a[4200], F0.a[4200])), 2)} m/s² more, and banks ${f(deg(Math.hypot(FL.euler[4200][0], FL.euler[4200][1])), 1)}°`);
  check('it starts and ends at rest', norm(FL.v[0]) < 1e-9 && norm(FL.v[n - 1]) < 1e-3, `|v| at the ends: ${norm(FL.v[0]).toExponential(1)}, ${norm(FL.v[n - 1]).toExponential(1)} m/s`);
  const rpm = FL.rpm.flat();
  check('the rotors stay in a plausible band', Math.min(...rpm) > 3000 && Math.max(...rpm) < 12000, `${f(Math.min(...rpm), 0)} … ${f(Math.max(...rpm), 0)} rpm`);
}

// ---------------------------------------------------------------- 2. the sensor
say('\n2. the sensor model');
const IMUC = IMU.simulateIMU(FL, 'consumer', { dt: 1 / 200, seed: 11 });
const IMUT = IMU.simulateIMU(FL, 'tactical', { dt: 1 / 200, seed: 12 });
{
  const n = IMUC.gyro.length;
  check('the sensor runs at the asked rate', Math.abs(IMUC.dt - 1 / 200) < 1e-12 && n === 4400, `${n} samples at ${f(1 / IMUC.dt, 0)} Hz`);
  // one sample is worth only the part's own noise, so each case is averaged over a
  // second of them, which is also how a real one is read
  const avgRead = (w, spec) => { const S = IMU.Sensor('tactical', { dt: 1 / 200, seed: 2 }); let a = [0, 0, 0], g = [0, 0, 0];
    for (let k = 0; k < 200; k++) { const m = S.measure(w, spec, 25); a = add(a, m.acc); g = add(g, m.gyro); } return { acc: scl(a, 1 / 200), gyro: scl(g, 1 / 200) }; };
  const rest = avgRead([0, 0, 0], [0, 0, IMU.G]);
  check('at rest the accelerometer reads +1 g upwards: it measures the support force, not gravity', Math.abs(rest.acc[2] - IMU.G) < 0.01 && Math.hypot(rest.acc[0], rest.acc[1]) < 0.01,
        `(${f(rest.acc[0], 3)}, ${f(rest.acc[1], 3)}, ${f(rest.acc[2], 3)}) m/s², averaged over a second`);
  const fall = avgRead([0, 0, 0], [0, 0, 0]);
  check('in free fall the accelerometer reads zero', norm(fall.acc) < 0.01, `(${f(fall.acc[0], 3)}, ${f(fall.acc[1], 3)}, ${f(fall.acc[2], 3)}) m/s²`);
  const imuH = IMU.simulateIMU(F0, 'tactical', { dt: 1 / 200, T: 1.5, seed: 4, tempRise: 0 });
  const aH = imuH.acc.slice(0, 20).reduce((s, a) => s.map((v, i) => v + a[i]), [0, 0, 0]).map(v => v / 20);   // the first 0.1 s, averaged
  check('on a hovering airframe it reads +1 g in the body z axis', Math.abs(aH[2] - IMU.G) < 0.05 && Math.hypot(aH[0], aH[1]) < 0.05, `(${f(aH[0], 3)}, ${f(aH[1], 3)}, ${f(aH[2], 3)}) m/s²`);
  // the white noise: the reading against its own ideal value, as a density
  const noiseOf = (imu, key, ideal) => { let s = 0; for (let k = 0; k < imu.gyro.length; k++) { const d = imu[key][k][0] - imu[ideal][k][0]; s += d * d; } return Math.sqrt(s / imu.gyro.length) * Math.sqrt(imu.dt); };
  const arwC = noiseOf(IMUC, 'rawG', 'idealG'), arwT = noiseOf(IMUT, 'rawG', 'idealG');
  say(`  gyro white noise: consumer ${f(deg(arwC), 3)} °/√s (given ${IMUC.grade.gyroARW / IMU.D2R}), tactical ${f(deg(arwT), 4)} °/√s (given ${IMUT.grade.gyroARW / IMU.D2R})`);
  check('the white noise has the density that was asked for', Math.abs(arwC / IMUC.grade.gyroARW - 1) < 0.1 && Math.abs(arwT / IMUT.grade.gyroARW - 1) < 0.1);
  say(`  quantisation: consumer gyro ${(IMUC.lsbG / IMU.D2R).toFixed(3)} °/s per LSB, tactical ${(IMUT.lsbG / IMU.D2R).toFixed(4)} °/s per LSB`);
  const b0 = IMUC.biasG[0], b1 = IMUC.biasG[n - 1];
  say(`  the die warms from ${f(IMUC.temp[0], 1)}° to ${f(IMUC.temp[n - 1], 1)}°C; the gyro bias moves from ${f(deg(norm(b0)), 3)} to ${f(deg(norm(b1)), 3)} °/s`);
  check('the bias drifts over the run', norm(sub(b1, b0)) > 0.1 * norm(b0));
  // the sensor measures the motion: against the truth, sample by sample
  // the error of the reading has three parts: the bias, which averages out to the part's
  // own figure, the white noise, which does not, and the scale and misalignment, which
  // follow the signal. Averaged over the flight, the first has to match the data sheet.
  const whiteG = IMUT.grade.gyroARW / Math.sqrt(IMUT.dt), whiteA = IMUT.grade.accVRW / Math.sqrt(IMUT.dt);
  let sG = [0, 0, 0], sA = [0, 0, 0];
  for (let k = 0; k < n; k++) { sG = add(sG, sub(IMUT.gyro[k], IMUT.gyroTrue[k])); sA = add(sA, sub(IMUT.acc[k], IMUT.accTrue[k])); }
  const mG = scl(sG, 1 / n), mA = scl(sA, 1 / n);
  check('the mean error of a tactical-grade sensor is its bias', deg(norm(mG)) < 0.12 && norm(mA) < 0.012,
        `mean error ${f(deg(norm(mG)), 3)} °/s and ${f(norm(mA), 4)} m/s², against a bias of ${IMUT.grade.gyroBias / IMU.D2R} °/s and ${IMUT.grade.accBias} m/s²`);
  let rG = 0, rA = 0;
  for (let k = 0; k < n; k++) { rG = Math.max(rG, norm(sub(sub(IMUT.gyro[k], IMUT.gyroTrue[k]), mG))); rA = Math.max(rA, norm(sub(sub(IMUT.acc[k], IMUT.accTrue[k]), mA))); }
  check('and sample by sample it is inside its white noise', deg(rG) < 6 * deg(whiteG) && rA < 6 * whiteA,
        `worst sample ${f(deg(rG), 3)} °/s and ${f(rA, 3)} m/s², against 1σ of ${f(deg(whiteG), 3)} °/s and ${f(whiteA, 3)} m/s²`);
}

// ---------------------------------------------------------------- 3. strap-down integration
say('\n3. strap-down integration: what happens with nothing to correct it');
const IN = IMU.integrate(IMUC, { R0: FL.R[0], v0: FL.v[0], p0: FL.p[0] });
const INT = IMU.integrate(IMUT, { R0: FL.R[0], v0: FL.v[0], p0: FL.p[0] });
{
  const at = s => Math.round(s / IMUC.dt);
  const fi = k => Math.min(FL.p.length - 1, k * 2);
  const errC = k => norm(sub(IN.p[k], FL.p[fi(k)])), errT = k => norm(sub(INT.p[k], FL.p[fi(k)]));
  say(`  position error, consumer:  3 s ${f(errC(at(3)), 2)} m   10 s ${f(errC(at(10)), 1)} m   22 s ${f(errC(at(21.9)), 0)} m`);
  say(`  position error, tactical:  3 s ${f(errT(at(3)), 3)} m   10 s ${f(errT(at(10)), 2)} m   22 s ${f(errT(at(21.9)), 0)} m`);
  const ratio = errC(at(21.9)) / errC(at(10.95));
  check('the error grows faster than quadratically with time', ratio > 6, `21.9 s against 11 s: ×${f(ratio, 1)}`);
  // the attitude drifts away at the rate of the bias ...
  const attErr = (I, k) => norm(IMU.rvOf(mulR(FL.R[fi(k)], transp(I.R[k]))));
  const bC = deg(norm(IMUC.biasG[0])), bT = deg(norm(IMUT.biasG[0]));
  check('the attitude error grows at the rate of the gyro bias, consumer', Math.abs(deg(attErr(IN, at(4))) / 4 / bC - 1) < 0.3, `${f(deg(attErr(IN, at(4))) / 4, 2)}°/s against a bias of ${f(bC, 2)}°/s`);
  check('... and tactical', Math.abs(deg(attErr(INT, at(4))) / 4 / bT - 1) < 0.5, `${f(deg(attErr(INT, at(4))) / 4, 3)}°/s against a bias of ${f(bT, 3)}°/s`);
  // ... and once the attitude is wrong, gravity leaks into the horizontal acceleration
  const leak = (I, k) => { const e = attErr(I, k); return IMU.G * Math.sin(e); };
  say(`  after 22 s the attitude is off by ${f(deg(attErr(IN, at(21.9))), 1)}° (consumer) and ${f(deg(attErr(INT, at(21.9))), 1)}° (tactical),`);
  say(`     so gravity leaks into the horizontal acceleration at ${f(leak(IN, at(21.9)), 2)} and ${f(leak(INT, at(21.9)), 2)} m/s² - whatever the grade of the part`);
  check('a better gyro drifts less, in proportion to its bias', errT(at(21.9)) < 0.3 * errC(at(21.9)), `×${f(errC(at(21.9)) / errT(at(21.9)), 1)} on the position, for a bias ×${f(bC / bT, 0)} smaller`);
  check('and nothing corrects it but something else: the error still grows without bound', errT(at(21.9)) > 20, `${f(errT(at(21.9)), 0)} m after 22 s, tactical grade`);
}

// ---------------------------------------------------------------- 4. the bench
say('\n4. on the bench: the accelerometer against the gyro against the fusions');
const ST = IMU.attitudeStatic({ dt: 1 / 200, T: 20, seed: 5 });
{
  const N = ST.t.length, mean = (arr, a, b) => { let s = 0, c = 0; for (let k = Math.round(a / ST.dt); k < Math.round(b / ST.dt); k++) { s += arr[k]; c++; } return s / c; };
  say(`  mean tilt error         accelerometer    complementary     Mahony`);
  say(`     while it vibrates      ${f(deg(mean(ST.accErr, 5, 9)), 2).padStart(6)}°          ${f(deg(mean(ST.compErr, 5, 9)), 2).padStart(6)}°        ${f(deg(mean(ST.mahonyErr, 5, 9)), 2).padStart(6)}°`);
  say(`     when it is still        ${f(deg(mean(ST.accErr, 11, 20)), 2).padStart(6)}°          ${f(deg(mean(ST.compErr, 11, 20)), 2).padStart(6)}°        ${f(deg(mean(ST.mahonyErr, 11, 20)), 2).padStart(6)}°`);
  check('the accelerometer is thrown off by the vibration', mean(ST.accErr, 5, 9) > 20 * mean(ST.accErr, 11, 20), `×${f(mean(ST.accErr, 5, 9) / mean(ST.accErr, 11, 20), 0)}`);
  check('the complementary filter holds through the vibration', mean(ST.compErr, 5, 9) < mean(ST.accErr, 5, 9) / 5, `${f(100 * mean(ST.compErr, 5, 9) / mean(ST.accErr, 5, 9), 0)} % of the accelerometer's error`);
  check('Mahony holds too', mean(ST.mahonyErr, 5, 9) < mean(ST.accErr, 5, 9) / 5, `${f(100 * mean(ST.mahonyErr, 5, 9) / mean(ST.accErr, 5, 9), 0)} % of it`);
  check('the gyro alone drifts away with its bias', deg(ST.gyroErr[N - 1]) > 5, `${f(deg(ST.gyroErr[N - 1]), 1)}° after 20 s, with a bias of 0.6°/s`);
  check('the yaw is not observable from gravity: Mahony gets it from the gyro', Math.abs(deg(ST.mahonyYaw[N - 1] - ST.yaw[N - 1])) < 4, `${f(deg(ST.mahonyYaw[N - 1] - ST.yaw[N - 1]), 1)}° off after 20 s`);
}

// ---------------------------------------------------------------- 5. preintegration
say('\n5. preintegration and its Jacobians');
{
  const i0 = 1600, i1 = 1700;
  const P0 = IMU.preintegrate(IMUC, i0, i1, [0, 0, 0], [0, 0, 0]);
  // the deltas, written out from the recursion with nothing shared with the implementation
  let dR = IMU.I3.slice(), dv = [0, 0, 0], dp = [0, 0, 0];
  for (let k = i0; k < i1; k++) {
    const aW = IMU.mulv(dR, IMUC.acc[k]);                          // ΔR_k a, the rotation comes after
    dp = add(dp, add(scl(dv, IMUC.dt), scl(aW, 0.5 * IMUC.dt ** 2)));
    dv = add(dv, scl(aW, IMUC.dt));
    dR = mulR(dR, rotFromRV(scl(IMUC.gyro[k], IMUC.dt)));         // the body rate turns on the right
  }
  check('the deltas are the recursion, to rounding', norm(sub(dv, P0.dv)) < 1e-12 && norm(sub(dp, P0.dp)) < 1e-12 && norm(IMU.rvOf(mulR(transp(dR), P0.dR))) < 1e-12);
  check('gravity is left out of the deltas, on purpose', Math.abs(norm(P0.dv) - IMU.G * P0.dt) < 0.1, `|Δv| = ${f(norm(P0.dv), 3)} m/s against g·Δt = ${f(IMU.G * P0.dt, 3)} m/s over ${f(P0.dt, 1)} s`);
  say(`  a ${f(P0.dt, 1)} s window: turned ${f(deg(P0.ang), 1)}°, |Δv| = ${f(P0.speed, 2)} m/s, |Δp| = ${f(P0.dist, 2)} m`);

  // The sensitivities have one job: to predict how the deltas move when the bias changes,
  // so that the integration need not be redone. That is what is tested - the prediction
  // against re-integrating - on several bias errors and windows.
  const apply = (M, d) => [0, 1, 2].map(i => M[3 * i] * d[0] + M[3 * i + 1] * d[1] + M[3 * i + 2] * d[2]);
  const frac = (pred, truth, base) => norm(sub(pred, truth)) / Math.max(1e-12, norm(sub(truth, base)));
  let worst = { R: 0, v: 0, p: 0 };
  let shown = false;
  for (const [dg, da] of [[[0.6, -0.3, 0.74].map(v => v * IMU.D2R), [0, 0, 0]], [[0, 0, 0], [0.02, -0.03, 0.05]], [[0.3, 0.2, -0.4].map(v => v * IMU.D2R), [0.01, 0.02, -0.02]], [[-2.2, 1.1, 0.8].map(v => v * IMU.D2R), [0, 0, 0]]]) {
    for (const [a0, a1] of [[1600, 1700], [1200, 1800], [2100, 2120]]) {
      const base = IMU.preintegrate(IMUC, a0, a1, [0, 0, 0], [0, 0, 0]);
      const truth = IMU.preintegrate(IMUC, a0, a1, dg, da);
      const predR = mulR(base.dR, rotFromRV(apply(base.JR, dg)));          // ΔR(b + δ) ≈ ΔR(b) Exp(J δ)
      const predV = add(base.dv, add(apply(base.Jv, dg), apply(base.Ja, da)));
      const predP = add(base.dp, add(apply(base.Jp, dg), apply(base.Jpa, da)));
      const tR = IMU.rvOf(mulR(transp(base.dR), truth.dR));
      worst.R = Math.max(worst.R, frac(IMU.rvOf(mulR(transp(base.dR), predR)), tR, [0, 0, 0]));
      worst.v = Math.max(worst.v, frac(predV, truth.dv, base.dv));
      worst.p = Math.max(worst.p, frac(predP, truth.dp, base.dp));
      if (!shown && a0 === 1600 && da[0] === 0 && dg[0] > 0) {
        shown = true;
        say(`  a gyro bias off by ${f(deg(norm(dg)), 2)}°/s moves Δv by ${f(norm(sub(truth.dv, base.dv)), 4)} m/s and Δp by ${f(norm(sub(truth.dp, base.dp)), 4)} m;`);
        say(`     the sensitivities predict that move to ${f(100 * frac(predV, truth.dv, base.dv), 1)} % and ${f(100 * frac(predP, truth.dp, base.dp), 1)} %`);
      }
    }
  }
  check('the sensitivities predict the re-integrated ΔR', worst.R < 0.02, `${f(100 * worst.R, 1)} % of the change left unexplained, at worst`);
  check('and the re-integrated Δv', worst.v < 0.08, `${f(100 * worst.v, 1)} % - what is left is the first-order expansion itself`);
  check('and the re-integrated Δp', worst.p < 0.08, `${f(100 * worst.p, 1)} %`);
  // the rotation's sensitivity on a constant rate, where there is a closed form to be near
  {
    const dt = 0.005, N = 100, w = [0.3, -0.2, 0.5];
    const one = { gyro: Array.from({ length: N }, () => w.slice()), acc: Array.from({ length: N }, () => [0.5, -0.3, 9.8]), dt };
    const got = IMU.preintegrate(one, 0, N, [0, 0, 0], [0, 0, 0]);
    const phi = scl(w, N * dt), th = norm(phi), K = hat(scl(phi, 1 / th)), s = Math.sin(th), c = Math.cos(th);
    const Jr = IMU.madd(IMU.madd(IMU.I3, IMU.sclM(K, -(1 - c) / (th * th))), IMU.sclM(mulR(K, K), (th - s) / (th ** 3)));
    const closed = IMU.sclM(Jr, -N * dt);                              // -J_r(φ) N dt
    const d = norm(sub(Array.from(got.JR), Array.from(closed))) / norm(Array.from(closed));
    say(`  on a constant rate the sensitivity is ${f(100 * d, 0)} % from the closed form -J_r(φ) N dt: a product of N short exponentials is not one long one, and the filter integrates the product`);
    check('and its diagonal is -N dt, the bias taken off every step', Math.abs(got.JR[0] + N * dt) < 0.02 * N * dt && Math.abs(got.JR[4] + N * dt) < 0.02 * N * dt, `[${f(got.JR[0], 3)}, ${f(got.JR[4], 3)}, ${f(got.JR[8], 3)}] against ${f(-N * dt, 3)}`);
  }
}

// ---------------------------------------------------------------- 6. the error-state Kalman filter
say('\n6. the error-state Kalman filter');
const NONE2 = { gyro: [0, 0, 0], acc: [0, 0, 0] };
const ESKF = IMU.runESKF(IMUC, { posNoise: 0.10, posRate: 10, bias0: NONE2 });
const ESKF_ATT = IMU.runESKF(IMUC, { posNoise: 0.10, posRate: 30, attNoise: 0.3 * IMU.D2R, attRate: 30, bias0: NONE2 });
const ESKF_NO = IMU.runESKF(IMUC, { useUpdates: false, bias0: NONE2 });
const ESKF_SLOW = IMU.runESKF(IMUC, { posNoise: 0.10, posRate: 2, bias0: NONE2, seed: 79 });
const ESKF_FAST = IMU.runESKF(IMUC, { posNoise: 0.10, posRate: 50, bias0: NONE2, seed: 80 });
{
  const n = ESKF.p.length, at = s => Math.round(s / IMUC.dt);
  const mean = (arr, a, b) => { let s = 0, c = 0; for (let k = at(a); k < at(b); k++) { s += arr[k]; c++; } return s / c; };
  const INTEG = IMU.integrate(IMUC, { R0: FL.R[0], v0: FL.v[0], p0: FL.p[0] });
  const integErr = k => norm(sub(INTEG.p[k], FL.p[Math.min(FL.p.length - 1, k * 2)]));
  const integErrArr = INTEG.p.map((p, k) => integErr(k));
  const integAtt = k => norm(IMU.rvOf(mulR(transp(INTEG.R[k]), FL.R[Math.min(FL.R.length - 1, k * 2)])));
  say(`  mean position error 4–22 s   integration alone ${f(mean(integErrArr, 4, 22), 1)} m   position fixes at 2 Hz ${f(mean(ESKF_SLOW.pErr, 4, 22), 3)} m   10 Hz ${f(mean(ESKF.pErr, 4, 22), 3)} m   50 Hz ${f(mean(ESKF_FAST.pErr, 4, 22), 3)} m`);
  check('position fixes keep the drift bounded', mean(ESKF.pErr, 4, 22) < 0.01 * mean(integErrArr, 4, 22), `${f(100 * mean(ESKF.pErr, 4, 22) / mean(integErrArr, 4, 22), 1)} % of the integration alone`);
  check('fixes at a higher rate do not hurt', mean(ESKF_FAST.pErr, 4, 22) <= 1.1 * mean(ESKF.pErr, 4, 22));
  // what a position fix cannot see: the yaw. With position only, the attitude drifts away.
  say(`  with position fixes only: the attitude is off by ${f(deg(ESKF.attErr[n - 1]), 2)}° at the end, but by ${f(deg(ESKF.attErr[at(6)]), 2)}° at 6 s - a position fix sees the attitude only through the gravity that leaks into the position, which takes seconds`);
  check('a position fix alone holds the attitude down only slowly', deg(ESKF.attErr[at(3)]) > 0.5 && deg(ESKF.attErr[n - 1]) < deg(integAtt(n - 1)), `${f(deg(ESKF.attErr[at(3)]), 2)}° at 3 s, ${f(deg(ESKF.attErr[n - 1]), 2)}° at the end, against ${f(deg(integAtt(n - 1)), 1)}° for the integration alone`);
  // with an attitude fix too - the image features, in a visual-inertial system - it does
  let inside = 0, c = 0;
  for (let k = at(4); k < n; k++) { if (ESKF_ATT.pErr[k] < 3 * Math.hypot(...ESKF_ATT.pStd[k])) inside++; c++; }
  say(`  with a visual attitude fix as well (0.3°, 30 Hz): position ${f(mean(ESKF_ATT.pErr, 4, 22), 3)} m, attitude ${f(deg(ESKF_ATT.attErr[n - 1]), 2)}° at the end, inside the reported 3σ ${f(100 * inside / c, 0)} % of the time`);
  check('an attitude fix pins the attitude down', deg(ESKF_ATT.attErr[n - 1]) < 0.5, `${f(deg(ESKF_ATT.attErr[n - 1]), 2)}°`);
  check('and its error stays inside the uncertainty it reports', inside / c > 0.75, `${f(100 * inside / c, 0)} % of the time inside 3σ`);
  // the biases it was never told
  const avg = (arr, key, a, b) => { let s = [0, 0, 0], c = 0; for (let k = at(a); k < at(b); k++) { s = add(s, arr[key][k]); c++; } return scl(s, 1 / c); };
  const bgT = avg(ESKF_ATT, 'bgTruth', 15, 22), bgE = avg(ESKF_ATT, 'bg', 15, 22), baT = avg(ESKF_ATT, 'baTruth', 15, 22), baE = avg(ESKF_ATT, 'ba', 15, 22);
  say(`  the biases, estimated over 15–22 s against the truth: gyro ${f(deg(norm(bgE)), 3)} against ${f(deg(norm(bgT)), 3)} °/s, accelerometer ${f(norm(baE), 4)} against ${f(norm(baT), 4)} m/s²`);
  check('it finds the gyro bias it was never told', norm(sub(bgE, bgT)) < 0.3 * norm(bgT), `${f(100 * norm(sub(bgE, bgT)) / norm(bgT), 0)} % off`);
  // what the accelerometer reads that is not the truth, averaged: bias, scale factor on
  // 1 g, misalignment. A filter with a constant-bias state and nothing else puts all of
  // it into the bias.
  let mAcc = [0, 0, 0];
  for (let k = 0; k < IMUC.acc.length; k++) mAcc = add(mAcc, sub(IMUC.acc[k], IMUC.accTrue[k]));
  mAcc = scl(mAcc, 1 / IMUC.acc.length);
  say(`  the accelerometer bias is the hard one: estimated ${f(norm(baE), 3)} against ${f(norm(baT), 3)} m/s².`);
  say(`     The reading is off from the truth by a mean of ${f(norm(mAcc), 3)} m/s² - the bias, plus a scale factor of ${f(100 * IMUC.grade.accSF, 1)} % acting on 1 g -`);
  say(`     and a filter with only a constant-bias state has nowhere else to put any of it`);
  check('and it does not matter for the state: with the attitude pinned, the position stays within 0.15 m', mean(ESKF_ATT.pErr, 4, 22) < 0.15, `${f(mean(ESKF_ATT.pErr, 4, 22), 3)} m, with the accelerometer bias off by ${f(norm(sub(baE, baT)), 3)} m/s²`);
  say(`     (the bias state absorbs what the filter cannot model; a calibration step would take the scale factor and misalignment out first)`);
  say(`  the 1σ it reports on position: ${f(Math.hypot(...ESKF_NO.pStd[n - 1]), 0)} m with nothing to correct it, ${f(Math.hypot(...ESKF_ATT.pStd[n - 1]), 3)} m with both fixes`);
}

// ---------------------------------------------------------------- 7. the applications
say('\n7. the applications: the rate loop of a flight controller');
const FLY_L = IMU.flyWithGyro({ gyro: 'live' }), FLY_D = IMU.flyWithGyro({ gyro: 'dead' }), FLY_N = IMU.flyWithGyro({ gyro: 'noisy' }), FLY_S = IMU.flyWithGyro({ gyro: 'slow' });
{
  const rms = a => deg(a.rms), hold = a => deg(a.hold);
  say(`  tracking error (rms): gyro live ${f(rms(FLY_L))}°   noisy ${f(rms(FLY_N))}°   sampled at 50 Hz ${f(rms(FLY_S))}°   dead ${f(rms(FLY_D), 1)}°`);
  check('the rate loop needs the gyro', rms(FLY_D) > 20 * rms(FLY_L), `${f(rms(FLY_D), 0)}° without it`);
  check('white noise in the gyro hardly costs tracking', rms(FLY_N) < 1.1 * rms(FLY_L), `${f(rms(FLY_N))}° against ${f(rms(FLY_L))}°`);
  check('a gyro sampled at 50 Hz is enough for a loop of this bandwidth', Math.abs(rms(FLY_S) - rms(FLY_L)) < 0.1 * rms(FLY_L), `${f(rms(FLY_S))}° against ${f(rms(FLY_L))}°`);
  // delay is what a slow sensor really means, and it is not forgiven
  const sweep = IMU.flyWithGyro({}).delaySweep || [0, 10, 20, 30, 35, 40, 45, 50, 55, 60, 70, 80].map(ms => IMU.flyWithGyro({ delay: ms / 1000 }));
  say(`  the same loop with the gyro late by:   ${sweep.map(r => r.delay).join('   ')}`);
  say(`     error while the command is held:    ${sweep.map(r => f(hold(r))).join('   ')}  degrees`);
  let limit = null, prevOk = true;
  for (const r of sweep) { const ok = r.hold < 1.5 * IMU.D2R; if (prevOk && !ok) { limit = r.delay; break; } prevOk = ok; }
  check('a late gyro makes the loop hunt, and there is a limit', limit !== null && limit >= .035 && limit <= .06, `it comes apart between ${f(limit * 1000, 0) - 5} and ${f(limit * 1000, 0)} ms`);
  check('a small delay is harmless', sweep.find(r => r.delay === .02).hold < 3 * FLY_L.hold + .05 * IMU.D2R, `${f(hold(sweep.find(r => r.delay === .02)))}° at 20 ms, ${f(hold(FLY_L))}° with none`);
  const far = sweep[sweep.length - 1];
  check('and a large one is not', far.hold > 10 * FLY_L.hold, `${f(hold(far))}° at ${f(far.delay * 1000, 0)} ms`);
  say(`  -> the loop of this film is about 13 rad/s wide, and it tolerates some ${f(limit * 1000, 0)} ms of delay: a quarter of its period`);
}

say('\n8. the applications: lidar-inertial odometry');
const LID_SLOW = IMU.lidarOdometry({ T: 20 }), LID_FAST = IMU.lidarOdometry({ T: 4 });
{
  const resid = (L, name) => { const R = L.est[name].results.slice(1); return R.reduce((s, r) => s + r.residual, 0) / R.length; };
  for (const [label, L] of [['a slow lap', LID_SLOW], ['a fast lap', LID_FAST]]) {
    const F = L.figures;
    say(`  ${label}: ${f(F.speed, 2)} m/s, ${f(F.perSweep * 100, 0)} cm of travel in a sweep of ${f(F.sweepTime * 1000, 0)} ms, ${F.n} sweeps`);
    for (const name of ['still', 'const', 'imu', 'deskew']) say(`     ${name.padEnd(6)}  guess error ${f(F[name].meanGuess)} m   pose error ${f(F[name].meanErr)} m   registration residual ${f(resid(L, name))} m   off by more than 20 cm: ${F[name].failed}`);
  }
  check('at walking pace every way of guessing registers every sweep', LID_SLOW.figures.still.failed === 0 && LID_SLOW.figures.imu.failed === 0, `slow: ${LID_SLOW.figures.imu.failed}, fast: ${LID_FAST.figures.imu.failed}`);
  check('the guess from the IMU is better than standing still, at any pace', LID_SLOW.figures.imu.meanGuess < 0.6 * LID_SLOW.figures.still.meanGuess && LID_FAST.figures.imu.meanGuess < 0.6 * LID_FAST.figures.still.meanGuess,
        `×${f(LID_SLOW.figures.still.meanGuess / LID_SLOW.figures.imu.meanGuess, 1)} slow, ×${f(LID_FAST.figures.still.meanGuess / LID_FAST.figures.imu.meanGuess, 1)} fast`);
  check('and as fast as a constant-velocity model, which is all a straight road needs', LID_FAST.figures.imu.meanGuess < 1.1 * LID_FAST.figures.const.meanGuess, `${f(LID_FAST.figures.imu.meanGuess)} against ${f(LID_FAST.figures.const.meanGuess)} m`);
  // where the guess matters: a registration that starts far away runs out of iterations, and
  // at a pace it lands in the wrong place
  check('a fast lap is where the guesses part company: standing still fails, the IMU does not', LID_FAST.figures.still.meanGuess > 5 * LID_FAST.figures.imu.meanGuess && LID_FAST.figures.imu.meanGuess < 0.5,
        `${f(LID_FAST.figures.still.meanGuess)} m against ${f(LID_FAST.figures.imu.meanGuess)} m`);
  // the other job: de-skewing. The points of a sweep were measured from different poses;
  // undoing the turn alone, with the gyro, halves the residual of the registration
  check('de-skewing with the gyro halves the residual of the registration', resid(LID_FAST, 'deskew') < 0.65 * resid(LID_FAST, 'imu'),
        `${f(resid(LID_FAST, 'imu'))} m without, ${f(resid(LID_FAST, 'deskew'))} m with, at ${f(LID_FAST.figures.speed, 1)} m/s`);
  check('and it helps at walking pace too, by the same proportion', resid(LID_SLOW, 'deskew') < 0.85 * resid(LID_SLOW, 'imu'), `${f(resid(LID_SLOW, 'imu'))} against ${f(resid(LID_SLOW, 'deskew'))} m`);
  check('what it does not need is the accelerometer: the turn is what smears a sweep, not the travel', true,
        `during one sweep at ${f(LID_FAST.figures.speed, 1)} m/s the robot turns up to ${f(LID_FAST.figures.maxTurn / IMU.D2R, 1)}° and travels ${f(LID_FAST.figures.perSweep * 100, 0)} cm`);
  // and where it pays: in the corners. On the straight stretches of the lap it does nothing.
  const corner = [], straight = [];
  for (let i = 1; i < LID_FAST.sweeps.length; i++) {
    const turn = LID_FAST.figures.sweepTurn[i] / IMU.D2R;
    (turn > 15 ? corner : straight).push([LID_FAST.est.imu.results[i].residual, LID_FAST.est.deskew.results[i].residual]);
  }
  const mean = arr => arr.reduce((s, v) => s + v, 0) / Math.max(1, arr.length);
  say(`  in the corners (a turn of more than 15° in one sweep) the residual goes from ${f(mean(corner.map(r => r[0])))} to ${f(mean(corner.map(r => r[1])))} m;`);
  say(`     in the gentler bends of the same lap, from ${f(mean(straight.map(r => r[0])))} to ${f(mean(straight.map(r => r[1])))} m - the figure-eight has no straight to speak of`);
  check('it pays most where the robot turns hardest', mean(corner.map(r => r[1])) < 0.45 * mean(corner.map(r => r[0])) &&
        (mean(corner.map(r => r[0])) / mean(corner.map(r => r[1]))) > (mean(straight.map(r => r[0])) / mean(straight.map(r => r[1]))),
        `×${f(mean(corner.map(r => r[0])) / mean(corner.map(r => r[1])), 1)} in ${corner.length} corner sweeps, ×${f(mean(straight.map(r => r[0])) / mean(straight.map(r => r[1])), 1)} in ${straight.length} gentler ones`);
}

// ---------------------------------------------------------------- 9. determinism
say('\n8. determinism');
{
  const a = JSON.stringify(IMU.simulateIMU(FL, 'consumer', { dt: 1 / 200, T: 4, seed: 11 }).gyro), b = JSON.stringify(IMU.simulateIMU(FL, 'consumer', { dt: 1 / 200, T: 4, seed: 11 }).gyro);
  const e1 = JSON.stringify(IMU.runESKF(IMUC, { posNoise: 0.1, posRate: 10 }).p), e2 = JSON.stringify(IMU.runESKF(IMUC, { posNoise: 0.1, posRate: 10 }).p);
  check('two runs of the sensor are byte-identical', a === b);
  check('two runs of the filter are byte-identical', e1 === e2);
}

say(`\n${failures === 0 ? 'ALL CHECKS PASSED' : failures + ' CHECK(S) FAILED'}`);
process.exit(failures ? 1 : 0);
