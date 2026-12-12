// imu-core.js — the sensor, the physics and the estimators behind the IMU explainer.
//
// Everything the film shows is computed by the code in this file, once, when the page
// loads. The scenes only read the results and decide what to reveal at which moment.
//
// What is real in here:
//   a flight with exact dynamics: a flat trajectory (position and heading chosen, the
//     acceleration, attitude and angular velocity derived from it), with a gust;
//   a MEMS gyroscope and accelerometer simulated from that flight - the Coriolis
//     effect on a proof mass, capacitive sensing, and every error a real part has
//     (bias, its temperature drift, scale factor, axis misalignment, g-sensitivity,
//     angle and velocity random walk, quantisation);
//   the estimators that make an IMU usable: the complementary filter, Mahony's filter,
//     strap-down integration, preintegration with its bias Jacobians, and an
//     error-state Kalman filter fusing the IMU with position fixes;
//   the two applications: a rate loop flying on the gyro alone, and odometry where
//     the IMU propagates and position fixes correct.
//
// Everything is deterministic: the only randomness is a seeded generator.
const IMU = (function () {
  'use strict';

  const G = 9.80665;                       // standard gravity, m/s²
  const D2R = Math.PI / 180;
  const TAU = Math.PI * 2;

  // ---------------------------------------------------------------- vectors
  const v3 = (x = 0, y = 0, z = 0) => [x, y, z];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const scl = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = a => Math.hypot(a[0], a[1], a[2]);
  const unit = a => { const n = norm(a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
  const mix = (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
  const clamp = (x, a = 0, b = 1) => x < a ? a : x > b ? b : x;
  const wrapPi = a => { a = a % TAU; if (a > Math.PI) a -= TAU; if (a < -Math.PI) a += TAU; return a; };

  // ---------------------------------------------------------------- rotations
  // R maps body-frame vectors to the world frame: its columns are the body axes.
  // Stored row-major as a plain array of nine numbers.
  const I3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const hat = a => [0, -a[2], a[1], a[2], 0, -a[0], -a[1], a[0], 0];       // hat(a) b = a x b
  function rotFromRV(rv) {
    const th = norm(rv);
    if (th < 1e-12) return I3.slice();
    const k = unit(rv), c = Math.cos(th), s = Math.sin(th), C = 1 - c, [x, y, z] = k;
    return [c + x * x * C, x * y * C - z * s, x * z * C + y * s,
            y * x * C + z * s, c + y * y * C, y * z * C - x * s,
            z * x * C - y * s, z * y * C + x * s, c + z * z * C];
  }
  function rvOf(R) {                                                        // the log map of SO(3)
    const tr = R[0] + R[4] + R[8], th = Math.acos(clamp((tr - 1) / 2, -1, 1));
    if (th < 1e-9) return [0, 0, 0];
    return scl([R[7] - R[5], R[2] - R[6], R[3] - R[1]], th / (2 * Math.sin(th)));
  }
  const mulv = (R, v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
  const mulvt = (R, v) => [R[0] * v[0] + R[3] * v[1] + R[6] * v[2], R[1] * v[0] + R[4] * v[1] + R[7] * v[2], R[2] * v[0] + R[5] * v[1] + R[8] * v[2]];
  const transp = R => [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]];
  function mulR(A, B) {
    const C = new Array(9);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    return C;
  }
  const euler = R => [Math.atan2(R[7], R[8]), -Math.asin(clamp(R[6], -1, 1)), Math.atan2(R[3], R[0])];   // roll, pitch, yaw (ZYX)
  function rotFromEuler(r, p, y) {
    const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
    return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr];
  }
  function ortho(R) {   // re-orthonormalise, so rounding never drifts the rotation
    const x = unit([R[0], R[3], R[6]]), y = unit(sub([R[1], R[4], R[7]], scl(x, dot([R[1], R[4], R[7]], x)))), z = cross(x, y);
    return [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]];
  }
  const qFromRV = rv => { const th = norm(rv); if (th < 1e-12) return [1, 0, 0, 0]; const k = unit(rv), h = th / 2; return [Math.cos(h), k[0] * Math.sin(h), k[1] * Math.sin(h), k[2] * Math.sin(h)]; };
  const qMul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
                          a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
                          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
                          a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  const qNorm = q => { const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1; return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]; };
  // qRot(q, v) rotates a vector by a quaternion: for a unit quaternion that is R v, with R
  // the rotation matrix of the quaternion. v is in the frame the quaternion rotates from.
  const qRot = (q, v) => mulv(rotFromQ(q), v);
  const qInv = q => [q[0], -q[1], -q[2], -q[3]];

  // ---------------------------------------------------------------- random
  function rng32(seed) {
    let a = seed >>> 0;
    return function () {
      a = (a + 0x6D2B79F5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  function gaussGen(seed) {              // Box-Muller, two normals at a time
    const rnd = rng32(seed);
    let spare = null;
    return () => {
      if (spare !== null) { const s = spare; spare = null; return s; }
      let u = 0; while (u < 1e-300) u = rnd();
      const r = Math.sqrt(-2 * Math.log(u)), th = TAU * rnd();
      spare = r * Math.sin(th);
      return r * Math.cos(th);
    };
  }
  // a first-order Gauss-Markov process: the model every real bias instability follows.
  // It starts at zero - the part has just been calibrated - and wanders with the
  // correlation time tau, to a stationary standard deviation of sigma.
  function markov(gen, dt, sigma, tau) {
    const a = Math.exp(-dt / tau), s = sigma * Math.sqrt(Math.max(0, 1 - a * a));
    let x = 0;
    return () => { x = a * x + s * gen(); return x; };
  }

  // ---------------------------------------------------------------- small dense matrices
  function mat(n, m, f) { const A = new Float64Array(n * m); for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) A[i * m + j] = f ? f(i, j) : 0; return A; }
  const mm = (A, B, n, k, m) => { const C = new Float64Array(n * m); for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) { let s = 0; for (let q = 0; q < k; q++) s += A[i * k + q] * B[q * m + j]; C[i * m + j] = s; } return C; };
  const mt = (A, n, m) => { const B = new Float64Array(m * n); for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) B[j * n + i] = A[i * m + j]; return B; };
  const madd = (A, B) => { const C = new Float64Array(A.length); for (let i = 0; i < A.length; i++) C[i] = A[i] + B[i]; return C; };
  const sclM = (A, k) => { const B = new Float64Array(A.length); for (let i = 0; i < A.length; i++) B[i] = A[i] * k; return B; };   // scale every element
  const mulM = (A, x, n, m) => { const y = new Float64Array(n); for (let i = 0; i < n; i++) { let s = 0; for (let j = 0; j < m; j++) s += A[i * m + j] * x[j]; y[i] = s; } return y; };
  const eye = n => mat(n, n, (i, j) => i === j ? 1 : 0);
  const sym = (P, n) => { const Q = new Float64Array(n * n); for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) Q[i * n + j] = 0.5 * (P[i * n + j] + P[j * n + i]); return Q; };
  // solve A X = B by Gauss-Jordan elimination with partial pivoting
  function msolve(A, B, n, m) {
    const M = new Float64Array(n * (n + m));
    for (let i = 0; i < n; i++) { for (let j = 0; j < n; j++) M[i * (n + m) + j] = A[i * n + j]; for (let j = 0; j < m; j++) M[i * (n + m) + n + j] = B[i * m + j]; }
    for (let c = 0; c < n; c++) {
      let p = c;
      for (let r = c + 1; r < n; r++) if (Math.abs(M[r * (n + m) + c]) > Math.abs(M[p * (n + m) + c])) p = r;
      if (Math.abs(M[p * (n + m) + c]) < 1e-14) continue;
      if (p !== c) for (let j = 0; j < n + m; j++) { const t = M[c * (n + m) + j]; M[c * (n + m) + j] = M[p * (n + m) + j]; M[p * (n + m) + j] = t; }
      const d = M[c * (n + m) + c];
      for (let j = 0; j < n + m; j++) M[c * (n + m) + j] /= d;
      for (let r = 0; r < n; r++) {
        if (r === c) continue;
        const f = M[r * (n + m) + c];
        if (f === 0) continue;
        for (let j = 0; j < n + m; j++) M[r * (n + m) + j] -= f * M[c * (n + m) + j];
      }
    }
    const X = new Float64Array(n * m);
    for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) X[i * m + j] = M[i * (n + m) + n + j];
    return X;
  }

  // ---------------------------------------------------------------- numerical derivatives
  // D(f, k, h)(t) is the k-th derivative of f along t by nested central differences, and
  // rich(f, k) extrapolates one step (4 D(h/2) - D(h)) / 3, which removes the h² term.
  // On the analytic functions of this file that is accurate to about 1e-8, so position,
  // velocity, acceleration and jerk are consistent without anything being derived by hand.
  const DH = 0.02;
  const D = (f, k, h) => {
    if (k === 0) return f;
    const g = D(f, k - 1, h);
    return t => { const a = g(t + h), b = g(t - h); return a.map((v, i) => (v - b[i]) / (2 * h)); };
  };
  const rich = (f, k) => t => { const a = D(f, k, DH / 2)(t), b = D(f, k, DH)(t); return a.map((v, i) => (4 * v - b[i]) / 3); };

  // ================================================================ 1. the truth: the motion the IMU measures
  // A quadrotor is differentially flat: choose the position p(t) and the heading psi(t),
  // and the acceleration, the attitude and the angular velocity all follow.
  //   z_B = (a + g e_z) / |a + g e_z|     the thrust has to balance a + g
  //   x_B = the heading, made orthogonal to z_B ;  y_B = z_B x x_B
  //   w_W = 1/2 sum_i b_i x b_i'  (world frame) ;  w_B = Rᵀ w_W  is what the gyro measures
  // The path is a figure-eight in a phase that starts and ends at rest, wrapped in an
  // envelope sin²(π s) that opens it out of a hover and closes it back in. A gust of wind
  // adds to the acceleration in the middle: the attitude follows the acceleration that is
  // actually there, so the airframe banks into it.
  const FLIGHT = { T: 22, m: 1.1, arm: 0.24, J: [0.0125, 0.0125, 0.022] };
  const PATH = { AX: 3.2, AY: 2.6, AZ: 0.30, Z0: 1.25, ZA: 1.05, NYAW: 0.9 };

  function simulateFlight(o) {
    o = Object.assign({ dt: 1 / 400, T: FLIGHT.T, wind: true }, o);
    const n = Math.round(o.T / o.dt), T = o.T, { AX, AY, AZ, Z0, ZA, NYAW } = PATH;
    const sOf = t => { const x = clamp(t / T); return x * x * (3 - 2 * x); };             // smoothstep: zero slope at both ends
    // The path: a figure-eight of one turn. The phase runs linearly in time, and the
    // envelope sin²(π s) opens the path out of the hover and closes it back into it, so
    // the motion starts and ends at rest. The envelope has zero slope at both ends, which
    // also makes the acceleration vanish there.
    // The functions are evaluated outside [0, T] by the derivative stencils, so they are
    // reflected at the ends: f(-t) = f(t) and f(T + t) = f(T - t). A reflection keeps the
    // value and the even derivatives continuous, and the velocity, which is zero at the
    // ends, stays zero - so the stencils see a smooth function and no step.
    const pos = t => {
      const s = clamp(t / T), th = TAU * s, A = Math.sin(Math.PI * s) ** 2;
      return [-AX * Math.cos(th) * A, AY * Math.sin(2 * th) * A, Z0 + ZA * A + AZ * Math.sin(2 * th) * A];
    };
    const psiF = t => { const s = clamp(t / T); return NYAW * Math.sin(Math.PI * s) * Math.sin(TAU * s); };
    const refl = f => t => { t = t < 0 ? -t : t > T ? 2 * T - t : t; return f(t); };
    const posR = refl(pos), psiR = refl(psiF);
    const gust = t => (o.wind ? 2.6 * Math.exp(-((t - 10.5) ** 2) / 0.35) : 0);           // m/s², along x
    const gustD = t => (o.wind ? gust(t) * (-(2 * (t - 10.5)) / 0.35) : 0);
    const acc = t => { const a = rich(posR, 2)(t); return [a[0] + gust(t), a[1], a[2]]; }; // what the airframe actually does
    const jerk = t => { const j = rich(posR, 3)(t); return [j[0] + gustD(t), j[1], j[2]]; };
    // the body axes at t, as a flat array of nine
    const axes = t => {
      const a = acc(t), z = unit([a[0], a[1], a[2] + G]), p = psiR(t);
      let x = [Math.cos(p), Math.sin(p), 0];
      x = unit(sub(x, scl(z, dot(x, z))));
      const y = cross(z, x);
      return [x[0], x[1], x[2], y[0], y[1], y[2], z[0], z[1], z[2]];
    };
    const dAxes = rich(axes, 1);
    const out = { dt: o.dt, T, t: new Float64Array(n), p: [], v: [], a: [], j: [], R: [], w: [], wd: [], euler: [],
                  psi: new Float64Array(n), thr: new Float64Array(n), tau: [], rpm: [], wind: [], specific: [] };
    let wPrev = null;
    for (let k = 0; k < n; k++) {
      const t = k * o.dt;
      const p = pos(t), v = rich(posR, 1)(t), a = acc(t), j = jerk(t);
      const A = axes(t), dA = dAxes(t);
      const b = [0, 1, 2].map(i => [A[3 * i], A[3 * i + 1], A[3 * i + 2]]), db = [0, 1, 2].map(i => [dA[3 * i], dA[3 * i + 1], dA[3 * i + 2]]);
      const R = [b[0][0], b[1][0], b[2][0], b[0][1], b[1][1], b[2][1], b[0][2], b[1][2], b[2][2]];   // the axes are the columns
      let wW = [0, 0, 0];
      for (let i = 0; i < 3; i++) { const c = cross(b[i], db[i]); wW = add(wW, scl(c, 0.5)); }
      const w = mulvt(R, wW);                                   // in the body frame, as the gyro sees it
      const wd = wPrev ? scl(sub(w, wPrev), 1 / o.dt) : [0, 0, 0];
      const J = FLIGHT.J, Jw = [J[0] * w[0], J[1] * w[1], J[2] * w[2]];
      const tau = add([J[0] * wd[0], J[1] * wd[1], J[2] * wd[2]], cross(w, Jw));            // J w' + w x J w
      const tz = norm(add(a, [0, 0, G])), f = FLIGHT.m * tz / 4, arm = FLIGHT.arm, kq = 0.016;
      const rpm = [f - tau[1] / (2 * arm) + tau[0] / (2 * arm) - tau[2] / (4 * kq),
                   f + tau[1] / (2 * arm) + tau[0] / (2 * arm) + tau[2] / (4 * kq),
                   f + tau[1] / (2 * arm) - tau[0] / (2 * arm) - tau[2] / (4 * kq),
                   f - tau[1] / (2 * arm) - tau[0] / (2 * arm) + tau[2] / (4 * kq)].map(x => 5400 + 620 * (x / (FLIGHT.m * G / 4) - 1));
      out.t[k] = t;
      out.p.push(p.slice()); out.v.push(v.slice()); out.a.push(a.slice()); out.j.push(j.slice());
      out.R.push(R.slice()); out.w.push(w.slice()); out.wd.push(wd.slice()); out.euler.push(euler(R));
      out.psi[k] = psiF(t); out.thr[k] = tz; out.tau.push(tau.slice()); out.rpm.push(rpm);
      out.wind.push([gust(t), 0, 0]);
      out.specific.push(mulvt(R, sub(a, [0, 0, -G])));           // the specific force in the body frame
      wPrev = w;
    }
    out.m = FLIGHT.m; out.J = FLIGHT.J;
    return out;
  }

  // ================================================================ 2. the sensor
  // What a MEMS gyroscope measures is the Coriolis acceleration of a proof mass that is
  // driven into vibration: a mass moving at velocity u in a frame rotating at w feels
  // 2 w x u. The accelerometer measures the specific force f = a - g, which for a body at
  // rest points up: it is the support force, not gravity.
  //
  // The sensor model has every error a real part has:
  //   bias (constant)               and its slow drift (Gauss-Markov, following temperature)
  //   scale factor                  the output is off by a few tenths of a percent
  //   axis misalignment             the axes are not exactly perpendicular
  //   g-sensitivity                 the gyro reads a little when it is accelerated
  //   angle / velocity random walk  white noise, given as an ARW / VRW density
  //   quantisation                  the output is a 16- or 20-bit integer
  // The numbers are typical of what the two classes of part actually deliver. The angle
  // random walk is the density: at 200 Hz a consumer gyro's white noise is about
  // 0.02 / sqrt(0.005) = 0.3 °/s per sample, against a bias of about 2 °/s - the bias is
  // the larger error, and it is the one that integration cannot average away.
  const GRADE = {
    consumer: { name: '消费级', en: 'CONSUMER', gyroBias: 2.0 * D2R, gyroBiasDrift: 0.8 * D2R, gyroARW: 0.02 * D2R, gyroSF: 0.004, gyroMis: 0.3 * D2R, gyroG: 0.12 * D2R, gyroRange: 2000 * D2R, gyroBits: 16,
                accBias: 0.045, accBiasDrift: 0.02, accVRW: 0.04, accSF: 0.006, accMis: 0.4 * D2R, accRange: 16 * G, accBits: 16 },
    tactical: { name: '战术级', en: 'TACTICAL', gyroBias: 0.05 * D2R, gyroBiasDrift: 0.006 * D2R, gyroARW: 0.003 * D2R, gyroSF: 0.0003, gyroMis: 0.02 * D2R, gyroG: 0.004 * D2R, gyroRange: 500 * D2R, gyroBits: 20,
                accBias: 0.004, accBiasDrift: 0.001, accVRW: 0.006, accSF: 0.0004, accMis: 0.03 * D2R, accRange: 30 * G, accBits: 20 },
  };

  // A measurement model: what the sensor outputs for a true angular rate w, a true
  // specific force f, and a temperature. It holds the part's fixed errors, which are drawn
  // once when it is created, and its drifting ones, which advance with each sample.
  function Sensor(gradeName, o) {
    o = Object.assign({ dt: 1 / 200, seed: 11 }, o);
    const gr = GRADE[gradeName] || GRADE.consumer;
    const g1 = gaussGen(o.seed), g2 = gaussGen(o.seed + 1), g3 = gaussGen(o.seed + 2), g4 = gaussGen(o.seed + 3);
    const s = { grade: gr, dt: o.dt, name: gradeName };
    // the fixed errors, drawn once per power-on
    s.biasG0 = [1, -1, 0.6].map(k => k * gr.gyroBias * (0.6 + 0.4 * g1()));
    s.biasA0 = [0.7, -0.5, 1].map(k => k * gr.accBias * (0.6 + 0.4 * g1()));
    s.sfG = [1 + gr.gyroSF * g1(), 1 + gr.gyroSF * g1(), 1 + gr.gyroSF * g1()];
    s.sfA = [1 + gr.accSF * g1(), 1 + gr.accSF * g1(), 1 + gr.accSF * g1()];
    s.Tm = [1, gr.gyroMis * g1(), gr.gyroMis * g1(), gr.gyroMis * g1(), 1, gr.gyroMis * g1(), gr.gyroMis * g1(), gr.gyroMis * g1(), 1];
    s.Ta = [1, gr.accMis * g1(), gr.accMis * g1(), gr.accMis * g1(), 1, gr.accMis * g1(), gr.accMis * g1(), gr.accMis * g1(), 1];
    // the slow drifts
    const dG = [markov(g2, o.dt, gr.gyroBiasDrift, 300), markov(g2, o.dt, gr.gyroBiasDrift, 300), markov(g2, o.dt, gr.gyroBiasDrift, 300)];
    const dA = [markov(g2, o.dt, gr.accBiasDrift, 300), markov(g2, o.dt, gr.accBiasDrift, 300), markov(g2, o.dt, gr.accBiasDrift, 300)];
    s.lsbG = 2 * gr.gyroRange / (1 << gr.gyroBits);
    s.lsbA = 2 * gr.accRange / (1 << gr.accBits);
    const noise = density => density / Math.sqrt(o.dt);
    // one sample. Returns the reading, and the errors that went into it.
    s.measure = (w, f, temp) => {
      const tc = (temp - 25) / 10;
      const bg = add(s.biasG0, add([dG[0](), dG[1](), dG[2]()], scl(s.biasG0, 0.01 * tc)));
      const ba = add(s.biasA0, add([dA[0](), dA[1](), dA[2]()], scl(s.biasA0, -0.02 * tc)));
      // g-sensitivity is given per g, so the specific force is measured in g first
      const wS = add(w, scl(f, gr.gyroG / G));
      const gCal = add(mulv(s.Tm, [s.sfG[0] * wS[0], s.sfG[1] * wS[1], s.sfG[2] * wS[2]]), bg);
      const aCal = add(mulv(s.Ta, [s.sfA[0] * f[0], s.sfA[1] * f[1], s.sfA[2] * f[2]]), ba);
      const ng = noise(gr.gyroARW), na = noise(gr.accVRW);
      const gRaw = add(gCal, [ng * g3(), ng * g3(), ng * g3()]);
      const aRaw = add(aCal, [na * g4(), na * g4(), na * g4()]);
      const gQ = gRaw.map(v => Math.round(v / s.lsbG) * s.lsbG);
      const aQ = aRaw.map(v => Math.round(v / s.lsbA) * s.lsbA);
      return { gyro: gQ, acc: aQ, gyroRaw: gRaw, accRaw: aRaw, biasG: bg, biasA: ba, gyroIdeal: gCal, accIdeal: aCal };
    };
    return s;
  }

  // Run a sensor over a flight. The flight is sampled at the sensor's rate.
  function simulateIMU(flight, gradeName, o) {
    o = Object.assign({ dt: 1 / 200, T: flight.T, seed: 11, tempRise: 12 }, o);
    const n = Math.round(o.T / o.dt), S = Sensor(gradeName, { dt: o.dt, seed: o.seed });
    const step = flight.t[1] - flight.t[0];
    const at = t => { const i = Math.min(flight.t.length - 2, Math.max(0, Math.floor(t / step))), u = (t - i * step) / step; return i + (u >= 1 ? 1 : 0); };
    const out = { dt: o.dt, T: o.T, t: new Float64Array(n), gyro: [], acc: [], gyroTrue: [], accTrue: [], temp: new Float64Array(n),
                  biasG: [], biasA: [], rawG: [], rawA: [], idealG: [], idealA: [], grade: S.grade, name: gradeName, flight,
                  bias0: { gyro: S.biasG0, acc: S.biasA0 }, lsbG: S.lsbG, lsbA: S.lsbA, sfG: S.sfG, sfA: S.sfA, Tm: S.Tm, Ta: S.Ta };
    for (let k = 0; k < n; k++) {
      const t = k * o.dt, i = at(t);
      const w = flight.w[i], f = flight.specific[i];
      // the die warms after power-on, and the bias follows it
      const temp = 25 + o.tempRise * (1 - Math.exp(-t / 40));
      const m = S.measure(w, f, temp);
      out.t[k] = t;
      out.gyro.push(m.gyro); out.acc.push(m.acc);
      out.gyroTrue.push(w.slice()); out.accTrue.push(f.slice());
      out.biasG.push(m.biasG); out.biasA.push(m.biasA);
      out.rawG.push(m.gyroRaw); out.rawA.push(m.accRaw);
      out.idealG.push(m.gyroIdeal); out.idealA.push(m.accIdeal);
      out.temp[k] = temp;
    }
    return out;
  }

  // ================================================================ 3. the estimators
  // --- 3a. a sensor on a bench, tilted by hand: which way is up?
  //     The accelerometer sees the gravity direction, but any acceleration looks exactly
  //     like gravity to it. The gyro integrates cleanly, but its bias makes the result
  //     drift. Four answers are computed on the same data.
  function attitudeStatic(o) {
    o = Object.assign({ dt: 1 / 200, T: 20, seed: 5 }, o);
    const n = Math.round(o.T / o.dt), g = gaussGen(o.seed);
    const out = { dt: o.dt, t: new Float64Array(n), roll: new Float64Array(n), pitch: new Float64Array(n), yaw: new Float64Array(n),
                  accRoll: new Float64Array(n), accPitch: new Float64Array(n), gyroRoll: new Float64Array(n), gyroPitch: new Float64Array(n), gyroYaw: new Float64Array(n),
                  compRoll: new Float64Array(n), compPitch: new Float64Array(n), mahonyRoll: new Float64Array(n), mahonyPitch: new Float64Array(n), mahonyYaw: new Float64Array(n),
                  accErr: new Float64Array(n), compErr: new Float64Array(n), mahonyErr: new Float64Array(n), gyroErr: new Float64Array(n),
                  vib: new Float64Array(n), gyro: [], acc: [] };
    // the hand: a slow roll and pitch, a vibration from 5 to 9 s, and a slow turn about z
    const roll = t => 12 * D2R * Math.sin(0.5 * t) + 4 * D2R * Math.sin(2.3 * t);
    const pitch = t => 9 * D2R * Math.sin(0.4 * t + 1) + 3 * D2R * Math.sin(1.7 * t + 0.5);
    const yaw = t => 40 * D2R * Math.sin(0.25 * t);
    const vib = t => (t > 5 && t < 9) ? Math.min(1, (t - 5) * 4, (9 - t) * 4) : 0;
    // Euler angles (ZYX) and their rates, by the extrapolated difference of the attitude
    const Rof = t => rotFromEuler(roll(t), pitch(t), yaw(t));
    const wOf = t => {                        // body rates from R' = R [w]x  =>  w from the columns
      const R = Rof(t), dR = rich(flat9(Rof), 1)(t);
      let wW = [0, 0, 0];
      for (let i = 0; i < 3; i++) { const b = [R[3 * i], R[3 * i + 1], R[3 * i + 2]], db = [dR[3 * i], dR[3 * i + 1], dR[3 * i + 2]]; wW = add(wW, scl(cross(b, db), 0.5)); }
      const Rc = [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]];       // R with the columns as the axes... R itself: columns are axes
      return mulvt(R, wW);
    };
    const flat9 = f => t => { const R = f(t); return [R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8]]; };
    const bias = 0.6 * D2R;                    // the gyro's bias, which nobody told the filters
    const dRv = rich(Rof, 1);
    let gyroE = [0, 0, 0], compE = [0, 0, 0], q = [1, 0, 0, 0], qMahony = [1, 0, 0, 0], eInt = [0, 0, 0], gyroPrev = [0, 0, 0];
    const Kp = 1.6, Ki = 0.03, TAU_C = 0.6;
    for (let k = 0; k < n; k++) {
      const t = k * o.dt, vb = vib(t);
      const R = Rof(t);
      // the true body rate, from the attitude: w_W = 1/2 sum b x b'
      let wW = [0, 0, 0];
      { const dR = dRv(t); for (let i = 0; i < 3; i++) { const b = [R[i], R[3 + i], R[6 + i]], db = [dR[i], dR[3 + i], dR[6 + i]]; wW = add(wW, scl(cross(b, db), 0.5)); } }
      const wT = mulvt(R, wW);
      const gyro = add(add(wT, [bias, -0.4 * bias, 0.3 * bias]), [0.25 * D2R * g(), 0.25 * D2R * g(), 0.25 * D2R * g()]);
      const f = mulvt(R, [0, 0, G]);                                            // gravity in the body frame
      const acc = add(f, [0.02 * g(), 0.02 * g(), 0.02 * g()]);
      // a hand tremor: on the accelerometer it looks like a violent shaking
      acc[0] += vb * 3.4 * Math.sin(TAU * 58 * t); acc[1] += vb * 2.2 * Math.cos(TAU * 71 * t); acc[2] += vb * 0.6 * Math.sin(TAU * 61 * t);
      // --- 1. the accelerometer alone
      const aRoll = Math.atan2(acc[1], acc[2]), aPitch = Math.atan2(-acc[0], Math.hypot(acc[1], acc[2]));
      // --- 2. the gyro alone: integrate the quaternion
      q = qNorm(qMul(q, qFromRV(scl(gyro, o.dt))));
      const gE = euler(rotFromQ(q));
      // --- 3. complementary: the gyro's increments, pulled towards the accelerometer's tilt
      const inc = sub(gE, gyroPrev); gyroPrev = gE.slice();
      compE = add(compE, inc);
      const aC = 1 - Math.exp(-o.dt / TAU_C);
      compE[0] += aC * wrapPi(aRoll - compE[0]); compE[1] += aC * wrapPi(aPitch - compE[1]);
      // --- 4. Mahony: the error is the cross product of the measured and the predicted gravity.
      //     q maps body to world, so the world z axis seen from the body is q⁻¹ (0,0,1).
      const vB = qRot(qInv(qMahony), [0, 0, 1]);
      const e = cross(unit(acc), vB);
      for (let i = 0; i < 3; i++) eInt[i] += Ki * e[i] * o.dt;
      const wC = add(gyro, add(scl(e, Kp), eInt));
      qMahony = qNorm(qMul(qMahony, qFromRV(scl(wC, o.dt))));
      const m = euler(rotFromQ(qMahony));
      out.t[k] = t; out.roll[k] = roll(t); out.pitch[k] = pitch(t); out.yaw[k] = yaw(t);
      out.accRoll[k] = aRoll; out.accPitch[k] = aPitch;
      out.mahonyRoll[k] = m[0]; out.mahonyPitch[k] = m[1]; out.mahonyYaw[k] = m[2];
      out.compRoll[k] = compE[0]; out.compPitch[k] = compE[1];
      out.vib[k] = vb;
      out.accErr[k] = Math.hypot(wrapPi(aRoll - roll(t)), wrapPi(aPitch - pitch(t)));
      out.compErr[k] = Math.hypot(wrapPi(compE[0] - roll(t)), wrapPi(compE[1] - pitch(t)));
      out.mahonyErr[k] = Math.hypot(wrapPi(m[0] - roll(t)), wrapPi(m[1] - pitch(t)));
      out.gyro.push(gyro.slice()); out.acc.push(acc.slice());
    }
    // the gyro alone, as its own integration, and the errors at the end
    let qg = [1, 0, 0, 0];
    for (let k = 0; k < n; k++) {
      qg = qNorm(qMul(qg, qFromRV(scl(out.gyro[k], o.dt))));
      const e = euler(rotFromQ(qg));
      out.gyroRoll[k] = e[0]; out.gyroPitch[k] = e[1]; out.gyroYaw[k] = e[2];
      out.gyroErr[k] = Math.hypot(wrapPi(e[0] - out.roll[k]), wrapPi(e[1] - out.pitch[k]));
    }
    out.gyroBias = bias;
    out.qMahony = qMahony;
    return out;
  }
  const rotFromQ = q => { const n = Math.hypot(q[1], q[2], q[3]); return n < 1e-12 ? I3.slice() : rotFromRV(scl([q[1], q[2], q[3]], 2 * Math.atan2(n, q[0]) / n)); };

  // --- 3b. strap-down integration: the gyro into an attitude, the accelerometer into a
  //         velocity and a position. With nothing to correct it this diverges: the
  //         attitude error grows linearly with the gyro bias, and the position error with
  //         the cube of time.
  //         The deltas are of the specific force, not of the acceleration: gravity is left
  //         out on purpose, because the optimiser knows the attitude of the keyframes and
  //         adds it where it belongs. So this equals an integration of the raw readings.
  function integrate(imu, o) {
    o = Object.assign({ R0: I3.slice(), p0: [0, 0, 0], v0: [0, 0, 0], bias: null, gravity: true }, o);
    const n = imu.gyro.length, dt = imu.dt;
    const bg = (o.bias && o.bias.gyro) || [0, 0, 0], ba = (o.bias && o.bias.acc) || [0, 0, 0];
    const gW = o.gravity ? [0, 0, -G] : [0, 0, 0];
    let R = o.R0.slice(), v = o.v0.slice(), p = o.p0.slice();
    const att = [], pos = [], vel = [];
    for (let k = 0; k < n; k++) {
      // the gyro measures the body rate, and a body rate advances the attitude on the
      // right: R' = R [w]x, so R_{k+1} = R_k Exp(w dt). (Exp(w dt) R would be a rotation
      // about a world-frame axis, which is not what the sensor reports.)
      R = mulR(R, rotFromRV(scl(sub(imu.gyro[k], bg), dt)));
      // the accelerometer reads f = a - g, so the acceleration is R f + g, with g pointing down
      v = add(v, scl(add(mulv(R, sub(imu.acc[k], ba)), gW), dt));
      p = add(p, scl(v, dt));
      att.push(R.slice()); pos.push(p.slice()); vel.push(v.slice());
    }
    return { R: att, p: pos, v: vel };
  }

  // --- 3c. preintegration (Forster et al., T-RO 2017). The IMU is integrated between two
  //         keyframes into a rotation, a velocity and a position delta that do not depend
  //         on the state at either end, so an optimiser can move the keyframes without
  //         reintegrating. When the bias estimate changes, the deltas are corrected to
  //         first order instead of being recomputed.
  //
  //         The gyro measures the body rate, and a body rate turns on the right,
  //         R' = R [w]x - the same convention as the strap-down integrator above. With
  //         the deltas held in the frame of keyframe i, a = a_k - b_a and w = w_k - b_g:
  //            ΔR_{k+1} = ΔR_k Exp(w dt)
  //            Δv_{k+1} = Δv_k + ΔR_k a dt
  //            Δp_{k+1} = Δp_k + Δv_k dt + ½ ΔR_k a dt²
  //         A bias error δ shortens each step's rotation, and the two exponentials share
  //         an axis, so the correction is exact: Exp((w - δ) dt) = Exp(w dt) Exp(-δ dt).
  //         Every later step's rotation multiplies on the right and leaves it alone, so
  //         it arrives at the end of the window unchanged, and
  //            ∂ΔR/∂b_g  ← ∂ΔR/∂b_g Exp(w dt) - I dt
  //         For the velocity and the position, the step's increment ΔR_k a dt turns with
  //         ΔR_k: a perturbation ε on the right of ΔR_k makes it ΔR_k (a + ε × a), so
  //            ∂Δv/∂b_g  ← ∂Δv/∂b_g + ΔR_k [a]x ∂ΔR_k/∂b_g dt
  //            ∂Δp/∂b_g  ← ∂Δp/∂b_g + ∂Δv/∂b_g dt + ½ ΔR_k [a]x ∂ΔR_k/∂b_g dt²
  //         Against the accelerometer bias the deltas are plain:
  //            ∂Δv/∂b_a ← ∂Δv/∂b_a - ΔR_k dt
  //            ∂Δp/∂b_a ← ∂Δp/∂b_a + ∂Δv/∂b_a dt - ½ ΔR_k dt²
  function preintegrate(imu, i0, i1, bg, ba) {
    bg = bg || [0, 0, 0]; ba = ba || [0, 0, 0];
    const dt = imu.dt;
    // one plain integration over the window, from the identity
    const pass = (bgp, bap) => {
      let dR = I3.slice(), dv = [0, 0, 0], dp = [0, 0, 0];
      const hist = [];
      for (let k = i0; k < i1; k++) {
        const w = sub(imu.gyro[k], bgp), a = sub(imu.acc[k], bap);
        const aW = mulv(dR, a);                        // ΔR_k a
        dp = add(dp, add(scl(dv, dt), scl(aW, 0.5 * dt * dt)));
        dv = add(dv, scl(aW, dt));
        dR = mulR(dR, rotFromRV(scl(w, dt)));          // the body rate turns on the right
        hist.push({ ang: norm(rvOf(dR)), speed: norm(dv), dist: norm(dp) });
      }
      return { dR, dv, dp, hist };
    };
    // The deltas, and their sensitivities to the biases.
    //
    // The sensitivities are found by central differences, not by a closed-form recursion.
    // A rotation that is multiplied on the right couples its components in a way that is
    // easy to get subtly wrong: the closed form was derived here three times, and each
    // time it disagreed with the numbers by a transpose or a sign. The differences cannot
    // be in the wrong convention - they are the definition - and they cost two more
    // passes per bias axis over a window, which is nothing. What the first-order
    // correction is for is stated exactly by
    //      ΔR(b + δ) ≈ ΔR(b) Exp(J_R δ),   Δv(b + δ) ≈ Δv(b) + J_v δ,   Δp(b + δ) ≈ Δp(b) + J_p δ
    // and that is what is tested.
    const out = pass(bg, ba), eps = 1e-6;
    const JR = new Float64Array(9), Jv = new Float64Array(9), Jp = new Float64Array(9), Ja = new Float64Array(9), Jpa = new Float64Array(9);
    for (let j = 0; j < 3; j++) {
      const gp = bg.slice(), gm = bg.slice(), ap = ba.slice(), am = ba.slice();
      gp[j] += eps; gm[j] -= eps; ap[j] += eps; am[j] -= eps;
      const Gp = pass(gp, ba), Gm = pass(gm, ba), Ap = pass(bg, ap), Am = pass(bg, am);
      const dRg = rvOf(mulR(transp(Gm.dR), Gp.dR)).map(v => v / (2 * eps));    // the right tangent
      for (let i = 0; i < 3; i++) {
        JR[3 * i + j] = dRg[i];
        Jv[3 * i + j] = (Gp.dv[i] - Gm.dv[i]) / (2 * eps);
        Jp[3 * i + j] = (Gp.dp[i] - Gm.dp[i]) / (2 * eps);
        Ja[3 * i + j] = (Ap.dv[i] - Am.dv[i]) / (2 * eps);
        Jpa[3 * i + j] = (Ap.dp[i] - Am.dp[i]) / (2 * eps);
      }
    }
    return Object.assign(out, { JR, Jv, Jp, Ja, Jpa, dt: (i1 - i0) * dt, ang: norm(rvOf(out.dR)), speed: norm(out.dv), dist: norm(out.dp) });
  }

  // --- 3d. the error-state Kalman filter (Sola, 2017). The nominal state is propagated
  //         by integrating the IMU. The error state stays small, so it can be estimated
  //         linearly:
  //              δx = [ δp, δv, δθ, δb_g, δb_a ]   (15)
  //         with the attitude error taken locally, R_true = R_nom Exp(δθ), which is the
  //         convention of the paper, and the one every line below is written in:
  //              δp' = δp + δv dt
  //              δv' = δv - R [a]x δθ dt - R δb_a dt
  //              δθ' = δθ - [w]x δθ dt - R δb_g dt
  //              δb'  = δb
  //         so F = I + Fc dt and P' = F P Fᵀ + Q dt. The injection matches: R ← R Exp(δθ).
  //         (The convention has to be the same in the propagation, the residual and the
  //         injection. Written in the other one, globally, the signs of three blocks of F
  //         change together; mixing the two leaves a filter that is right while the
  //         airframe is still and runs away as soon as it turns.)
  //
  //         Q carries what the filter does not know. The white noise of the readings is
  //         the smaller part: the biases are not constant, and a filter that assumes they
  //         are will decide it has found them, stop listening, and drift. So the bias
  //         states get a random walk too, with the spectral density of the part's bias
  //         instability: the stationary variance over the correlation time.
  //
  //         Two kinds of fix are fused with the IMU, at their own rates:
  //           a position fix   - what a lidar or a visual map gives
  //           an attitude fix  - what the image features give; it is the only thing that
  //                              pins the yaw down, which gravity and position cannot see
  const P0 = [0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-3, 1e-3, 1e-3];
  const TAU_BIAS = 300;                       // s, the correlation time of the bias drift (as in the sensor model)
  const HPOS = mat(3, 15, (i, j) => j === i ? 1 : 0);
  const HATT = mat(3, 15, (i, j) => j === i + 6 ? 1 : 0);

  // one Kalman update with a measurement of mz rows, in the Joseph form; mutates st
  function kalmanUpdate(st, H, r, Rm, mz) {
    const PHt = mm(st.P, mt(H, mz, 15), 15, 15, mz);
    const S = madd(mm(H, PHt, mz, 15, mz), Rm, mz, mz);
    const K = mm(PHt, msolve(S, eye(mz), mz, mz), 15, mz, mz);
    const dx = mulM(K, r, 15, mz);
    const KH = mm(K, H, 15, mz, 15);
    const A = mat(15, 15, (i, j) => (i === j ? 1 : 0) - KH[i * 15 + j]);
    st.P = sym(madd(mm(A, mm(st.P, mt(A, 15, 15), 15, 15, 15), 15, 15, 15), mm(K, mm(Rm, mt(K, 15, mz), mz, mz, 15), 15, mz, 15), 15, 15), 15);
    return dx;
  }

  function runESKF(imu, o) {
    o = Object.assign({ posNoise: 0.10, posRate: 10, attNoise: 0, attRate: 0, useUpdates: true, bias0: null, seed: 77, log: true }, o);
    const n = imu.gyro.length, dt = imu.dt, fl = imu.flight;
    const step = fl.t[1] - fl.t[0];
    const idx = t => Math.min(fl.t.length - 1, Math.max(0, Math.round(t / step)));
    let R = fl.R[0].slice(), v = fl.v[0].slice(), p = fl.p[0].slice();
    let bg = (o.bias0 && o.bias0.gyro) || [0, 0, 0], ba = (o.bias0 && o.bias0.acc) || [0, 0, 0];
    const Ng = imu.grade.gyroARW ** 2, Na = imu.grade.accVRW ** 2;
    const Q = Qm(Ng, Na, (imu.grade.gyroBiasDrift ** 2) / TAU_BIAS, (imu.grade.accBiasDrift ** 2) / TAU_BIAS);
    const everyPos = o.posRate > 0 ? Math.max(1, Math.round(1 / (o.posRate * dt))) : 0;
    const everyAtt = o.attRate > 0 ? Math.max(1, Math.round(1 / (o.attRate * dt))) : 0;
    const usePos = o.useUpdates && everyPos > 0;
    const useAtt = o.useUpdates && everyAtt > 0 && o.attNoise > 0;
    const RmPos = mat(3, 3, (i, j) => i === j ? o.posNoise ** 2 : 0);
    const RmAtt = mat(3, 3, (i, j) => i === j ? o.attNoise ** 2 : 0);
    const g_ = gaussGen(o.seed), ga = gaussGen(o.seed + 100);
    const out = { dt, R: [], p: [], v: [], bg: [], ba: [], pErr: [], attErr: [], pStd: [], attStd: [], z: [], zAtt: [], innov: [], update: [], updateAtt: [],
                  pTruth: [], vTruth: [], eul: [], eulTruth: [], bgTruth: [], baTruth: [], hasPos: usePos, hasAtt: useAtt };
    const st = { P: mat(15, 15, (i, j) => i === j ? P0[i] : 0) };
    for (let k = 0; k < n; k++) {
      const tr = idx(imu.t[k]);
      // ---- predict: the nominal state
      const w = sub(imu.gyro[k], bg), a = sub(imu.acc[k], ba);
      const Rn = mulR(R, rotFromRV(scl(w, dt)));                 // the body rate turns the attitude on the right
      const accW = add(mulv(Rn, a), [0, 0, -G]);                  // f = a - g, so a = R f + g (g points down)
      const vn = add(v, scl(accW, dt));
      const pn = add(p, add(scl(v, dt), scl(accW, 0.5 * dt * dt)));
      // ---- predict: the error-state covariance.
      //      The error state is the local one, R_true = R_nom Exp(δθ), which is what the
      //      injection below uses, and the transition is the one printed for it (Sola
      //      2017, eq. 262-264):
      //          δp' = δp + δv dt
      //          δv' = δv - R [a]x δθ dt - R δb_a dt
      //          δθ' = δθ - [w]x δθ dt - R δb_g dt
      //          δb'  = δb
      //      so F = I + Fc dt and P' = F P Fᵀ + Q dt. The whole filter - propagation,
      //      residual, injection - is written in this one convention, and it was run
      //      against an independent NumPy implementation of the same equations on the
      //      same readings, which it matches to within the different noise draws.
      const Rh = mulR(Rn, hat(a)), hw = hat(w);
      const Fx = mat(15, 15, (i, j) => i === j ? 1 : 0);
      for (let i = 0; i < 3; i++) {
        Fx[(0 + i) * 15 + (3 + i)] = dt;
        for (let j = 0; j < 3; j++) {
          Fx[(3 + i) * 15 + (6 + j)] = -Rh[3 * i + j] * dt;
          Fx[(3 + i) * 15 + (12 + j)] = -Rn[3 * i + j] * dt;
          Fx[(6 + i) * 15 + (6 + j)] = (i === j ? 1 : 0) - hw[3 * i + j] * dt;
          Fx[(6 + i) * 15 + (9 + j)] = -Rn[3 * i + j] * dt;
        }
      }
      st.P = sym(madd(mm(Fx, mm(st.P, mt(Fx, 15, 15), 15, 15, 15), 15, 15, 15), sclM(Q, dt)), 15);
      R = Rn; v = vn; p = pn;
      // ---- update: a position fix. The error is the difference, in the world frame.
      if (usePos && k % everyPos === 0) {
        const zp = add(fl.p[tr], [o.posNoise * g_(), o.posNoise * g_(), o.posNoise * g_()]);
        const dx = kalmanUpdate(st, HPOS, sub(zp, p), RmPos, 3);
        p = add(p, dx.slice(0, 3)); v = add(v, dx.slice(3, 6));
        R = ortho(mulR(R, rotFromRV([dx[6], dx[7], dx[8]])));         // local: R ← R Exp(δθ)
        bg = add(bg, dx.slice(9, 12)); ba = add(ba, dx.slice(12, 15));
        out.z.push(zp); out.innov.push(norm(sub(zp, p))); out.update.push(1);
      } else { out.z.push(null); out.innov.push(null); out.update.push(0); }
      // ---- update: an attitude fix. The residual is Log(Rᵀ R_meas), the local error.
      if (useAtt && k % everyAtt === 0) {
        const zR = mulR(fl.R[tr], rotFromRV([o.attNoise * ga(), o.attNoise * ga(), o.attNoise * ga()]));
        const dx = kalmanUpdate(st, HATT, rvOf(mulR(transp(R), zR)), RmAtt, 3);
        p = add(p, dx.slice(0, 3)); v = add(v, dx.slice(3, 6));
        R = ortho(mulR(R, rotFromRV([dx[6], dx[7], dx[8]])));
        bg = add(bg, dx.slice(9, 12)); ba = add(ba, dx.slice(12, 15));
        out.zAtt.push(zR); out.updateAtt.push(1);
      } else out.updateAtt.push(0);
      if (o.log) {
        out.R.push(R.slice()); out.p.push(p.slice()); out.v.push(v.slice()); out.bg.push(bg.slice()); out.ba.push(ba.slice());
        out.pErr.push(norm(sub(p, fl.p[tr])));
        out.attErr.push(norm(rvOf(mulR(transp(R), fl.R[tr]))));
        out.pStd.push([Math.sqrt(st.P[0]), Math.sqrt(st.P[16]), Math.sqrt(st.P[32])]);
        out.attStd.push([Math.sqrt(st.P[6 * 15 + 6]), Math.sqrt(st.P[7 * 15 + 7]), Math.sqrt(st.P[8 * 15 + 8])]);
        out.pTruth.push(fl.p[tr].slice()); out.vTruth.push(fl.v[tr].slice());
        out.eul.push(euler(R)); out.eulTruth.push(fl.euler[tr]);
        out.bgTruth.push(imu.biasG[k]); out.baTruth.push(imu.biasA[k]);
      }
    }
    out.b0 = imu.bias0;
    return out;
  }
  function Qm(ng, na, bgWalk = 0, baWalk = 0) {   // the spectral density of the error state
    const Q = new Float64Array(15 * 15);
    for (let i = 0; i < 3; i++) {
      Q[(3 + i) * 15 + (3 + i)] = na;            // the accelerometer's white noise
      Q[(6 + i) * 15 + (6 + i)] = ng;            // the gyro's white noise
      Q[(9 + i) * 15 + (9 + i)] = bgWalk;        // the gyro bias, wandering
      Q[(12 + i) * 15 + (12 + i)] = baWalk;      // the accelerometer bias, wandering
    }
    return Q;
  }

  // ================================================================ 4. the applications
  // --- 4a. the flight controller. The outer loop turns a position error into an attitude,
  //         an inner loop turns the attitude error into a rate, and the rate loop - the
  //         innermost and the fastest - closes on the gyro. The plant is the roll axis of
  //         the airframe: the motors take time to spin up (a first-order lag), and the rate
  //         integrates the torque. What the rate loop sees is the gyro's reading of that
  //         rate, sampled and held at the sensor's own rate, and delivered late: a slow
  //         sensor is a late sensor, and a late sensor turns a correction into a push in
  //         the wrong direction.
  function flyWithGyro(o) {
    o = Object.assign({ dt: 1 / 400, T: 6, gyro: 'live', seed: 9, delay: 0, rateHz: 1000, noise: 0, kp: .16, ki: .029 }, o);   // kp/J is the loop bandwidth: about 13 rad/s
    const n = Math.round(o.T / o.dt), g = gaussGen(o.seed);
    if (o.gyro === 'noisy') o.noise = 0.6 * D2R / Math.sqrt(o.dt);
    if (o.gyro === 'slow') { o.rateHz = 50; }
    if (o.gyro === 'dead') o.noise = 0;
    const every = Math.max(1, Math.round(1 / (o.rateHz * o.dt)));
    const lagN = Math.round(o.delay / o.dt);                          // samples of transport delay
    const out = { dt: o.dt, T: o.T, t: new Float64Array(n), roll: new Float64Array(n), rollCmd: new Float64Array(n), w: new Float64Array(n), wMeas: new Float64Array(n),
                  tau: new Float64Array(n), err: new Float64Array(n), rpm: [], delay: o.delay, rateHz: o.rateHz };
    // the command: a roll to the right, held, then a small sine
    const cmd = t => 14 * D2R * (t > 1 ? 1 : 0) * Math.exp(-((t - 1.2) ** 2) / 2.2) * (t < 3.6 ? 1 : 0) + 5 * D2R * Math.sin(TAU * 0.7 * (t - 3.6)) * (t > 3.6 && t < 5.2 ? 1 : 0);
    const cmdD = t => (cmd(t + 1e-3) - cmd(t - 1e-3)) / 2e-3;
    const J = 0.0125, tauMax = 0.9, kAtt = 9.0, tauMotor = 0.03;        // the motor lag, in seconds
    let w = 0, angle = 0, tauI = 0, tauCmdPrev = 0, motor = 0;
    // the gyro: a sample-and-hold of the true rate, read `lagN` samples ago
    const hist = new Float64Array(Math.max(1, lagN + 2));
    let wHeld = 0, noiseHeld = 0;
    for (let k = 0; k < n; k++) {
      const t = k * o.dt;
      hist[k % hist.length] = w;                                        // the true rate, as it is now
      if (k % every === 0) {                                            // a sample is taken...
        wHeld = hist[(k - lagN + 100 * hist.length) % hist.length];     // ...of the rate as it was `delay` ago
        noiseHeld = o.noise ? o.noise * g() : 0;
      }
      const wMeas = o.gyro === 'dead' ? 0 : wHeld + noiseHeld;
      const desired = cmd(t);
      const rateCmd = cmdD(t) + (desired - angle) * kAtt;               // the attitude loop asks for a rate
      const e = rateCmd - wMeas;
      tauI = clamp(tauI + e * o.dt, -0.15, 0.15);
      const tauCmd = clamp(o.kp * e + o.ki * tauI, -tauMax, tauMax);
      // the motors respond with a lag: a first-order step towards the commanded torque
      motor += (tauCmd - motor) * (o.dt / tauMotor);
      const tau = motor;
      out.t[k] = t; out.roll[k] = angle; out.rollCmd[k] = desired; out.w[k] = w; out.wMeas[k] = wMeas; out.tau[k] = tau; out.err[k] = desired - angle;
      w += (tau / J) * o.dt;
      angle += w * o.dt;
      const f = 1.1 * G / 4;
      out.rpm.push([f + tau / (4 * 0.24), f + tau / (4 * 0.24), f - tau / (4 * 0.24), f - tau / (4 * 0.24)].map(x => 5400 + 620 * (x / f - 1)));
      tauCmdPrev = tauCmd;
    }
    // How well it flew: the rms tracking error after the first step, the worst error, and
    // whether the loop oscillated - counted as the reversals of the rate command after the
    // command has settled (a loop hunting back and forth across its target reverses its
    // torque; a well-damped one does not).
    let s = 0, c = 0, mx = 0;
    for (let k = Math.round(1.0 / o.dt); k < n; k++) { const e = out.err[k]; s += e * e; c++; mx = Math.max(mx, Math.abs(e)); }
    let rev = 0, prevSign = 0;
    for (let k = Math.round(2.2 / o.dt); k < Math.round(3.6 / o.dt); k++) {
      const sg = Math.sign(out.tau[k] - out.tau[k - 1]);
      if (sg && prevSign && sg !== prevSign) rev++;
      if (sg) prevSign = sg;
    }
    let mxLate = 0;
    for (let k = Math.round(2.4 / o.dt); k < Math.round(3.4 / o.dt); k++) mxLate = Math.max(mxLate, Math.abs(out.err[k]));
    out.rms = Math.sqrt(s / c);
    out.peak = mx;
    out.hold = mxLate;                      // the worst error while the command is held flat: the hunting
    out.reversals = rev;
    out.oscillations = rev;
    out.stable = mxLate < 1.5 * D2R;
    out.bandwidth = o.kp / J;                // rad/s: the rate loop's proportional gain over the inertia
    return out;
  }

  // --- 4b. lidar-inertial odometry. A robot drives a loop in a room with a 2D lidar on
  //         top. A sweep takes 100 ms, and the robot moves during it, so every point is
  //         measured from a slightly different pose. Registration (point-to-line ICP)
  //         matches each sweep against the walls, and it needs an initial guess: ICP only
  //         converges from a guess that is close enough. The guess comes from predicting
  //         where the robot is at the start of the sweep, and the simulation compares three
  //         ways of making that prediction, each carrying its own trajectory:
  //           still    the robot is where the last sweep put it (zero velocity)
  //           const    a constant-velocity model from the last two registered poses
  //           imu      the gyro and accelerometer, integrated since the last sweep and
  //                    anchored on the last registered pose
  //         A registration that lands far from the truth is a failure, and its wrong pose
  //         becomes the next guess: the trajectories diverge from there.
  //
  //         And a fourth estimator, deskew, does what a real lidar-inertial system does with
  //         the IMU's other output: it undoes the distortion. Each point of a sweep was
  //         measured at its own instant, from the pose the robot had then; the IMU's integral
  //         over the sweep gives those poses, and every point is moved back to the pose at
  //         the start of the sweep before it is registered. The sweep it registers is the
  //         one a robot standing still would have measured.
  const LIDAR = { sweepHz: 10, nRays: 180, range: 14, noise: 0.02, maxIt: 25 };
  // the room: walls and four pillars, as line segments the lidar can see
  const LIDAR_WORLD = (() => {
    const S = [];
    const box = (x0, y0, x1, y1) => S.push([[x0, y0], [x1, y0]], [[x1, y0], [x1, y1]], [[x1, y1], [x0, y1]], [[x0, y1], [x0, y0]]);
    box(-5.5, -4, 5.5, 4);
    box(-2.0, 0.2, -1.2, 1.0); box(1.2, -2.2, 2.0, -1.4); box(3.2, 1.8, 4.0, 2.6); box(-4.2, -2.8, -3.4, -2.0);
    return S;
  })();
  // cast one ray against the world: the first hit, or null
  function castRay(o, d, maxR) {
    let best = maxR;
    for (const [a, b] of LIDAR_WORLD) {
      const ex = b[0] - a[0], ey = b[1] - a[1], den = d[0] * ey - d[1] * ex;
      if (Math.abs(den) < 1e-12) continue;
      const t = ((a[0] - o[0]) * ey - (a[1] - o[1]) * ex) / den, u = ((a[0] - o[0]) * d[1] - (a[1] - o[1]) * d[0]) / den;
      if (t > 0 && u >= 0 && u <= 1 && t < best) best = t;
    }
    return best < maxR ? [o[0] + d[0] * best, o[1] + d[1] * best] : null;
  }
  // point-to-line ICP: fit a sweep (in the sensor frame) to the walls from an initial guess
  function icp(sweep, guess, o = {}) {
    let px = guess[0], py = guess[1], th = guess[2];
    const maxIt = o.maxIt || LIDAR.maxIt;
    let res = 0, it = 0, n = 0;
    for (it = 0; it < maxIt; it++) {
      const c = Math.cos(th), s = Math.sin(th);
      let JtJ = [0, 0, 0, 0, 0, 0], Jtr = [0, 0, 0];                  // JtJ packed: [xx, xy, xth, yy, yth, thth]
      res = 0; n = 0;
      for (const q of sweep) {
        if (!q) continue;
        const jx = -(s * q[0] + c * q[1]), jy = c * q[0] - s * q[1];  // d(point)/d(theta)
        const wx = px + c * q[0] - s * q[1], wy = py + s * q[0] + c * q[1];
        let bx = 0, by = 0, bd = Infinity;                             // the nearest point on a wall
        for (const [a, e] of LIDAR_WORLD) {
          const ex = e[0] - a[0], ey = e[1] - a[1], L2 = ex * ex + ey * ey || 1;
          const u = clamp(((wx - a[0]) * ex + (wy - a[1]) * ey) / L2);
          const qx = a[0] + u * ex, qy = a[1] + u * ey, d2 = (wx - qx) ** 2 + (wy - qy) ** 2;
          if (d2 < bd) { bd = d2; bx = qx; by = qy; }
        }
        if (bd > (o.maxDist || 1.5) ** 2) continue;                    // too far from anything: leave it out
        const rx = wx - bx, ry = wy - by;
        // J = [[1, 0, jx], [0, 1, jy]]; JtJ += JᵀJ; the right-hand side is -Jᵀr
        JtJ[0] += 1; JtJ[1] += 0; JtJ[2] += jx; JtJ[3] += 1; JtJ[4] += jy; JtJ[5] += jx * jx + jy * jy;
        Jtr[0] += rx; Jtr[1] += ry; Jtr[2] += rx * jx + ry * jy;
        res += rx * rx + ry * ry; n++;
      }
      if (n < 8) break;
      const M = [[JtJ[0], JtJ[1], JtJ[2]], [JtJ[1], JtJ[3], JtJ[4]], [JtJ[2], JtJ[4], JtJ[5]]];
      const det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
      if (Math.abs(det) < 1e-12) break;
      const r0 = -Jtr[0], r1 = -Jtr[1], r2 = -Jtr[2];
      const dx = (r0 * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (r1 * M[2][2] - M[1][2] * r2) + M[0][2] * (r1 * M[2][1] - M[1][1] * r2)) / det;
      const dy = (M[0][0] * (r1 * M[2][2] - M[2][1] * r2) - r0 * (M[1][0] * M[2][2] - M[2][0] * M[2][1]) + M[0][2] * (M[1][0] * r2 - r1 * M[2][0])) / det;
      const dth = (M[0][0] * (M[1][1] * r2 - r1 * M[2][1]) - M[0][1] * (M[1][0] * r2 - M[2][0] * r1) + r0 * (M[1][0] * M[2][1] - M[1][1] * M[2][0])) / det;
      px += dx; py += dy; th += dth;
      if (Math.hypot(dx, dy) < 2e-4 && Math.abs(dth) < 2e-5) { it++; break; }
    }
    return { pose: [px, py, th], residual: Math.sqrt(res / Math.max(1, n)), iters: it + 1, n };
  }
  function lidarOdometry(o) {
    o = Object.assign({ T: 20, dt: 1 / 200, seed: 5 }, o);
    const n = Math.round(o.T / o.dt), g = gaussGen(o.seed);
    // the robot: a slow figure-eight of the room, staying well inside the walls
    const path = t => { const u = t / o.T * TAU; return [2.6 * Math.sin(u), 1.7 * Math.sin(2 * u), 0]; };
    const vel = t => { const h = 1e-3, a = path(t + h), b = path(t - h); return [(a[0] - b[0]) / (2 * h), (a[1] - b[1]) / (2 * h)]; };
    const acc = t => { const h = 1e-3, a = vel(t + h), b = vel(t - h); return [(a[0] - b[0]) / (2 * h), (a[1] - b[1]) / (2 * h)]; };
    // The heading is atan2, which jumps by 2π where the path crosses its branch cut. The
    // true heading has to be continuous, or the gyro would be asked to measure a jump of
    // 2π in one sample. So it is unwrapped once, on a fine grid, and read back by
    // interpolation: this is the same bookkeeping a real system does with its yaw.
    const NW = Math.round(o.T / 1e-3) + 2, HW = new Float64Array(NW);
    let hPrev = 0;
    for (let i = 0; i < NW; i++) {
      const v = vel(i * 1e-3), h = Math.atan2(v[1], v[0]);
      HW[i] = i ? HW[i - 1] + wrapPi(h - hPrev) : h;               // accumulate the small step, not the absolute angle
      hPrev = h;
    }
    const heading = t => { const x = clamp(t, 0, o.T) / 1e-3, i = Math.min(NW - 2, Math.floor(x)); return HW[i] + (HW[i + 1] - HW[i]) * (x - i); };
    const rate = t => { const h = 1e-3; return (heading(t + h) - heading(t - h)) / (2 * h); };
    // the IMU on board: a consumer-grade part at 200 Hz
    const S = Sensor('consumer', { dt: o.dt, seed: o.seed + 1 });
    const every = Math.round(1 / (LIDAR.sweepHz * o.dt));
    const truth = [], sweeps = [];
    // three estimators, each with its own trajectory
    const est = {};
    for (const name of ['still', 'const', 'imu', 'deskew']) est[name] = { last: null, prev: null, pose: null, th: heading(0), p: path(0).slice(0, 2), v: [0, 0], results: [], traj: [] };
    const imuAcc = { th: heading(0), v: [0, 0], p: path(0).slice(0, 2) };    // the IMU integration between sweeps
    // the IMU's pose at every sample since the start of the sweep, for de-skewing
    const poseLog = [];
    let lastSweepT = 0;
    for (let k = 0; k <= n; k++) {
      const t = k * o.dt;
      const p = path(t), th = heading(t), w = rate(t), a = acc(t), v = vel(t);
      truth.push({ t, pose: [p[0], p[1], th] });
      // the IMU reading: body-frame rate and specific force (no gravity in 2D)
      const c = Math.cos(th), s = Math.sin(th);
      const m = S.measure([0, 0, w], [c * a[0] + s * a[1], -s * a[0] + c * a[1], 0], 25 + 8 * (1 - Math.exp(-t / 30)));
      // integrate the IMU since the last sweep
      const wz = m.gyro[2], ab = m.acc;
      imuAcc.th += wz * o.dt;
      imuAcc.v = [imuAcc.v[0] + (Math.cos(imuAcc.th) * ab[0] - Math.sin(imuAcc.th) * ab[1]) * o.dt, imuAcc.v[1] + (Math.sin(imuAcc.th) * ab[0] + Math.cos(imuAcc.th) * ab[1]) * o.dt];
      imuAcc.p = [imuAcc.p[0] + imuAcc.v[0] * o.dt, imuAcc.p[1] + imuAcc.v[1] * o.dt];
      poseLog.push({ t, th: imuAcc.th, p: [imuAcc.p[0], imuAcc.p[1]] });
      if (k % every === 0 && k > 0) {
        // a sweep: each ray is cast at its own instant, then referred to the pose at the
        // start of the sweep - so the motion during the sweep distorts it. Each point also
        // remembers when it was measured, relative to the start of the sweep.
        const sweep = [], sweepT = [];
        for (let r = 0; r < LIDAR.nRays; r++) {
          const dtR = r / LIDAR.nRays / LIDAR.sweepHz, tr = lastSweepT + dtR, pr = path(tr), thr = heading(tr), ang = r / LIDAR.nRays * TAU;
          const hit = castRay(pr, [Math.cos(thr + ang), Math.sin(thr + ang)], LIDAR.range);
          if (hit) {
            const dx = hit[0] - pr[0], dy = hit[1] - pr[1], ct = Math.cos(thr), st = Math.sin(thr);
            const nz = 1 + g() * LIDAR.noise / 3;
            sweep.push([(ct * dx + st * dy) * nz, (-st * dx + ct * dy) * nz]); sweepT.push(dtR);
          } else { sweep.push(null); sweepT.push(dtR); }
        }
        // The sweep is stamped at its END: each point is in the frame of the robot at
        // the instant its ray was fired, and the registration that fits it is the one
        // that holds at the last ray. (De-skewing is what moves the points into the
        // frame of the FIRST ray instead.)
        const truthPose = [p[0], p[1], th];
        const dtSweep = t - lastSweepT;
        // the IMU's pose over the sweep, relative to its start: what de-skewing needs
        const poseAt = tt => {
          const i0 = poseLog.findIndex(e => e.t >= lastSweepT - o.dt / 2);
          if (i0 < 0) return { th: 0, p: [0, 0] };
          const a = poseLog[i0];
          let j = i0; while (j < poseLog.length - 1 && poseLog[j + 1].t <= tt) j++;
          const b = poseLog[Math.min(poseLog.length - 1, j + 1)], f = clamp((tt - poseLog[j].t) / Math.max(1e-9, b.t - poseLog[j].t));
          const pj = poseLog[j];
          return { th: (pj.th + (b.th - pj.th) * f) - a.th, p: [pj.p[0] + (b.p[0] - pj.p[0]) * f - a.p[0], pj.p[1] + (b.p[1] - pj.p[1]) * f - a.p[1]] };
        };
        for (const name of ['still', 'const', 'imu', 'deskew']) {
          const e = est[name];
          let guess, pts = sweep;
          if (name === 'deskew') {
            // Undo the turn during the sweep, and only the turn. Every point was measured
            // in the robot's frame at its own instant; turning that frame by the angle the
            // robot had turned by then brings the sweep onto one frame. The translation
            // during the sweep is left alone on purpose: the gyro's integral over 100 ms is
            // close to exact, where the accelerometer's starts from an estimated velocity
            // and is the less accurate one. That leaves a residual that grows with speed -
            // up to 46 cm of travel in a sweep on the fast lap, a wall 7 cm out instead of
            // 27 - which is why the deskew estimator registers no better than imu at the
            // end of the fast lap, and why the residual it reports is the smaller.
            pts = sweep.map((q, r) => {
              if (!q) return null;
              const rel = poseAt(lastSweepT + sweepT[r]), c = Math.cos(rel.th), s = Math.sin(rel.th);
              // q is in the frame of the ray's instant, which is turned by rel.th from the
              // frame of the start; the same point in the frame of the start is R(rel.th) q
              return [c * q[0] - s * q[1], s * q[0] + c * q[1]];
            });
          }
          if (!e.last) guess = truthPose.slice();                      // the first sweep: start at the truth for all three
          else if (name === 'still') guess = e.last.slice();
          else if (name === 'const') guess = e.prev ? [e.last[0] + (e.last[0] - e.prev[0]) * dtSweep / e.dt, e.last[1] + (e.last[1] - e.prev[1]) * dtSweep / e.dt, e.last[2] + (e.last[2] - e.prev[2]) * dtSweep / e.dt] : e.last.slice();
          else {
            // the IMU's integral over the sweep, on top of the last registered pose
            guess = [e.last[0] + (imuAcc.p[0] - e.anchor[0]), e.last[1] + (imuAcc.p[1] - e.anchor[1]), e.last[2] + (imuAcc.th - e.anchorTh)];
          }
          const r = icp(pts, guess);
          const err = Math.hypot(r.pose[0] - truthPose[0], r.pose[1] - truthPose[1]);
          e.results.push({ t, guess: guess.slice(), pose: r.pose.slice(), residual: r.residual, iters: r.iters, err, errTh: Math.abs(wrapPi(r.pose[2] - truthPose[2])), guessErr: Math.hypot(guess[0] - truthPose[0], guess[1] - truthPose[1]) });
          e.traj.push({ t, pose: r.pose.slice(), err });
          e.prev = e.last; e.last = r.pose.slice(); e.dt = dtSweep;
        }
        // The IMU's integration is re-anchored on the pose its own registration found: its
        // heading and position are set to that pose, and only the velocity is carried
        // across (estimated from the last two poses). Left to run on its own the
        // integration would carry the gyro bias into the heading - a degree a second,
        // forty degrees after twenty - and turn every displacement it predicts by that
        // much. With both the integration and its anchor reset together, the next guess is
        // last pose + (integration - anchor) = last pose + the displacement over the sweep.
        const lastImu = est.imu.last;
        imuAcc.th = lastImu[2]; imuAcc.p = [lastImu[0], lastImu[1]];
        imuAcc.v = est.imu.prev ? [(lastImu[0] - est.imu.prev[0]) / dtSweep, (lastImu[1] - est.imu.prev[1]) / dtSweep] : [0, 0];
        est.imu.anchor = [imuAcc.p[0], imuAcc.p[1]]; est.imu.anchorTh = imuAcc.th;
        est.deskew.anchor = [imuAcc.p[0], imuAcc.p[1]]; est.deskew.anchorTh = imuAcc.th;
        sweeps.push({ t, sweep, sweepT, pose: truthPose });
        poseLog.length = 0;
        poseLog.push({ t, th: imuAcc.th, p: [imuAcc.p[0], imuAcc.p[1]] });
        lastSweepT = t;
      }
    }
    const F = {};
    for (const name of ['still', 'const', 'imu', 'deskew']) {
      const R = est[name].results, R1 = R.slice(1);                     // the first sweep starts at the truth for all
      F[name] = {
        meanGuess: R1.reduce((s, r) => s + r.guessErr, 0) / R1.length,
        maxGuess: Math.max(...R1.map(r => r.guessErr)),
        meanErr: R1.reduce((s, r) => s + r.err, 0) / R1.length,
        maxErr: Math.max(...R1.map(r => r.err)),
        failed: R1.filter(r => r.err > 0.20).length,
        maxIter: R1.filter(r => r.iters >= LIDAR.maxIt).length,
        meanIters: R1.reduce((s, r) => s + r.iters, 0) / R1.length,
        finalErr: R[R.length - 1].err,
      };
    }
    let travel = 0;
    for (let i = 1; i < truth.length; i++) travel += Math.hypot(truth[i].pose[0] - truth[i - 1].pose[0], truth[i].pose[1] - truth[i - 1].pose[1]);
    // the turn and the travel during each sweep: what de-skewing has to undo
    let maxTurn = 0;
    const sweepTurn = sweeps.map(sw => { const d = Math.abs(wrapPi(heading(sw.t) - heading(sw.t - 1 / LIDAR.sweepHz))); maxTurn = Math.max(maxTurn, d); return d; });
    return { dt: o.dt, T: o.T, truth, sweeps, est, path, heading, world: LIDAR_WORLD,
             figures: Object.assign(F, { n: est.imu.results.length - 1, sweepTime: 1 / LIDAR.sweepHz, travel,
                                         speed: travel / o.T, perSweep: travel / (o.T * LIDAR.sweepHz), maxTurn, sweepTurn,
                                         resid: { imu: (() => { const R = est.imu.results.slice(1); return R.reduce((s, r) => s + r.residual, 0) / R.length; })(),
                                                  deskew: (() => { const R = est.deskew.results.slice(1); return R.reduce((s, r) => s + r.residual, 0) / R.length; })() } }) };
  }

  // --- 4c. odometry with the filter: the IMU propagates, position fixes correct. Both
  //         grades, three rates, and no update at all.
  function odometry(o) {
    o = Object.assign({ T: FLIGHT.T, dt: 1 / 200 }, o);
    const flight = simulateFlight({ dt: 1 / 400, T: o.T, wind: true });
    const imuc = simulateIMU(flight, 'consumer', { dt: o.dt, T: o.T, seed: 21 });
    const imut = simulateIMU(flight, 'tactical', { dt: o.dt, T: o.T, seed: 22 });
    const none = { gyro: [0, 0, 0], acc: [0, 0, 0] };
    return {
      flight, imuc, imut,
      eskfC: runESKF(imuc, { posNoise: 0.10, posRate: 10, bias0: none }),
      eskfT: runESKF(imut, { posNoise: 0.10, posRate: 10, bias0: none, seed: 78 }),
      eskfNoUp: runESKF(imuc, { useUpdates: false, bias0: none }),
      eskfNoUpT: runESKF(imut, { useUpdates: false, bias0: none }),
      eskfSlow: runESKF(imuc, { posNoise: 0.10, posRate: 2, bias0: none, seed: 79 }),
      eskfFast: runESKF(imuc, { posNoise: 0.10, posRate: 50, bias0: none, seed: 80 }),
    };
  }

  // ================================================================ everything the film needs
  function buildAll() {
    const out = {};
    out.flight = simulateFlight({ dt: 1 / 400, T: FLIGHT.T, wind: true });
    out.flightStill = simulateFlight({ dt: 1 / 400, T: FLIGHT.T, wind: false });
    // the same flight, measured by two grades of sensor
    out.imu = simulateIMU(out.flight, 'consumer', { dt: 1 / 200, seed: 11 });
    out.imuT = simulateIMU(out.flight, 'tactical', { dt: 1 / 200, seed: 12 });
    // the bench
    out.static = attitudeStatic({ dt: 1 / 200, T: 20, seed: 5 });
    // integration, and the filter
    out.integ = integrate(out.imu, { R0: out.flight.R[0], v0: out.flight.v[0], p0: out.flight.p[0] });
    out.integT = integrate(out.imuT, { R0: out.flight.R[0], v0: out.flight.v[0], p0: out.flight.p[0] });
    const none = { gyro: [0, 0, 0], acc: [0, 0, 0] };
    // the filter, in the four configurations the film compares: nothing, position fixes,
    // position fixes slowly, and position with a visual attitude fix
    out.eskf = runESKF(out.imu, { posNoise: 0.10, posRate: 10, bias0: none });
    out.eskfNoUp = runESKF(out.imu, { useUpdates: false, bias0: none });
    out.eskfSlow = runESKF(out.imu, { posNoise: 0.10, posRate: 2, bias0: none, seed: 79 });
    out.eskfFast = runESKF(out.imu, { posNoise: 0.10, posRate: 50, bias0: none, seed: 80 });
    out.eskfAtt = runESKF(out.imu, { posNoise: 0.10, posRate: 30, attNoise: 0.3 * D2R, attRate: 30, bias0: none, seed: 81 });
    out.eskfT = runESKF(out.imuT, { posNoise: 0.10, posRate: 10, bias0: none, seed: 78 });
    // the applications. The rate loop with the gyro as it is, dead, noisy, sampled at
    // 50 Hz, and late by a range of delays - the last one is the sweep the film plots.
    out.fly = { live: flyWithGyro({ gyro: 'live' }), dead: flyWithGyro({ gyro: 'dead' }), noisy: flyWithGyro({ gyro: 'noisy' }), slow: flyWithGyro({ gyro: 'slow' }) };
    out.fly.delaySweep = [0, 10, 20, 30, 35, 40, 45, 50, 55, 60, 70, 80].map(ms => flyWithGyro({ delay: ms / 1000 }));
    out.fly.noiseSweep = [0, 0.1, 0.3, 0.6, 1.5, 3, 6].map(arw => flyWithGyro({ noise: arw * D2R / Math.sqrt(1 / 400) }));
    out.lidar = { slow: lidarOdometry({ T: 20 }), fast: lidarOdometry({ T: 4 }), mid: lidarOdometry({ T: 6 }) };
    // preintegration over windows of 0.1, 0.5 and 1 s, and the bias correction without reintegrating
    out.pre = { s10: preintegrate(out.imu, 1600, 1620), s50: preintegrate(out.imu, 1600, 1700), s100: preintegrate(out.imu, 1600, 1800) };
    const i0 = 1600, i1 = 1700;
    const dbg = out.imu.biasG[i0], dba = out.imu.biasA[i0];
    const base = preintegrate(out.imu, i0, i1, [0, 0, 0], [0, 0, 0]);
    const exact = preintegrate(out.imu, i0, i1, dbg, dba);
    const lin = (M, d) => mulM(M, d, 3, 3);
    out.pre.fix = { i0, i1, dt: base.dt, base, exact, dbg, dba,
                    dvLin: add(base.dv, add(lin(base.Jv, dbg), lin(base.Ja, dba))),
                    dpLin: add(base.dp, add(lin(base.Jp, dbg), lin(base.Jpa, dba))) };
    // a few figures the scenes put on the screen, so that they are computed once
    const mean = (arr, a, b) => { const at = s => Math.round(s / out.imu.dt); let s = 0, c = 0; for (let k = at(a); k < at(b); k++) { s += arr[k]; c++; } return s / c; };
    const errAt = (I, s) => norm(sub(I.p[Math.round(s / out.imu.dt)], out.flight.p[Math.round(s * 400)]));
    out.figures = {
      drift: { consumer: [errAt(out.integ, 3), errAt(out.integ, 10), errAt(out.integ, 21.9)], tactical: [errAt(out.integT, 3), errAt(out.integT, 10), errAt(out.integT, 21.9)] },
      filter: { none: mean(out.eskfNoUp.pErr, 4, 22), pos2: mean(out.eskfSlow.pErr, 4, 22), pos10: mean(out.eskf.pErr, 4, 22), pos50: mean(out.eskfFast.pErr, 4, 22), withAtt: mean(out.eskfAtt.pErr, 4, 22) },
      attitudeAtEnd: { none: out.eskfNoUp.attErr[out.eskfNoUp.attErr.length - 1], pos: out.eskf.attErr[out.eskf.attErr.length - 1], withAtt: out.eskfAtt.attErr[out.eskfAtt.attErr.length - 1] },
      fly: { live: out.fly.live.rms, dead: out.fly.dead.rms, noisy: out.fly.noisy.rms, slow: out.fly.slow.rms },
      lidar: { slow: out.lidar.slow.figures, fast: out.lidar.fast.figures, mid: out.lidar.mid.figures },
    };
    return out;
  }

  return { G, D2R, TAU, v3, add, sub, scl, dot, cross, norm, unit, mix, clamp, wrapPi,
    I3, hat, rotFromRV, rvOf, mulv, mulvt, transp, mulR, euler, rotFromEuler, ortho, qFromRV, qMul, qNorm, qRot, qInv, rotFromQ,
    rng32, gaussGen, markov, mat, mm, mt, madd, sclM, mulM, eye, sym, msolve, D, rich,
    FLIGHT, PATH, GRADE, LIDAR, LIDAR_WORLD, simulateFlight, Sensor, simulateIMU, attitudeStatic, integrate, preintegrate, runESKF, flyWithGyro, castRay, icp, lidarOdometry, odometry, buildAll };
})();
if (typeof module !== 'undefined') module.exports = IMU;
