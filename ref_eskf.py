"""The same experiment in NumPy: is it the filter, or the setup?

The reference follows Sola's paper exactly, in the local error convention, with the
injection that goes with it. If this one diverges on the same data, the trouble is in the
data or the tuning; if it does not, the trouble is in the JavaScript.
"""
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
G = 9.80665


def hat(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def expso3(w):
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3) + hat(w)
    k = w / th
    return np.eye(3) + math.sin(th) * hat(k) + (1 - math.cos(th)) * hat(k) @ hat(k)


def logso3(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    th = math.acos(c)
    if th < 1e-12:
        return np.zeros(3)
    return th / (2 * math.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def load():
    node = os.environ.get('NODE') or r'C:\Users\Polaris\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\node\bin\node.exe'
    js = r"""
const fs = require('fs');
const IMU = new Function(fs.readFileSync('imu-core.js', 'utf8') + '\nreturn IMU;')();
const fl = IMU.simulateFlight({ dt: 1 / 400, T: 22, wind: true });
const out = {};
for (const [name, grade, seed] of [['consumer', 'consumer', 11], ['tactical', 'tactical', 12]]) {
  const imu = IMU.simulateIMU(fl, grade, { dt: 1 / 200, seed });
  out[name] = { dt: imu.dt, gyro: imu.gyro, acc: imu.acc, biasG: imu.biasG, biasA: imu.biasA,
                grade: { arw: imu.grade.gyroARW, vrw: imu.grade.accVRW, gbd: imu.grade.gyroBiasDrift, abd: imu.grade.accBiasDrift },
                R0: fl.R[0], v0: fl.v[0], p0: fl.p[0], truth: { t: Array.from(fl.t), p: fl.p, R: fl.R } };
}
process.stdout.write(JSON.stringify(out));
"""
    r = subprocess.run([node, '-e', js], cwd=HERE, capture_output=True, text=True, encoding='utf-8')
    if r.returncode != 0:
        sys.exit(r.stderr[-3000:])
    return json.loads(r.stdout)


def eskf(d, rate, seed, att_noise=None, freeze_bias=False, truth_bias=False):
    dt, n = d['dt'], len(d['gyro'])
    R = np.array(d['R0'], float).reshape(3, 3)
    v, p = np.array(d['v0'], float), np.array(d['p0'], float)
    if truth_bias:
        bg, ba = np.array(d['biasG'][0], float), np.array(d['biasA'][0], float)
    else:
        bg, ba = np.zeros(3), np.zeros(3)
    pb = 0.0 if freeze_bias else 1e-4
    P = np.diag([0.01] * 6 + [1e-4] * 3 + [pb] * 3 + [pb * 10] * 3)
    qb = 0.0 if freeze_bias else 1.0
    Q = np.diag([0, 0, 0] + [d['grade']['vrw'] ** 2] * 3 + [d['grade']['arw'] ** 2] * 3 + [qb * d['grade']['gbd'] ** 2 / 300] * 3 + [qb * d['grade']['abd'] ** 2 / 300] * 3)
    every = max(1, round(1 / (rate * dt)))
    truth_p = np.array(d['truth']['p'], float)
    truth_R = np.array(d['truth']['R'], float).reshape(-1, 3, 3)
    step = d['truth']['t'][1] - d['truth']['t'][0]
    rng = np.random.default_rng(seed)
    out = {'pErr': [], 'attErr': [], 'inside': []}
    for k in range(n):
        i = min(len(truth_p) - 1, int(round(k * dt / step)))
        w = np.array(d['gyro'][k]) - bg
        a = np.array(d['acc'][k]) - ba
        Rn = expso3(w * dt) @ R
        acc_w = Rn @ a + np.array([0, 0, -G])
        vn = v + acc_w * dt
        pn = p + v * dt + 0.5 * acc_w * dt * dt
        Fx = np.eye(15)
        Fx[0:3, 3:6] = np.eye(3) * dt
        Fx[3:6, 6:9] = -Rn @ hat(a) * dt
        Fx[3:6, 12:15] = -Rn * dt
        Fx[6:9, 6:9] = np.eye(3) - hat(w) * dt
        Fx[6:9, 9:12] = -Rn * dt
        P = Fx @ P @ Fx.T + Q * dt
        R, v, p = Rn, vn, pn
        if k % every == 0:
            z = truth_p[i] + rng.normal(0, 0.10, 3)
            H = np.zeros((3, 15)); H[:, 0:3] = np.eye(3)
            S = H @ P @ H.T + np.eye(3) * 0.10 ** 2
            K = P @ H.T @ np.linalg.inv(S)
            dx = K @ (z - p)
            p = p + dx[0:3]; v = v + dx[3:6]
            R = R @ expso3(dx[6:9])                      # the local convention: R_true = R_nom Exp(dth)
            bg = bg + dx[9:12]; ba = ba + dx[12:15]
            A = np.eye(15) - K @ H
            P = A @ P @ A.T + K @ (np.eye(3) * 0.10 ** 2) @ K.T
        if att_noise is not None and k % every == 0:
            zR = truth_R[i] @ expso3(rng.normal(0, att_noise, 3))
            r = logso3(R.T @ zR)                          # the local residual
            H = np.zeros((3, 15)); H[:, 6:9] = np.eye(3)
            S = H @ P @ H.T + np.eye(3) * att_noise ** 2
            K = P @ H.T @ np.linalg.inv(S)
            dx = K @ r
            v = v + dx[3:6]
            R = R @ expso3(dx[6:9])
            bg = bg + dx[9:12]; ba = ba + dx[12:15]
            p = p + dx[0:3]
            A = np.eye(15) - K @ H
            P = A @ P @ A.T + K @ (np.eye(3) * att_noise ** 2) @ K.T
        out['pErr'].append(float(np.linalg.norm(p - truth_p[i])))
        out['attErr'].append(float(np.linalg.norm(logso3(truth_R[i].T @ R))))
        out['inside'].append(float(np.linalg.norm(p - truth_p[i]) < 3 * math.sqrt(P[0, 0] + P[1, 1] + P[2, 2])))
    return out


if __name__ == '__main__':
    import json
    d = load()
    D = 180 / math.pi
    m = lambda arr, a, b: float(np.mean(arr[round(a / 0.005):round(b / 0.005)]))
    for name in ('consumer', 'tactical'):
        print(name)
        for label, kw in [('position only', {}), ('position + attitude 1 deg', {'att_noise': 1 / D}), ('position + attitude 0.3 deg', {'att_noise': 0.3 / D}),
                          ('position, biases frozen at the truth', {'freeze_bias': True, 'truth_bias': True}), ('nothing', {'rate': 0.0001})]:
            o = dict(rate=10, seed=77)
            o.update(kw)
            e = eskf(d[name], **o)
            print(f"   {label:40s} 2-6 s {m(e['pErr'], 2, 6):.3f} m ({100 * m(e['inside'], 2, 6):3.0f} % in 3s)   16-22 s {m(e['pErr'], 16, 22):7.3f} m ({100 * m(e['inside'], 16, 22):3.0f} % in 3s)   attitude error at the end {e['attErr'][-1] * D:6.2f} deg")
