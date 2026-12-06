#!/usr/bin/env python3
"""Independent NumPy/SciPy re-implementation of the decoded Simulink model.

Purpose: cross-check the C++ port when MATLAB is unavailable. Uses the same ZOH
multi-rate timing as the C++ code but a tight-tolerance adaptive integrator and
scipy's CARE solver, so any mismatch isolates bugs in the C++ port.
Writes the noise sequence it used so the C++ run can replay it exactly.
Noise file columns: att_noise_x,y,z, rate_noise_x,y,z  (one row per 10 Hz sample).
"""
import argparse
import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import solve_continuous_are

D2R = np.pi / 180
J = np.array([[2.1, 0, 0.01], [0, 2.3, -0.03], [0.01, -0.03, 1.72]])
JW = 0.00042
HDR = ('t,qx,qy,qz,qw,yaw_deg,pitch_deg,roll_deg,wx,wy,wz,mqx,mqy,mqz,mqw,mwx,mwy,mwz,'
       'eqx,eqy,eqz,eqw,tx,ty,tz,wt1,wt2,wt3,wt4,wr1,wr2,wr3,wr4,wh1,wh2,wh3,wh4')


def eul2quat_zyx(e):
    cz, cy, cx = np.cos(e / 2)
    sz, sy, sx = np.sin(e / 2)
    w = cz * cy * cx + sz * sy * sx
    x = cz * cy * sx - sz * sy * cx
    y = cz * sy * cx + sz * cy * sx
    z = sz * cy * cx - cz * sy * sx
    return np.array([x, y, z, w])


def qmul(a, b):
    av, a4, bv, b4 = a[:3], a[3], b[:3], b[3]
    return np.r_[a4 * bv + b4 * av + np.cross(av, bv), a4 * b4 - av @ bv]


def omega(w):
    return np.array([[0, w[2], -w[1], w[0]], [-w[2], 0, w[0], w[1]],
                     [w[1], -w[0], 0, w[2]], [-w[0], -w[1], -w[2], 0]])


def dcm(q):
    q1, q2, q3, q4 = q
    return np.array([[q1*q1-q2*q2-q3*q3+q4*q4, 2*(q1*q2+q3*q4), 2*(q1*q3-q2*q4)],
                     [2*(q1*q2-q3*q4), -q1*q1+q2*q2-q3*q3+q4*q4, 2*(q2*q3+q1*q4)],
                     [2*(q1*q3+q2*q4), 2*(q2*q3-q1*q4), -q1*q1-q2*q2+q3*q3+q4*q4]])


def quat2eul(q):
    x, y, z, w = q
    return np.array([np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
                     np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
                     np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))])


def gain():
    Q = 1e-2 * np.eye(6)
    R = 10 * np.eye(3)
    A = np.zeros((6, 6))
    A[:3, 3:] = .5 * np.eye(3)
    B = np.vstack([np.zeros((3, 3)), np.linalg.inv(J)])
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def run(tend=200.0, noise_mode='simulink', seed=23341):
    K = gain()
    dt = .01
    n = int(round(tend / dt))
    rng = np.random.default_rng(seed)
    Winv = np.linalg.inv(JW * np.eye(4))
    qc = eul2quat_zyx(np.array([30, 50, 70]) * D2R)
    y = np.r_[eul2quat_zyx(np.zeros(3)), np.array([15, -15, 15]) * D2R]
    Om = np.zeros(4)
    c, s, cb, sb = np.cos(45.), np.sin(45.), np.cos(35.264), np.sin(35.264)  # Inputs.m: radians!
    W = np.array([[c*cb, -s*cb, -c*cb, s*cb], [s*cb, c*cb, -s*cb, -c*cb], [sb, sb, sb, sb]])
    Wp = W.T @ np.linalg.inv(W @ W.T)
    rows, noises = [], []
    meas_q = meas_w = None
    tau = np.zeros(3)
    qe = np.zeros(4)
    for k in range(n + 1):
        t = k * dt
        qn = y[:4] / np.linalg.norm(y[:4])
        w = y[4:]
        if k % 10 == 0:
            if noise_mode == 'simulink':      # Band-Limited White Noise: var = Cov/Ts
                nz = rng.normal(size=3) * np.sqrt(1e-4 / 0.1)
                nq, nw = nz, nz               # same vector feeds quaternion and rates
                mq = qn + np.r_[0, nz]        # (sic) [0;noise] -> hits q2,q3,q4
                mq = mq / np.linalg.norm(mq)
                mw = w + nz
            else:                             # assignment spec: independent, 0.01 deg, 0.01 deg/s
                nq = rng.normal(size=3) * 0.01 * D2R
                nw = rng.normal(size=3) * 0.01 * D2R
                dq = np.r_[nq / 2, 1]
                mq = qmul(qn, dq / np.linalg.norm(dq))
                mw = w + nw
            noises.append(np.r_[nq, nw])
            meas_q, meas_w = mq, mw
        if k % 5 == 0:
            qinv = qc * np.array([-1, -1, -1, 1])
            qe = qmul(qinv, meas_q)
            tau = -K @ np.r_[qe[:3], meas_w]
        wp = Wp @ tau
        rows.append(np.r_[t, qn, np.degrees(quat2eul(qn)), w, meas_q, meas_w, qe, tau, wp, Om, JW * Om])
        d_s = 1e-6 * np.sin(0.1 * (k // 10) * 0.1)
        dEci = np.array([d_s] * 3)

        def f(_, yy, tau=tau, dEci=dEci):
            q = yy[:4] / np.linalg.norm(yy[:4])
            ww = yy[4:]
            Td = dcm(q) @ dEci
            wd = np.linalg.solve(J, tau + Td + np.cross(J @ ww, -ww))
            return np.r_[.5 * omega(ww) @ q, wd]

        y = solve_ivp(f, (t, t + dt), y, method='DOP853', rtol=1e-11, atol=1e-13).y[:, -1]
        Om = Om + dt * (-Winv @ wp)
    return np.array(rows), np.array(noises), K


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', default='simulink', choices=['simulink', 'spec'])
    ap.add_argument('--out', default='ref.csv')
    ap.add_argument('--noise-out', default='noise.csv')
    a = ap.parse_args()
    rows, noises, K = run(noise_mode=a.mode)
    np.savetxt(a.out, rows, delimiter=',', header=HDR, comments='', fmt='%.12e')
    np.savetxt(a.noise_out, noises, delimiter=',', fmt='%.12e')
    np.set_printoptions(precision=6, suppress=True, linewidth=150)
    print('K =\n', K)
    print('final euler err (deg):', rows[-1][5:8] - np.array([30, 50, 70]))
    print('final |w| (deg/s):', np.degrees(np.linalg.norm(rows[-1][8:11])))
