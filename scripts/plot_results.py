#!/usr/bin/env python3
"""Validation plots: attitude-error convergence, angular-rate convergence, control torque / wheel commands.

usage: plot_results.py out_dir run1.csv[:label] [run2.csv[:label] ...]
Every CSV is produced by mission_computer (or scripts/reference_sim.py); the first run is the primary one.
"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def load(arg):
    path, _, label = arg.partition(':')
    d = np.genfromtxt(path, delimiter=',', names=True)
    return d, (label or os.path.basename(path))

def err_angle_deg(d):  # total rotation angle of the error quaternion
    v = np.c_[d['eqx'], d['eqy'], d['eqz']]
    return np.degrees(2 * np.arctan2(np.linalg.norm(v, axis=1), np.abs(d['eqw'])))

def main():
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    runs = [load(a) for a in sys.argv[2:]]
    sty = ['-', '--', ':']
    cmd = np.array([30, 50, 70.])

    fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    for i, (d, lab) in enumerate(runs):
        ax[0].plot(d['t'], err_angle_deg(d), sty[i % 3], label=lab)
        for k, c in enumerate(['yaw_deg', 'pitch_deg', 'roll_deg']):
            ax[1].plot(d['t'], d[c] - cmd[k], sty[i % 3], color=f'C{k}', label=f'{lab}: {c[:-4]} err' if i == 0 else None)
        for k, c in enumerate(['eqx', 'eqy', 'eqz']):
            ax[2].plot(d['t'], d[c], sty[i % 3], color=f'C{k}', label=f'{lab}: {c}' if i == 0 else None)
    ax[0].set_ylabel('error angle [deg]'); ax[0].set_yscale('log'); ax[0].set_title('Attitude error convergence (q_err = q_c^-1 ⊗ q_meas)')
    ax[1].set_ylabel('Euler error [deg]'); ax[2].set_ylabel('q_err vector part'); ax[2].set_xlabel('time [s]')
    for a in ax: a.grid(alpha=.3); a.legend(fontsize=8, ncol=2)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'attitude_error.png'), dpi=130); plt.close(fig)

    fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for i, (d, lab) in enumerate(runs):
        for k, c in enumerate(['wx', 'wy', 'wz']):
            ax[0].plot(d['t'], np.degrees(d[c]), sty[i % 3], color=f'C{k}', label=f'{lab}: {c}' if i == 0 else None)
        ax[1].plot(d['t'], np.degrees(np.linalg.norm(np.c_[d['wx'], d['wy'], d['wz']], axis=1)), sty[i % 3], label=lab)
    ax[0].set_ylabel('body rate [deg/s]'); ax[0].set_title('Angular-rate convergence')
    ax[1].set_ylabel('|w| [deg/s]'); ax[1].set_yscale('log'); ax[1].set_xlabel('time [s]')
    for a in ax: a.grid(alpha=.3); a.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'angular_rate.png'), dpi=130); plt.close(fig)

    fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    for i, (d, lab) in enumerate(runs):
        for k, c in enumerate(['tx', 'ty', 'tz']):
            ax[0].plot(d['t'], d[c], sty[i % 3], color=f'C{k}', label=f'{lab}: {c}' if i == 0 else None)
        for k in range(4):
            ax[1].plot(d['t'], d[f'wt{k+1}'], sty[i % 3], color=f'C{k}', label=f'{lab}: wheel {k+1}' if i == 0 else None)
            ax[2].plot(d['t'], d[f'wr{k+1}'], sty[i % 3], color=f'C{k}', label=f'{lab}: wheel {k+1}' if i == 0 else None)
    ax[0].set_ylabel('tau_cmd [N m]'); ax[0].set_title('Control torque and reaction-wheel commands')
    ax[1].set_ylabel('wheel torque [N m]'); ax[2].set_ylabel('wheel rate [rad/s]'); ax[2].set_xlabel('time [s]')
    for a in ax: a.grid(alpha=.3); a.legend(fontsize=8, ncol=2)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'control_torque.png'), dpi=130); plt.close(fig)

    d, lab = runs[0]
    e = err_angle_deg(d); w = np.degrees(np.linalg.norm(np.c_[d['wx'], d['wy'], d['wz']], axis=1))
    def settle(sig, thr):
        idx = np.where(sig > thr)[0]
        return 0.0 if len(idx) == 0 else d['t'][min(idx[-1] + 1, len(sig) - 1)]
    print(f'[{lab}] final error angle {e[-1]:.4f} deg | final |w| {w[-1]:.5f} deg/s | peak |tau| {np.abs(np.c_[d["tx"], d["ty"], d["tz"]]).max():.4f} N m')
    print(f'[{lab}] stays within 1 deg after t={settle(e, 1.0):.1f}s, within 0.1 deg after t={settle(e, 0.1):.1f}s; RMS(last 20 s) = {np.sqrt(np.mean(e[-2000:]**2)):.4f} deg')

if __name__ == '__main__':
    main()
