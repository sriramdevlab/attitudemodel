#!/usr/bin/env python3
"""Compare a mission_computer CSV against a Simulink log exported by export_simulink_logs.m.

  1) python compare_with_simulink.py make-noise simulink_log.csv noise.csv
        -> extracts the 10 Hz noise sequence Simulink actually used (so both sides see identical noise)
  2) ./mission_computer --noise-file noise.csv --out cpp.csv
  3) python compare_with_simulink.py compare simulink_log.csv cpp.csv [plot.png]

simulink_log.csv columns: t, qx,qy,qz,qw, wx,wy,wz, mqx,mqy,mqz,mqw, mwx,mwy,mwz, tx,ty,tz, n1,n2,n3
(variable-step; linearly interpolated onto the C++ 100 Hz grid, noise/measurements zero-order-held).
"""
import sys
import numpy as np

def load(p):
    return np.genfromtxt(p, delimiter=',', names=True)

def make_noise(log, out, ts=0.1):
    s = load(log)
    n_samples = int(s['t'][-1] / ts)
    rows = []
    for k in range(n_samples + 1):
        i = np.searchsorted(s['t'], k * ts + 1e-9, side='right') - 1     # value held after the sample hit
        nz = [s['n1'][i], s['n2'][i], s['n3'][i]]
        rows.append(nz + nz)                                              # same vector feeds quaternion and rates
    np.savetxt(out, np.array(rows), delimiter=',', fmt='%.12e')
    print(f'wrote {out}: {len(rows)} samples')

def compare(log, cpp, plot=None):
    s, c = load(log), load(cpp)
    t = c['t']
    def itp(name):  return np.interp(t, s['t'], s[name])
    pairs = [('qx', 'qx'), ('qy', 'qy'), ('qz', 'qz'), ('qw', 'qw'), ('wx', 'wx'), ('wy', 'wy'), ('wz', 'wz'),
             ('tx', 'tx'), ('ty', 'ty'), ('tz', 'tz')]
    print(f'{"signal":8s}{"max|err|":>12s}{"RMS err":>12s}{"RMS ref":>12s}{"rel RMS":>10s}')
    for a, b in pairs:
        ref = itp(a); d = c[b] - ref
        # quaternion sign ambiguity: q and -q are the same attitude
        if a.startswith('q'):
            pass
        rms = np.sqrt(np.mean(d ** 2)); rr = np.sqrt(np.mean(ref ** 2))
        print(f'{a:8s}{np.abs(d).max():12.3e}{rms:12.3e}{rr:12.3e}{rms / max(rr, 1e-30):10.2%}')
    if plot:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
        for k, n in enumerate(['qx', 'qy', 'qz']): ax[0].plot(s['t'], s[n], color=f'C{k}', label=f'Simulink {n}'); ax[0].plot(t, c[n], 'k:', lw=1)
        for k, n in enumerate(['wx', 'wy', 'wz']): ax[1].plot(s['t'], s[n], color=f'C{k}', label=f'Simulink {n}'); ax[1].plot(t, c[n], 'k:', lw=1)
        for k, n in enumerate(['tx', 'ty', 'tz']): ax[2].plot(s['t'], s[n], color=f'C{k}', label=f'Simulink {n}'); ax[2].plot(t, c[n], 'k:', lw=1)
        ax[0].set_title('Simulink (colour) vs C++ (black dotted)')
        for a in ax: a.grid(alpha=.3); a.legend(fontsize=8)
        fig.savefig(plot, dpi=130)

if __name__ == '__main__':
    if len(sys.argv) >= 4 and sys.argv[1] == 'make-noise': make_noise(sys.argv[2], sys.argv[3])
    elif len(sys.argv) >= 4 and sys.argv[1] == 'compare': compare(sys.argv[2], sys.argv[3], sys.argv[4] if len(sys.argv) > 4 else None)
    else: print(__doc__)
