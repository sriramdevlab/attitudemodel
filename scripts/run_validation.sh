#!/usr/bin/env bash
# One-shot validation: build, unit test, run the C code for both noise modes with replayed noise,
# compare against the independent Python reference and regenerate the plots in docs/.
set -euo pipefail
cd "$(dirname "$0")/.."
make -s all float embedded-check
make -s test
for mode in simulink spec; do
  python3 scripts/reference_sim.py --mode $mode --out build_out/ref_$mode.csv --noise-out build_out/noise_$mode.csv | tail -2
  build_out/mission_computer --config config/default.cfg --noise-mode $mode --noise-file build_out/noise_$mode.csv --out build_out/c_$mode.csv | tail -2
  build_out/mission_computer_f32 --config config/default.cfg --noise-mode $mode --noise-file build_out/noise_$mode.csv --out build_out/c_${mode}_f32.csv >/dev/null
  python3 - <<PY
import numpy as np
L=lambda p:np.genfromtxt(p,delimiter=',',names=True)
a=L('build_out/c_$mode.csv'); b=L('build_out/ref_$mode.csv'); f=L('build_out/c_${mode}_f32.csv')
cols=['qx','qy','qz','qw','wx','wy','wz','tx','ty','tz']
print('[$mode] C(f64) vs reference max|diff|:', max(np.abs(a[c]-b[c]).max() for c in cols))
print('[$mode] C(f32) vs C(f64)   max|diff|:', max(np.abs(f[c]-a[c]).max() for c in cols))
PY
  d=docs/figures_$mode; [ $mode = simulink ] && d=docs/figures
  python3 scripts/plot_results.py $d build_out/c_$mode.csv:"C (noise=$mode)" build_out/ref_$mode.csv:"Python reference"
done
