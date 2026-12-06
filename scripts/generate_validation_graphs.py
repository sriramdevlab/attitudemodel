#!/usr/bin/env python3
"""
Generate Part A validation plots from:
  simulink_log.csv
  build_out/mission_no_feedback.csv

Run from the mc_c project folder:
  python3 scripts/generate_validation_graphs.py

Outputs are written to validation_plots/:
  01_quaternion_comparison.png
  02_angular_rate_comparison.png
  03_control_torque_comparison.png
  04_attitude_error_convergence.png
  05_angular_rate_magnitude.png
  validation_metrics.txt

The attitude-error plot uses the C logger's eqx, eqy, eqz, eqw fields.
The torque comparison uses a zero-order hold for C torque at Simulink timestamps.
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path.cwd()
SIM_PATH = ROOT / "simulink_log.csv"
C_PATH = ROOT / "build_out" / "mission_no_feedback.csv"
OUT = ROOT / "validation_plots"
OUT.mkdir(exist_ok=True)

if not SIM_PATH.exists():
    raise SystemExit(f"Missing {SIM_PATH}. Run this script from the mc_c project folder.")
if not C_PATH.exists():
    raise SystemExit(f"Missing {C_PATH}. Run the no-feedback C simulation first.")

def load(path):
    data = np.genfromtxt(path, delimiter=",", names=True)
    if data.size == 0:
        raise SystemExit(f"No data found in {path}")
    return data

s = load(SIM_PATH)
c = load(C_PATH)
ts = np.asarray(s["t"])
tc = np.asarray(c["t"])

def interp_sim_to_c(name):
    return np.interp(tc, ts, s[name])

def c_held_at_sim_times(name):
    idx = np.searchsorted(tc, ts, side="right") - 1
    idx = np.clip(idx, 0, len(tc)-1)
    return c[name][idx]

def style_axis(ax, title, ylabel):
    ax.set_title(title, loc="left", fontweight="bold")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.28)
    ax.legend(frameon=False, ncol=2, fontsize=9)

# 1. Quaternion overlay
fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
for ax, name, label in zip(axes, ["qx","qy","qz","qw"], ["qₓ","qᵧ","q_z","q_w"]):
    ref = s[name]
    # Interpolate C values onto Simulink timestamps for visual comparison.
    cv = np.interp(ts, tc, c[name])
    # Account for equivalent q and -q representation at each sample.
    # The provided runs are already in the same sign convention; no sign flip expected.
    ax.plot(ts, ref, label="Simulink", linewidth=1.6)
    ax.plot(ts, cv, "--", label="C", linewidth=1.25)
    ax.set_ylabel(label)
    ax.grid(True, alpha=0.28)
axes[0].set_title("Attitude quaternion: Simulink vs C", loc="left", fontweight="bold")
axes[-1].set_xlabel("Time (s)")
axes[0].legend(frameon=False, ncol=2)
fig.tight_layout()
fig.savefig(OUT / "01_quaternion_comparison.png", dpi=180)
plt.close(fig)

# 2. Angular-rate overlay
fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
for ax, name, label in zip(axes, ["wx","wy","wz"], ["ωₓ (rad/s)","ωᵧ (rad/s)","ω_z (rad/s)"]):
    cv = np.interp(ts, tc, c[name])
    ax.plot(ts, s[name], label="Simulink", linewidth=1.6)
    ax.plot(ts, cv, "--", label="C", linewidth=1.25)
    ax.set_ylabel(label)
    ax.grid(True, alpha=0.28)
axes[0].set_title("Angular velocity: Simulink vs C", loc="left", fontweight="bold")
axes[-1].set_xlabel("Time (s)")
axes[0].legend(frameon=False, ncol=2)
fig.tight_layout()
fig.savefig(OUT / "02_angular_rate_comparison.png", dpi=180)
plt.close(fig)

# 3. Torque overlay; compare C held command at the Simulink timestamps.
fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
for ax, name, label in zip(axes, ["tx","ty","tz"], ["τₓ (N·m)","τᵧ (N·m)","τ_z (N·m)"]):
    cv = c_held_at_sim_times(name)
    ax.plot(ts, s[name], label="Simulink", linewidth=1.6)
    ax.step(ts, cv, where="post", label="C (zero-order hold)", linewidth=1.2, linestyle="--")
    ax.set_ylabel(label)
    ax.grid(True, alpha=0.28)
axes[0].set_title("Control torque: Simulink vs C (zero-order-hold alignment)", loc="left", fontweight="bold")
axes[-1].set_xlabel("Time (s)")
axes[0].legend(frameon=False, ncol=2)
fig.tight_layout()
fig.savefig(OUT / "03_control_torque_comparison.png", dpi=180)
plt.close(fig)

# 4. Attitude-error quaternion convergence from C logger fields.
eq_names = ["eqx","eqy","eqz","eqw"]
missing = [n for n in eq_names if n not in c.dtype.names]
if missing:
    raise SystemExit(f"C CSV is missing {missing}. Expected controller error quaternion columns eqx,eqy,eqz,eqw.")
eqv = np.sqrt(c["eqx"]**2 + c["eqy"]**2 + c["eqz"]**2)
eqw = np.abs(c["eqw"])
att_err_deg = np.degrees(2.0 * np.arctan2(eqv, np.maximum(eqw, 1e-15)))
fig, ax = plt.subplots(figsize=(10, 4.8))
ax.plot(tc, att_err_deg, linewidth=1.5, label="C controller quaternion error")
style_axis(ax, "Attitude-error convergence (C controller error quaternion)", "Error angle (deg)")
fig.tight_layout()
fig.savefig(OUT / "04_attitude_error_convergence.png", dpi=180)
plt.close(fig)

# 5. Angular-rate magnitude
wmag = np.degrees(np.sqrt(c["wx"]**2 + c["wy"]**2 + c["wz"]**2))
fig, ax = plt.subplots(figsize=(10, 4.8))
ax.plot(tc, wmag, linewidth=1.5, label="C angular-rate magnitude")
style_axis(ax, "Angular-rate magnitude during convergence", "|ω| (deg/s)")
fig.tight_layout()
fig.savefig(OUT / "05_angular_rate_magnitude.png", dpi=180)
plt.close(fig)

# Metrics: q/rate evaluated on C time grid; torque evaluated on Simulink grid with C ZOH.
lines = []
lines.append("Part A validation metrics")
lines.append("Quaternion and angular-rate: Simulink linearly interpolated to C timestamps.")
for name in ["qx","qy","qz","qw","wx","wy","wz"]:
    ref = interp_sim_to_c(name)
    err = c[name] - ref
    rms = float(np.sqrt(np.mean(err**2)))
    rr = float(np.sqrt(np.mean(ref**2)))
    lines.append(f"{name}: RMS error={rms:.8e}, RMS reference={rr:.8e}, relative RMS={rms/max(rr,1e-30):.4%}")
lines.append("Torque: C zero-order-held at Simulink timestamps.")
for name in ["tx","ty","tz"]:
    ref = s[name]
    cv = c_held_at_sim_times(name)
    err = cv - ref
    rms = float(np.sqrt(np.mean(err**2)))
    rr = float(np.sqrt(np.mean(ref**2)))
    lines.append(f"{name}: RMS error={rms:.8e}, RMS reference={rr:.8e}, relative RMS={rms/max(rr,1e-30):.4%}")
lines.append(f"Quaternion error angle final (C): {att_err_deg[-1]:.8f} deg")
lines.append(f"Angular-rate magnitude final (C): {wmag[-1]:.8f} deg/s")
(OUT / "validation_metrics.txt").write_text("\n".join(lines) + "\n")

print(f"Generated plots and metrics in: {OUT}")
for f in sorted(OUT.iterdir()):
    print(f"  {f.name}")
