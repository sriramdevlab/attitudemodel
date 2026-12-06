# Aule Space – Flight Software Assignment: Performance Report

Author: Sriram · Scope: Part A (model → C conversion & validation) and Part B (embedded/RTOS integration)

## 1. What was built

```
mission_computer/
├── include/mc.h        the single shared header: config, messages, bus, module APIs
├── src/                linalg.c quat.c riccati.c rng.c scheduler.c config.c   (core)
│                       sensor.c controller.c dynamics.c actuator.c logger.c  (the 4 Simulink modules + CSV log)
│                       main.c                                                (Part A executable)
├── config/default.cfg  all tunables (rates, LQR weights, J, noise mode, ...)
├── scripts/            reference_sim.py, plot_results.py, compare_with_simulink.py,
│                       export_simulink_logs.m, run_validation.sh
├── tests/              CARE residual unit test
├── embedded/           Part B: FreeRTOSConfig.h, tasks.c, main_embedded.c, hal.h, app_config.h, host stubs
└── docs/               this report + figures
```
Build: `make` (gcc, `-std=c99 -Wall -Wextra -Wpedantic`, zero warnings). `./scripts/run_validation.sh` rebuilds, tests, runs,
compares and plots everything. Plain C99: structs + functions, no malloc in the control path (the only malloc is the optional
noise-replay file loader, host only), no recursion, fixed-size arrays. `real_t` is `double`, or `float` with `-DMC_USE_FLOAT`
(what a Cortex-M4F would run); the Riccati solver always uses `double` internally.

### Reading guide (suggested order)
1. `include/mc.h` – all data structures; messages = the Simulink Goto/From tags.
2. `src/main.c` – init, scheduler registration, main loop (20 001 ticks of 10 ms).
3. `src/sensor.c → controller.c → actuator.c → dynamics.c` – one file per Simulink module, same order as the signal flow.
4. `src/riccati.c` – replaces MATLAB `icare`; comment at the top explains the algorithm.
5. `embedded/src/tasks.c` – the RTOS layer.

## 2. The Simulink model, as decoded from the .slx

I read the block diagram and the embedded MATLAB code directly from the `.slx` XML and executed the Goto/From-heavy
subsystems with a small netlist evaluator to confirm conventions numerically (quaternion product, DCM, wheel inertia).

| Module | Rate | Model content (what the C does) |
|---|---|---|
| Sensor (`Navigation`) | 10 Hz, ZOH | `meas_q = normalize(q + [0; n])`, `meas_w = w + n`, n ~ Band-Limited White Noise, seed 23341 |
| Controller | 20 Hz | `q_err = q_c⁻¹ ⊗ q_meas` (scalar-last Hamilton) · `x=[q_err(1:3); w_meas]` · `A=[0 ½I; 0 J⁻¹[h]]`, `B=[0;J⁻¹]` · `P=icare(A,B,Q,R)` · `K=R⁻¹BᵀP` · `τ=−Kx` |
| Dynamics | 100 Hz, RK4 | `J ẇ = τ + T_d + (−w)×(Jw + W·hw)` ; `q̇ = ½Ω(w)·q/‖q‖` (state kept un-normalised, output normalised) ; `T_d = A(q)·d_ECI`, `d_ECI = 1e-6·sin(0.1 t)` sampled/held at 0.1 s on all 3 axes |
| Actuator | 100 Hz | `wheel torque = w_pinv·τ` ; `Ω̇ = −Jw⁻¹·w_pinv·τ`, `Jw = 0.00042·I₄`, `h_w = Jw·Ω` |

`icare` (called through `coder.extrinsic`, so not portable) is replaced by a self-contained solver: Roberts' matrix-sign-function
iteration on the 12×12 Hamiltonian. Relative CARE residual 1.4e-14; gain equals SciPy's `solve_continuous_are` to 9 digits both for
h = 0 and for a non-zero wheel momentum test vector. It converges in 6 iterations (nominal).

## 3. Things in the Simulink model that differ from the assignment text (please read)

These are *faithfully reproduced by default* (`noise_mode = simulink`) because the brief says "replicate the model"; the
assignment's own numbers are available with `noise_mode = spec`.

1. **Noise magnitude.** The table says 0.01° / 0.01 °/s. The model uses `Cov = 0.01²` in a Band-Limited White Noise block with
   Ts = 0.1 s on *unit-less quaternion components* and *rad/s*. As I understand that block, the output variance is `Cov/Ts`,
   i.e. σ = 0.0316 — about 3.6° of attitude and 1.8 °/s of rate noise, ~200× the table. *This is the one assumption I could not
   verify without MATLAB* (check `std(noise)` in the exported log; if it is 0.01, set `noise_cov = 1e-5`).
2. **Index shift in `Navigation`.** `q_noise = [0; omega_noise]` adds the three noise values to q₂, q₃ and the **scalar** q₄
   (q₁ gets none), then renormalises. Reproduced exactly.
3. **Same noise vector** feeds the quaternion and the rates (correlated).
4. **Wheel momentum is not fed back.** `Dynamics` receives `Constant(initial_hw)=0`, not the actuator's wheel momentum, so
   `h = W·hw = 0`, `A` is constant and **K is constant** (K₁₁ = √(Q/R) = 0.0316). `couple_wheel_momentum=true` closes that loop.
5. **`w_d` (desired rate) from `Inputs.m` is unused**; the controller drives the *measured* rate to zero.
6. **`Inputs.m` evaluates `cos(45)` in radians** when building `W` → `w_pinv`; the dynamics' `W` uses `sind/cosd`. Only the wheel
   command/rate/momentum telemetry is affected (not the spacecraft motion). Replicated (`pinv_uses_radian_bug`); set false to fix.
7. **Timing:** in Simulink the controller and the quaternion-error path are continuous and only the noise is 10 Hz. The assignment
   asks for 20 Hz / 10 Hz modules, so the C uses zero-order holds at those rates → small, expected deviations from the .slx.
8. No torque or wheel-speed saturation exists in the model (peak |τ| ≈ 0.10 N·m, peak wheel speed ≈ 390 rad/s with the
   Simulink-style noise); the flight code adds a torque limit placeholder.
9. The .slx uses a variable-step solver with RelTol 1e-3, so the Simulink "truth" itself is only ~1e-3 accurate.

## 4. Validation evidence

Same noise sequence replayed into both implementations (`--noise-file`):

| Check | Result |
|---|---|
| CARE unit test | residual 1.4e-14; K₁₁ = 0.031622777 = √(Q/R) |
| C (f64) vs independent NumPy/SciPy re-implementation (DOP853, rtol 1e-11, SciPy CARE) | max abs diff **2e-13** on q, ω, τ, wheel signals — both noise modes, 20 001 samples |
| C f32 (Cortex-M4F arithmetic) vs f64 | max diff 1.2e-6 (Simulink-noise), 4.5e-6 (spec noise) |
| Convergence, spec noise (assignment table) | error angle < 1° after 89.5 s, < 0.1° after 130 s, final 0.027° (RMS last 20 s 0.023°), final ‖ω‖ = 0.0015 °/s, peak ‖τ‖∞ = 0.087 N·m |
| Convergence, Simulink-style noise | rate → 0.2 °/s, attitude noise floor ≈ 5–6° RMS (the sensor noise of item 3.1 dominates; the loop itself is stable) |

Figures: `docs/figures/` (Simulink-style noise) and `docs/figures_spec/` (assignment noise): `attitude_error.png`,
`angular_rate.png`, `control_torque.png` (control torque + 4 wheel torques/rates).

**Honest limitation:** the independent reference is my own re-implementation of the *decoded* model. It proves the C port is
numerically correct and that the decoding is self-consistent; it cannot prove the decoding itself. The final step — comparing
against actual Simulink output — needs MATLAB: run `scripts/export_simulink_logs.m`, then
`compare_with_simulink.py make-noise` → run the C code with that noise file → `compare_with_simulink.py compare`.
Expect agreement to the solver tolerance plus the 20 Hz-vs-continuous effect. The MATLAB script was written from the model
structure but not executed by me.

## 5. Part A architecture

* **Scheduler** – integer-tick, fixed-step, multi-rate cooperative scheduler (10 ms base tick; periods 1/1/5/10 ticks). Registration
  order Sensor → Controller → Actuator → Logger → Dynamics reproduces the Simulink data-flow order, so every module consumes
  exactly the value Simulink would hand it. No floating-point time accumulation (t = k·dt).
* **IPC** – latest-value mailboxes (`bus_put_x` / `bus_get_x` generated by the `MC_TOPIC` macro) on a `Bus` struct mirroring the Goto/From tags (truth, meas, cmd, wheel). Same interface in
  simulation and on target.
* **Controller** caches K (A, B depend only on J and h) instead of re-solving the Riccati equation at every call as Simulink does;
  output is bit-identical (regression-checked) and 1 solve replaces 4 000.

## 6. Part B – embedded implementation (framework level)

Target: STM32F407 Discovery (Cortex-M4F, 168 MHz, FreeRTOS). The *same* `Controller`/`Actuator` sources run there; only the
data source (HAL instead of simulated sensor) and sink (wheel drivers) change. Compile-checked against stub FreeRTOS headers
(`make embedded-check`, `-Wall -Wextra -Wpedantic` clean); **not run on hardware**.

**Initialisation sequence** (`embedded/src/main_embedded.c`): `hal::init()` (clocks, SPI/UART + DMA, DWT, IWDG) → module init +
first Riccati solve (scheduler not running yet, so blocking is harmless; failure → no flight, watchdog reset) → `create_tasks()`
(all `xTaskCreateStatic`, no heap) → `vTaskStartScheduler()`.

| Task | Rate | Period / phase | Priority | Stack | Budget (WCET target) | Role |
|---|---|---|---|---|---|---|
| actuator | 100 Hz | 10 ms / +6 ms | 4 | 256 w | 0.3 ms | `w_pinv·τ`, torque limit, write wheels, read tachometers → W·hw |
| controller | 20 Hz | 50 ms / +3 ms | 3 | 384 w | 0.5 ms | stale-data check, error quaternion, `τ=−Kx` |
| sensor | 10 Hz | 100 ms / 0 | 2 | 256 w | 1.0 ms | DMA read of gyro + attitude, validity check, publish |
| gain refresh | event (≤5 Hz poll) | – | 1 | 2048 w | tens of ms | Riccati re-solve when `‖Δh‖` > 1e-3; K double-buffered, index flip is atomic |
| housekeeping | 1 Hz | 1000 ms | 1 | 256 w | – | heartbeat check → IWDG kick (500 ms), fault telemetry |

Design choices: rate-monotonic priorities, one task per level, no time slicing; `vTaskDelayUntil` absolute periods (no drift);
offsets order sensor → control → actuator inside the hyper-frame (command latency ≤ ~9 ms); mailboxes are copied inside
`taskENTER_CRITICAL` (<1 µs) so no task ever sees a torn message and nothing can block (no priority inversion); stale sensor data
(>250 ms) → zero torque + fault flag; ISRs that call `FromISR` APIs must have NVIC priority ≥ 5. Utilisation with the budgets
above ≈ 5 % (3 % + 1 % + 1 %), far below the RM bound.

Why the Riccati solve is *not* in the control task: ≈ 24 k double MACs per solve (6 iterations nominal). Soft-double on an M4F at
~50 cycles/MAC is ≈ 7 ms (my estimate; up to ~10–25 ms for a larger Δh with more iterations) — about 14 % of a 50 ms frame, so it
runs at the lowest priority and is preempted freely, while the 20 Hz loop keeps using the previous K. For the nominal case (h = 0)
it runs once at boot. **All WCET figures are design budgets/estimates; the code already tracks per-task worst-case cycles
through the DWT counter (`g_wcet_cycles`) so they can be confirmed on the board.**

## 7. Open items / what I would do next

1. Run the MATLAB export, replay Simulink's noise, and attach the overlay (`compare_with_simulink.py`).
2. Confirm the Band-Limited White Noise variance convention (item 3.1) and discuss the noise discrepancies with Aule.
3. Measure WCET/jitter on the board; implement `hal_*` for the real sensors; add torque/speed-limit-aware allocation and a
   momentum-management law (the model never uses wheel momentum feedback).
4. Hardware-in-the-loop replay: stream the logged noise + truth through the HAL to the flight tasks.
