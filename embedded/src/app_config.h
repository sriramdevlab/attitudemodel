/* Task table of the flight application. Rate-monotonic: shorter period -> higher priority. */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* periods / phases [ms]  (assignment: sensor 10 Hz, controller 20 Hz, actuator 100 Hz) */
#define SENSOR_PERIOD_MS      100u
#define CONTROL_PERIOD_MS      50u
#define ACTUATOR_PERIOD_MS     10u
#define HOUSEKEEPING_PERIOD_MS 1000u
/* phase offsets inside the 100 ms hyper-frame: sensor -> controller -> actuator (same order as Simulink) */
#define SENSOR_PHASE_MS    1u      /* first release at 1 ms (vTaskDelayUntil with 0 would not delay) */
#define CONTROL_PHASE_MS   3u      /* >= sensor WCET + margin */
#define ACTUATOR_PHASE_MS  6u      /* >= controller WCET + margin */

/* priorities: higher number = higher priority (idle = 0); one task per level, no time slicing */
#define PRIO_HOUSEKEEPING 1u
#define PRIO_GAIN_REFRESH 1u       /* background Riccati re-solve */
#define PRIO_SENSOR       2u       /* 10 Hz  */
#define PRIO_CONTROL      3u       /* 20 Hz  */
#define PRIO_ACTUATOR     4u       /* 100 Hz */

/* stacks [words] */
#define STACK_SENSOR       256u
#define STACK_CONTROL      384u
#define STACK_ACTUATOR     256u
#define STACK_HOUSEKEEPING 256u
#define STACK_GAIN_REFRESH 2048u   /* 12x12 double matrices live on this stack (~6 KB peak) */

/* supervision */
#define MEAS_STALE_CONTROL_CYCLES 5u      /* 250 ms without a new sensor sample -> safe mode (zero torque) */
#define WHEEL_TORQUE_LIMIT_NM     0.05f   /* PLACEHOLDER: take from the reaction-wheel datasheet */
#define GAIN_REFRESH_H_TOL        1e-3    /* re-solve K when |dh| exceeds this [N m s] */
#define WATCHDOG_TIMEOUT_MS       500u

/* WCET design budgets (MUST be measured with the DWT cycle counter on the target):
 *   sensor <= 1.0 ms, control <= 0.5 ms, actuator <= 0.3 ms, gain refresh: tens of ms (lowest priority) */
#endif
