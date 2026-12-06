/* FreeRTOS task layer: sensor acquisition (10 Hz), control (20 Hz), actuator output (100 Hz), background gain
 * refresh, housekeeping. controller.c / actuator.c / riccati.c are the SAME files validated in Part A. */
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "hal.h"
#include "mc.h"
#include "tasks.h"

static Bus g_bus;                  /* mailboxes; copies are guarded by short critical sections (MC_RTOS) */
static Controller g_ctrl;
static Actuator g_act;             /* only its allocation matrix (pinv) is used on target */
static Config g_cfg;

enum { FAULT_SENSOR_INVALID = 1, FAULT_MEAS_STALE = 2, FAULT_WHEEL_SATURATED = 4, FAULT_DEADLINE = 8 };
static uint32_t g_faults;

static void fault_set(uint32_t bits)
{
    MC_LOCK();
    g_faults |= bits;
    MC_UNLOCK();
}

static uint32_t fault_get(void)
{
    uint32_t faults;

    MC_LOCK();
    faults = g_faults;
    MC_UNLOCK();

    return faults;
}
static volatile uint32_t g_heartbeat[3];       /* sensor, control, actuator: checked before every watchdog kick */

static void heartbeat_increment(uint32_t index)
{
    if (index >= 3u) {
        return;
    }

    MC_LOCK();
    ++g_heartbeat[index];
    MC_UNLOCK();
}

static void heartbeat_snapshot(uint32_t snapshot[3])
{
    MC_LOCK();

    for (uint32_t i = 0; i < 3u; ++i) {
        snapshot[i] = g_heartbeat[i];
    }

    MC_UNLOCK();
}
static volatile uint32_t g_wcet_cycles[3];     /* worst observed execution time per task [cycles] */
static volatile uint32_t g_gain_refresh_cycles;

/* static allocation (configSUPPORT_STATIC_ALLOCATION = 1): no heap, nothing can fail at run time for lack of memory */
static StaticTask_t tcb_sensor, tcb_control, tcb_actuator, tcb_hk, tcb_gain;
static StackType_t stk_sensor[STACK_SENSOR], stk_control[STACK_CONTROL], stk_actuator[STACK_ACTUATOR],
                   stk_hk[STACK_HOUSEKEEPING], stk_gain[STACK_GAIN_REFRESH];

static void track_wcet(int idx, uint32_t t0) {
    const uint32_t d = hal_cycles() - t0;
    if (d > g_wcet_cycles[idx]) g_wcet_cycles[idx] = d;
}

/* ---------------------------------------------------------------- sensor: 10 Hz, priority 2 */
static void sensor_rtos_task(void *arg) {
    (void)arg;
    TickType_t last = 0;                               /* tick count is 0 when the scheduler starts */
    vTaskDelayUntil(&last, pdMS_TO_TICKS(SENSOR_PHASE_MS));
    for (;;) {
        const uint32_t t0 = hal_cycles();
        SensorSample s;
        if (hal_read_sensors(&s) && s.valid) {
            MeasMsg m;
            quat_normalize(s.q, m.q);                  /* guard against quantisation of the unit norm */
            for (int i = 0; i < 3; ++i) m.w[i] = s.w[i];
            m.seq = g_bus.meas_seq + 1u;
            bus_put_meas(&g_bus, &m);                  /* latest-value mailbox == zero-order hold */
        } else {
            g_faults |= FAULT_SENSOR_INVALID;          /* do NOT publish: consumers see the stale sequence number */
        }
        heartbeat_increment(0);
        track_wcet(0, t0);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SENSOR_PERIOD_MS));   /* absolute-time delay: no drift, jitter doesn't accumulate */
    }
}

/* ---------------------------------------------------------------- controller: 20 Hz, priority 3 */
static void control_rtos_task(void *arg) {
    (void)arg;
    TickType_t last = 0;
    vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_PHASE_MS));
    uint32_t last_seq = g_bus.meas_seq, stale = 0;
    for (;;) {
        const uint32_t t0 = hal_cycles();
        const uint32_t seq = g_bus.meas_seq;
        stale = (seq == last_seq) ? stale + 1u : 0u;   /* sensor runs at half the control rate: one repeat is normal */
        last_seq = seq;
        if (seq == 0u || stale >= MEAS_STALE_CONTROL_CYCLES) {
            CmdMsg safe = {{0}, {0, 0, 0, 1}};         /* safe mode: zero torque, wheels coast */
            bus_put_cmd(&g_bus, &safe);
fault_set(FAULT_SENSOR_INVALID);        } else {
            controller_step(&g_ctrl, 0);               /* identical code to Part A (deferred-solve mode) */
        }
        heartbeat_increment(1);
        track_wcet(1, t0);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

/* ---------------------------------------------------------------- actuator: 100 Hz, priority 4 */
static void actuator_rtos_task(void *arg) {
    (void)arg;
    TickType_t last = 0;
    vTaskDelayUntil(&last, pdMS_TO_TICKS(ACTUATOR_PHASE_MS));
    for (;;) {
        const uint32_t t0 = hal_cycles();
        const CmdMsg c = bus_get_cmd(&g_bus);
        real_t tq[4];
        for (int i = 0; i < 4; ++i) {
            float v = (float)(g_act.pinv[i * 3] * c.tau[0] + g_act.pinv[i * 3 + 1] * c.tau[1] + g_act.pinv[i * 3 + 2] * c.tau[2]);
            if (v > WHEEL_TORQUE_LIMIT_NM)  { v = WHEEL_TORQUE_LIMIT_NM;  g_faults |= FAULT_WHEEL_SATURATED; }
            if (v < -WHEEL_TORQUE_LIMIT_NM) { v = -WHEEL_TORQUE_LIMIT_NM; g_faults |= FAULT_WHEEL_SATURATED; }
            tq[i] = (real_t)v;
        }
        hal_write_wheel_torque(tq);

        /* wheel tachometers -> wheel momentum -> W*hw: the controller's 'WheelmomBF' input */
        real_t om[4];
        if (hal_read_wheel_speeds(om)) {
            TruthMsg t = bus_get_truth(&g_bus);
            const double a = g_cfg.wheel_alpha * MC_DEG2RAD, b = g_cfg.wheel_beta * MC_DEG2RAD;   /* TODO: precompute at init */
            const double ca = cos(a), sa = sin(a), cb = cos(b), sb = sin(b);
            const double W[12] = {ca * cb, -sa * cb, -ca * cb, sa * cb, sa * cb, ca * cb, -sa * cb, -ca * cb, sb, sb, sb, sb};
            for (int i = 0; i < 3; ++i) {
                double acc = 0.0;
                for (int j = 0; j < 4; ++j) acc += W[i * 4 + j] * g_cfg.wheel_inertia * om[j];
                t.h_wheel_bf[i] = (real_t)acc;
            }
            bus_put_truth(&g_bus, &t);                 /* (field name kept for signal compatibility with Part A) */
        }
        heartbeat_increment(2);
        track_wcet(2, t0);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(ACTUATOR_PERIOD_MS));
    }
}

/* ---------------------------------------------------------------- background Riccati refresh, priority 1 */
static void gain_refresh_rtos_task(void *arg) {
    (void)arg;
    for (;;) {
        uint8_t gain_is_stale;

MC_LOCK();
gain_is_stale = g_ctrl.stale;
MC_UNLOCK();
        if (gain_is_stale) {
            const uint32_t t0 = hal_cycles();
            controller_refresh_gain(&g_ctrl);          /* freely preempted by sensor / control / actuator */
            g_gain_refresh_cycles = hal_cycles() - t0;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* ---------------------------------------------------------------- housekeeping + watchdog, 1 Hz, priority 1 */
static void housekeeping_rtos_task(void *arg) {
    (void)arg;
    TickType_t last = 0;
    uint32_t hb_prev[3] = {0, 0, 0};
    const uint32_t expect[3] = {HOUSEKEEPING_PERIOD_MS / SENSOR_PERIOD_MS - 1u, HOUSEKEEPING_PERIOD_MS / CONTROL_PERIOD_MS - 1u,
                                HOUSEKEEPING_PERIOD_MS / ACTUATOR_PERIOD_MS - 1u};
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(HOUSEKEEPING_PERIOD_MS));
        int healthy = 1;  
        uint32_t hb_current[3];
heartbeat_snapshot(hb_current);                             /* every periodic task must have run since the last check */
        for (int i = 0; i < 3; ++i) {
            const uint32_t hb = hb_current[i];
            if (hb - hb_prev[i] < expect[i]) { healthy = 0;     fault_set(FAULT_DEADLINE);
 }
            hb_prev[i] = hb;
        }
        if (healthy) hal_watchdog_kick();              /* otherwise the IWDG resets the MCU after WATCHDOG_TIMEOUT_MS */
uint32_t faults = fault_get();

if (faults) {
    hal_log_fault(faults);
}    }
}

int app_create_tasks(void) {
    config_defaults(&g_cfg);                           /* flash-resident defaults == Inputs.m */
    if (controller_init(&g_ctrl, &g_bus, &g_cfg) != 0) return 0;   /* first Riccati solve: scheduler not running yet, OK to block */
    controller_set_deferred(&g_ctrl, 1, GAIN_REFRESH_H_TOL);
    if (actuator_init(&g_act, &g_bus, &g_cfg) != 0) return 0;

    return xTaskCreateStatic(actuator_rtos_task, "act", STACK_ACTUATOR, NULL, PRIO_ACTUATOR, stk_actuator, &tcb_actuator) != NULL
        && xTaskCreateStatic(control_rtos_task, "ctl", STACK_CONTROL, NULL, PRIO_CONTROL, stk_control, &tcb_control) != NULL
        && xTaskCreateStatic(sensor_rtos_task, "sns", STACK_SENSOR, NULL, PRIO_SENSOR, stk_sensor, &tcb_sensor) != NULL
        && xTaskCreateStatic(gain_refresh_rtos_task, "gain", STACK_GAIN_REFRESH, NULL, PRIO_GAIN_REFRESH, stk_gain, &tcb_gain) != NULL
        && xTaskCreateStatic(housekeeping_rtos_task, "hk", STACK_HOUSEKEEPING, NULL, PRIO_HOUSEKEEPING, stk_hk, &tcb_hk) != NULL;
}
