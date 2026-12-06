/* Reaction-wheel actuator, 100 Hz (Simulink 'Subsystem2').
 *   wheel torque = w_pinv * tau ;  Omega' = -Jw^-1 * (w_pinv * tau) ;  Omega(0) = Jw^-1 hw0 ;  h_w = Jw * Omega */
#include "mc.h"

int actuator_init(Actuator *a, Bus *bus, const Config *cfg) {
    a->bus = bus; a->cfg = *cfg;
    a->dt = (real_t)(1.0 / cfg->actuator_hz);
    a->jw = (real_t)cfg->wheel_inertia; a->jw_inv = (real_t)(1.0 / cfg->wheel_inertia);
    const double k = cfg->pinv_uses_radian_bug ? 1.0 : MC_DEG2RAD;   /* Inputs.m: cos(45) with 45 in RADIANS */
    const double ca = cos(cfg->wheel_alpha * k), sa = sin(cfg->wheel_alpha * k), cb = cos(cfg->wheel_beta * k), sb = sin(cfg->wheel_beta * k);
    const double W[12] = {ca * cb, -sa * cb, -ca * cb, sa * cb, sa * cb, ca * cb, -sa * cb, -ca * cb, sb, sb, sb, sb};   /* 3x4 */
    double Wt[12], WWt[9], WWtinv[9];
    mat_transpose(W, Wt, 3, 4);
    mat_mul(W, Wt, WWt, 3, 4, 3);
    if (mat_inverse(WWt, WWtinv, 3) != 0) return -1;
    mat_mul(Wt, WWtinv, a->pinv, 4, 3, 3);               /* pinv = W'/(W W')  (4x3) */
    for (int i = 0; i < 4; ++i) a->omega[i] = a->jw_inv * (real_t)cfg->initial_hw[i];
    return 0;
}

void actuator_step(Actuator *a, uint32_t tick) {
    (void)tick;
    const CmdMsg c = bus_get_cmd(a->bus);
    WheelMsg w;
    for (int i = 0; i < 4; ++i) {
        w.torque[i] = (real_t)(a->pinv[i * 3] * c.tau[0] + a->pinv[i * 3 + 1] * c.tau[1] + a->pinv[i * 3 + 2] * c.tau[2]);
        w.rate[i] = a->omega[i];
        w.momentum[i] = a->jw * a->omega[i];
    }
    bus_put_wheel(a->bus, &w);
    for (int i = 0; i < 4; ++i) a->omega[i] += a->dt * (-a->jw_inv * w.torque[i]);   /* constant input over the step: Euler is exact */
}
void actuator_task(void *ctx, uint32_t tick) { actuator_step((Actuator *)ctx, tick); }
