/* Rigid-body dynamics + quaternion kinematics, 100 Hz, RK4 (Simulink: 'Dynamics' subsystem).
 *   J w' = Tc + Td + (-w) x H,  H = J w + W hw
 *   q'   = 1/2 Omega(w) q_n,    q_n = q/|q|   (the integrated state itself is NOT normalised, only its output)
 *   Td   = A(q_n) d_eci,        d_eci = [s s s],  s = amp*sin(freq*t) sampled and held every 0.1 s */
#include "mc.h"

int dynamics_init(Dynamics *d, Bus *bus, const Config *cfg) {
    d->bus = bus; d->cfg = *cfg;
    d->dt = (real_t)(1.0 / cfg->dynamics_hz);
    for (int i = 0; i < 9; ++i) d->J[i] = cfg->J[i];
    if (mat_inverse(d->J, d->Jinv, 3) != 0) return -1;
    d->dist_div = (uint32_t)lround(cfg->dist_ts_s * cfg->dynamics_hz);
    if (d->dist_div == 0) d->dist_div = 1;

    const double a = cfg->wheel_alpha * MC_DEG2RAD, b = cfg->wheel_beta * MC_DEG2RAD;   /* 'Wheel distribution matrix' (sind/cosd) */
    const double ca = cos(a), sa = sin(a), cb = cos(b), sb = sin(b);
    const double W[12] = {ca * cb, -sa * cb, -ca * cb, sa * cb, sa * cb, ca * cb, -sa * cb, -ca * cb, sb, sb, sb, sb};
    for (int i = 0; i < 12; ++i) d->Wdist[i] = W[i];

    real_t q0[4];
    eul2quat_zyx((real_t)(cfg->euler_init_deg[0] * MC_DEG2RAD), (real_t)(cfg->euler_init_deg[1] * MC_DEG2RAD),
                 (real_t)(cfg->euler_init_deg[2] * MC_DEG2RAD), q0);
    for (int i = 0; i < 4; ++i) d->s[i] = q0[i];
    for (int i = 0; i < 3; ++i) d->s[4 + i] = (real_t)(cfg->w_init_dps[i] * MC_DEG2RAD);

    /* publish t=0 truth so the first sensor sample sees the initial state */
    TruthMsg t; real_t qn[4];
    quat_normalize(d->s, qn);
    for (int i = 0; i < 4; ++i) t.q[i] = qn[i];
    for (int i = 0; i < 3; ++i) t.w[i] = d->s[4 + i];
    quat2eul_zyx(t.q, t.euler);
    for (int i = 0; i < 3; ++i) {
        double acc = 0; for (int j = 0; j < 4; ++j) acc += d->Wdist[i * 4 + j] * cfg->initial_hw[j];
        t.h_wheel_bf[i] = (real_t)acc;
    }
    bus_put_truth(bus, &t);
    return 0;
}

static void deriv(const Dynamics *d, const real_t s[7], const real_t tc[3], const real_t dist[3], const real_t hwb[3], real_t out[7]) {
    real_t qn[4], A[9];
    quat_normalize(s, qn);
    const real_t w1 = s[4], w2 = s[5], w3 = s[6];
    out[0] = (real_t)0.5 * ( w3 * qn[1] - w2 * qn[2] + w1 * qn[3]);   /* columns of Omega(w), as in the .slx */
    out[1] = (real_t)0.5 * (-w3 * qn[0] + w1 * qn[2] + w2 * qn[3]);
    out[2] = (real_t)0.5 * ( w2 * qn[0] - w1 * qn[1] + w3 * qn[3]);
    out[3] = (real_t)0.5 * (-w1 * qn[0] - w2 * qn[1] - w3 * qn[2]);

    real_t H[3], td[3], rhs[3];
    for (int i = 0; i < 3; ++i)
        H[i] = (real_t)(d->J[i * 3] * w1 + d->J[i * 3 + 1] * w2 + d->J[i * 3 + 2] * w3) + hwb[i];   /* J w + W hw */
    const real_t mw[3] = {-w1, -w2, -w3};
    const real_t gyro[3] = {H[1] * mw[2] - H[2] * mw[1], H[2] * mw[0] - H[0] * mw[2], H[0] * mw[1] - H[1] * mw[0]};   /* H x (-w) */
    quat2dcm(qn, A);
    for (int i = 0; i < 3; ++i) td[i] = A[i * 3] * dist[0] + A[i * 3 + 1] * dist[1] + A[i * 3 + 2] * dist[2];   /* ECI -> body */
    for (int i = 0; i < 3; ++i) rhs[i] = tc[i] + td[i] + gyro[i];
    for (int i = 0; i < 3; ++i) out[4 + i] = (real_t)(d->Jinv[i * 3] * rhs[0] + d->Jinv[i * 3 + 1] * rhs[1] + d->Jinv[i * 3 + 2] * rhs[2]);
}

static void publish(Dynamics *d) {
    TruthMsg t; real_t qn[4];
    quat_normalize(d->s, qn);                          /* MATLAB Function1: normalizeQuaternion */
    for (int i = 0; i < 4; ++i) t.q[i] = qn[i];
    for (int i = 0; i < 3; ++i) t.w[i] = d->s[4 + i];
    quat2eul_zyx(t.q, t.euler);
    double hw[4] = {d->cfg.initial_hw[0], d->cfg.initial_hw[1], d->cfg.initial_hw[2], d->cfg.initial_hw[3]};
    if (d->cfg.couple_wheel_momentum) { const WheelMsg w = bus_get_wheel(d->bus); for (int j = 0; j < 4; ++j) hw[j] = w.momentum[j]; }
    for (int i = 0; i < 3; ++i) {
        double acc = 0; for (int j = 0; j < 4; ++j) acc += d->Wdist[i * 4 + j] * hw[j];
        t.h_wheel_bf[i] = (real_t)acc;
    }
    bus_put_truth(d->bus, &t);
}

void dynamics_step(Dynamics *d, uint32_t tick) {
    const CmdMsg cmd = bus_get_cmd(d->bus);
    const TruthMsg tr = bus_get_truth(d->bus);
    /* Sine Wave block, sample time 0.1 s: value sampled at k*Ts and held; the same scalar feeds all 3 axes */
    const real_t t_hold = (real_t)((tick / d->dist_div) * d->cfg.dist_ts_s);
    const real_t sv = (real_t)d->cfg.dist_amp * (real_t)sin((double)((real_t)d->cfg.dist_freq_rad_s * t_hold));
    const real_t dist[3] = {sv, sv, sv};

    real_t k1[7], k2[7], k3[7], k4[7], tmp[7];
    const real_t h = d->dt;
    deriv(d, d->s, cmd.tau, dist, tr.h_wheel_bf, k1);                       /* classic RK4, inputs held over the step */
    for (int i = 0; i < 7; ++i) tmp[i] = d->s[i] + h / 2 * k1[i];
    deriv(d, tmp, cmd.tau, dist, tr.h_wheel_bf, k2);
    for (int i = 0; i < 7; ++i) tmp[i] = d->s[i] + h / 2 * k2[i];
    deriv(d, tmp, cmd.tau, dist, tr.h_wheel_bf, k3);
    for (int i = 0; i < 7; ++i) tmp[i] = d->s[i] + h * k3[i];
    deriv(d, tmp, cmd.tau, dist, tr.h_wheel_bf, k4);
    for (int i = 0; i < 7; ++i) d->s[i] += h / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
    publish(d);
}
void dynamics_task(void *ctx, uint32_t tick) { dynamics_step((Dynamics *)ctx, tick); }
