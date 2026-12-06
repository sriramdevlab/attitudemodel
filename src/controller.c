/* Quaternion-feedback LQR controller, 20 Hz  (Simulink: 'Error Quaternion' + 'LQR Controller').
 *   q_err = q_c^-1 (x) q_meas ; x = [q_err(1:3); w_meas] ; A,B = f(J,h) ; P = icare(A,B,Q,R) ; K = R^-1 B' P ; tau = -K x */
#include <string.h>
#include "mc.h"
#include <stdio.h>
int controller_init(Controller *c, Bus *bus, const Config *cfg) {
    memset(c, 0, sizeof *c);
    c->bus = bus; c->cfg = *cfg; c->h_tol = 1e-12;
    eul2quat_zyx((real_t)(cfg->euler_cmd_deg[0] * MC_DEG2RAD), (real_t)(cfg->euler_cmd_deg[1] * MC_DEG2RAD),
                 (real_t)(cfg->euler_cmd_deg[2] * MC_DEG2RAD), c->q_cmd);
    if (mat_inverse(cfg->J, c->Jinv, 3) != 0) return -1;
    for (int i = 0; i < 6; ++i) c->Q[i * 6 + i] = cfg->q_diag[i];
    for (int i = 0; i < 3; ++i) c->R[i * 3 + i] = cfg->r_diag[i];
    return controller_refresh_gain(c) ? 0 : -1;       /* first solve at start-up, outside the control loop */
}

void controller_set_deferred(Controller *c, int on, double h_tol) { c->deferred = on; c->h_tol = h_tol; }

/* Build A,B exactly as the Simulink 'calc' function does, solve, install K in the inactive buffer, flip. */
// int controller_refresh_gain(Controller *c) {
//     const double h1 = c->h_pending[0], h2 = c->h_pending[1], h3 = c->h_pending[2];
//     const double crossH[9] = {0, h3, -h2, -h3, 0, h1, h2, -h1, 0};
//     double A[36] = {0}, B[18] = {0}, JiC[9];
//     mat_mul(c->Jinv, crossH, JiC, 3, 3, 3);            /* J^-1 * crossH */
//     for (int i = 0; i < 3; ++i) {
//         A[i * 6 + 3 + i] = 0.5;                        /* upper right: 1/2 I */
//         for (int j = 0; j < 3; ++j) {
//             A[(3 + i) * 6 + 3 + j] = JiC[i * 3 + j];   /* lower right: J^-1 crossH */
//             B[(3 + i) * 3 + j] = c->Jinv[i * 3 + j];   /* lower block: J^-1 */
//         }
//     }
//     const uint8_t inactive = (uint8_t)(1u - c->active);
//     if (lqr_gain(A, B, c->Q, c->R, c->K[inactive], &c->last_iters) != 0) return 0;   /* keep old K on failure */
//     c->active = inactive;                              /* single-byte store = atomic publish of the new gain */
//     memcpy(c->h_cached, c->h_pending, sizeof c->h_cached);
//     c->have_gain = 1; c->stale = 0; c->solves++;
//     return 1;
// }

int controller_refresh_gain(Controller *c)
{
    /* Snapshot the requested wheel momentum. */
    double h_solve[3];

    MC_LOCK();
    memcpy(h_solve, c->h_pending, sizeof(h_solve));
    MC_UNLOCK();

    const double h1 = h_solve[0];
    const double h2 = h_solve[1];
    const double h3 = h_solve[2];

    const double crossH[9] = {
         0,  h3, -h2,
        -h3,  0,  h1,
         h2, -h1,  0
    };

    double A[36] = {0};
    double B[18] = {0};
    double JiC[9];

    mat_mul(c->Jinv, crossH, JiC, 3, 3, 3);

    for (int i = 0; i < 3; ++i) {
        A[i * 6 + 3 + i] = 0.5;

        for (int j = 0; j < 3; ++j) {
            A[(3 + i) * 6 + 3 + j] = JiC[i * 3 + j];
            B[(3 + i) * 3 + j] = c->Jinv[i * 3 + j];
        }
    }

    /* Only the inactive buffer is modified during calculation. */
    const uint8_t inactive = (uint8_t)(1u - c->active);

int iterations = 0;
    if (lqr_gain(A, B, c->Q, c->R,
                 c->K[inactive], &iterations) != 0) {
        return 0;
    }

    /* Publish only if the requested momentum is still the snapshot. */
    MC_LOCK();

    const int unchanged =
        (c->h_pending[0] == h_solve[0]) &&
        (c->h_pending[1] == h_solve[1]) &&
        (c->h_pending[2] == h_solve[2]);

    if (unchanged) {
        memcpy(c->h_cached, h_solve, sizeof(h_solve));

        c->active = inactive;
        c->last_iters = iterations;
        c->have_gain = 1;
        c->stale = 0;
        c->solves++;
    } else {
        c->stale = 1;
    }

    MC_UNLOCK();

    return unchanged;
}

void controller_step(Controller *c, uint32_t tick) {
    (void)tick;
    const MeasMsg m = bus_get_meas(c->bus);
    const TruthMsg tr = bus_get_truth(c->bus);         /* 'WheelmomBF' = W*hw */
    /* Simulink re-solves the Riccati equation on every call. A,B depend only on (J,h): cache K and re-solve only
     * when h moves by more than h_tol (identical output while h is constant). */
int gain_update_needed;

MC_LOCK();

gain_update_needed =
    !c->have_gain ||
    fabs(tr.h_wheel_bf[0] - c->h_cached[0]) > c->h_tol ||
    fabs(tr.h_wheel_bf[1] - c->h_cached[1]) > c->h_tol ||
    fabs(tr.h_wheel_bf[2] - c->h_cached[2]) > c->h_tol;

if (gain_update_needed) {
    for (int i = 0; i < 3; ++i) {
        c->h_pending[i] = tr.h_wheel_bf[i];
    }
    c->stale = 1;
}

MC_UNLOCK();

if (gain_update_needed && !c->deferred) {
    controller_refresh_gain(c);
}
uint8_t active;

MC_LOCK();
active = c->active;
MC_UNLOCK();

const double *K = c->K[active];
    CmdMsg out;
    quat_error(c->q_cmd, m.q, out.q_err);
    const double x[6] = {out.q_err[0], out.q_err[1], out.q_err[2], m.w[0], m.w[1], m.w[2]};
    for (int i = 0; i < 3; ++i) {
        double u = 0.0;
        for (int j = 0; j < 6; ++j) u += K[i * 6 + j] * x[j];
        out.tau[i] = (real_t)(-u);                     /* tau = -K x */
    }
    bus_put_cmd(c->bus, &out);                         /* held until the next 20 Hz update */
}
// void controller_task(void *ctx, uint32_t tick) { controller_step((Controller *)ctx, tick); }
void controller_task(void *ctx, uint32_t tick) {
    static uint32_t count = 0;
    count++;

    if (count <= 20) {
        printf("Controller call %lu at tick %lu (time %.3f s)\n",
               (unsigned long)count,
               (unsigned long)tick,
               tick * 0.01);
    }

    controller_step((Controller *)ctx, tick);
}
