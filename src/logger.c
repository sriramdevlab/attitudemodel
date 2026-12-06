/* CSV telemetry (host only). Columns match scripts/plot_results.py. */
#include "mc.h"

int logger_open(Logger *l, const char *path) {
    l->f = fopen(path, "w");
    if (!l->f) return -1;
    fputs("t,qx,qy,qz,qw,yaw_deg,pitch_deg,roll_deg,wx,wy,wz,mqx,mqy,mqz,mqw,mwx,mwy,mwz,"
          "eqx,eqy,eqz,eqw,tx,ty,tz,wt1,wt2,wt3,wt4,wr1,wr2,wr3,wr4,wh1,wh2,wh3,wh4\n", l->f);
    return 0;
}
void logger_close(Logger *l) { if (l->f) { fclose(l->f); l->f = NULL; } }

static void put(FILE *f, int n, const real_t *v, double scale) { for (int i = 0; i < n; ++i) fprintf(f, ",%.12e", (double)v[i] * scale); }

void logger_step(Logger *l, uint32_t tick) {
    if (!l->f) return;
    const TruthMsg tr = bus_get_truth(l->bus); const MeasMsg m = bus_get_meas(l->bus);
    const CmdMsg c = bus_get_cmd(l->bus); const WheelMsg w = bus_get_wheel(l->bus);
    fprintf(l->f, "%.6f", tick * l->dt);
    put(l->f, 4, tr.q, 1); put(l->f, 3, tr.euler, MC_RAD2DEG); put(l->f, 3, tr.w, 1);
    put(l->f, 4, m.q, 1); put(l->f, 3, m.w, 1); put(l->f, 4, c.q_err, 1); put(l->f, 3, c.tau, 1);
    put(l->f, 4, w.torque, 1); put(l->f, 4, w.rate, 1); put(l->f, 4, w.momentum, 1);
    fputc('\n', l->f);
}
void logger_task(void *ctx, uint32_t tick) { logger_step((Logger *)ctx, tick); }
