/* Sensor ('Navigation' subsystem): attitude + rate measurement with noise, 10 Hz, zero-order hold. */
#include <stdlib.h>
#include "mc.h"

int sensor_init(Sensor *s, Bus *bus, const Config *cfg) {
    s->bus = bus; s->cfg = *cfg; s->replay = NULL; s->replay_len = s->replay_pos = 0; s->n_samples = 0;
    rng_seed(&s->rng, cfg->seed);
    if (cfg->noise_file[0]) {                         /* optional replay of an externally generated noise sequence */
        FILE *f = fopen(cfg->noise_file, "r");
        if (!f) { fprintf(stderr, "sensor: cannot open noise file '%s'\n", cfg->noise_file); return -1; }
        size_t cap = 6 * 4096, n = 0; double v;
        s->replay = (double *)malloc(cap * sizeof(double));
        if (!s->replay) { fclose(f); return -1; }
        while (fscanf(f, "%lf", &v) == 1) {
            if (n == cap) { cap *= 2; double *p = (double *)realloc(s->replay, cap * sizeof(double)); if (!p) { fclose(f); return -1; } s->replay = p; }
            s->replay[n++] = v;
            int ch = fgetc(f); if (ch != ',' && ch != ' ' && ch != '\n' && ch != '\r' && ch != EOF) ungetc(ch, f);
        }
        fclose(f);
        if (n % 6 != 0) { fprintf(stderr, "sensor: noise file must have 6 columns\n"); return -1; }
        s->replay_len = n;
    }
    return 0;
}
void sensor_free(Sensor *s) { free(s->replay); s->replay = NULL; }

void sensor_step(Sensor *s, uint32_t tick) {
    (void)tick;
    const TruthMsg tr = bus_get_truth(s->bus);
    real_t na[3], nr[3];
    if (s->replay_pos + 6 <= s->replay_len) {
        for (int i = 0; i < 3; ++i) { na[i] = (real_t)s->replay[s->replay_pos + i]; nr[i] = (real_t)s->replay[s->replay_pos + 3 + i]; }
        s->replay_pos += 6;
    } else if (s->cfg.noise_mode == NOISE_SIMULINK) {
        /* Band-Limited White Noise: N(0, Cov/Ts) per channel; the model feeds the SAME 3-vector to quaternion and rates */
        const double sd = sqrt(s->cfg.noise_cov / s->cfg.noise_ts_s);
        for (int i = 0; i < 3; ++i) na[i] = nr[i] = (real_t)(sd * rng_gauss(&s->rng));
    } else {
        for (int i = 0; i < 3; ++i) na[i] = (real_t)(s->cfg.sigma_att_deg * MC_DEG2RAD * rng_gauss(&s->rng));
        for (int i = 0; i < 3; ++i) nr[i] = (real_t)(s->cfg.sigma_rate_dps * MC_DEG2RAD * rng_gauss(&s->rng));
    }

    MeasMsg m;
    if (s->cfg.noise_mode == NOISE_SIMULINK) {
        /* MATLAB: q_noise=[0; omega_noise]; meas_q=(q_true+q_noise)/norm  -> noise lands on q2,q3,q4 (index shift kept on purpose) */
        const real_t raw[4] = {tr.q[0], tr.q[1] + na[0], tr.q[2] + na[1], tr.q[3] + na[2]};
        quat_normalize(raw, m.q);
    } else {
        /* small rotation vector -> error quaternion on the body side: q_meas = q (x) dq */
        const real_t dq_raw[4] = {na[0] / 2, na[1] / 2, na[2] / 2, 1};
        real_t dq[4], qm[4];
        quat_normalize(dq_raw, dq);
        quat_mul(tr.q, dq, qm);
        quat_normalize(qm, m.q);
    }
    for (int i = 0; i < 3; ++i) m.w[i] = tr.w[i] + nr[i];
    m.seq = ++s->n_samples;
    bus_put_meas(s->bus, &m);                         /* held until the next 10 Hz sample */
}
void sensor_task(void *ctx, uint32_t tick) { sensor_step((Sensor *)ctx, tick); }
