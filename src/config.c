/* Default configuration (= Inputs.m) and a tiny 'key = value' file reader (host only). */
#include <stdlib.h>
#include <string.h>
#include "mc.h"

void config_defaults(Config *c) {
    memset(c, 0, sizeof *c);
    c->t_end_s = 200.0;
    c->base_rate_hz = 100; c->dynamics_hz = 100; c->actuator_hz = 100; c->controller_hz = 20; c->sensor_hz = 10;
    for (int i = 0; i < 6; ++i) c->q_diag[i] = 1e-2;
    for (int i = 0; i < 3; ++i) c->r_diag[i] = 10.0;
    const double J[9] = {2.1, 0, 0.01, 0, 2.3, -0.03, 0.01, -0.03, 1.72};
    memcpy(c->J, J, sizeof J);
    c->wheel_inertia = 0.00042; c->wheel_alpha = 45.0; c->wheel_beta = 35.264;
    c->pinv_uses_radian_bug = 1; c->couple_wheel_momentum = 1;
    c->euler_cmd_deg[0] = 30; c->euler_cmd_deg[1] = 50; c->euler_cmd_deg[2] = 70;
    c->w_init_dps[0] = 15; c->w_init_dps[1] = -15; c->w_init_dps[2] = 15;
    c->w_desired_dps[0] = c->w_desired_dps[1] = c->w_desired_dps[2] = 0.2;   /* unused by the Simulink model */
    c->dist_amp = 1e-6; c->dist_freq_rad_s = 0.1; c->dist_ts_s = 0.1;
    c->noise_mode = NOISE_SIMULINK; c->noise_cov = 0.01 * 0.01; c->noise_ts_s = 0.1; c->seed = 23341;
    c->sigma_att_deg = 0.01; c->sigma_rate_dps = 0.01;
    strcpy(c->out_file, "mission_out.csv");
}

/* table-driven parser: each key maps to a pointer + number of doubles (or special handling) */
typedef struct { const char *key; double *d; uint32_t *u; int *i; int count; } Entry;

static int parse_doubles(const char *v, double *out, int n) {
    char buf[256]; strncpy(buf, v, sizeof buf - 1); buf[sizeof buf - 1] = 0;
    int k = 0;
    for (char *tok = strtok(buf, ","); tok; tok = strtok(NULL, ",")) {
        char *end; if (k >= n) return -1;
        out[k] = strtod(tok, &end);
        if (end == tok) return -1;
        ++k;
    }
    return k == n ? 0 : -1;
}
static char *trim(char *s) {
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') ++s;
    char *e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\r' || e[-1] == '\n')) *--e = 0;
    return s;
}

int config_load(const char *path, Config *c) {
    FILE *f = fopen(path, "r");
    if (!f) { fprintf(stderr, "config: cannot open '%s'\n", path); return -1; }
    const Entry tbl[] = {
        {"t_end_s", &c->t_end_s, NULL, NULL, 1}, {"base_rate_hz", NULL, &c->base_rate_hz, NULL, 1},
        {"dynamics_hz", NULL, &c->dynamics_hz, NULL, 1}, {"actuator_hz", NULL, &c->actuator_hz, NULL, 1},
        {"controller_hz", NULL, &c->controller_hz, NULL, 1}, {"sensor_hz", NULL, &c->sensor_hz, NULL, 1},
        {"q_diag", c->q_diag, NULL, NULL, 6}, {"r_diag", c->r_diag, NULL, NULL, 3}, {"J", c->J, NULL, NULL, 9},
        {"wheel_inertia", &c->wheel_inertia, NULL, NULL, 1}, {"wheel_alpha", &c->wheel_alpha, NULL, NULL, 1},
        {"wheel_beta", &c->wheel_beta, NULL, NULL, 1}, {"pinv_uses_radian_bug", NULL, NULL, &c->pinv_uses_radian_bug, 1},
        {"couple_wheel_momentum", NULL, NULL, &c->couple_wheel_momentum, 1}, {"initial_hw", c->initial_hw, NULL, NULL, 4},
        {"euler_cmd_deg", c->euler_cmd_deg, NULL, NULL, 3}, {"euler_init_deg", c->euler_init_deg, NULL, NULL, 3},
        {"w_init_dps", c->w_init_dps, NULL, NULL, 3}, {"w_desired_dps", c->w_desired_dps, NULL, NULL, 3},
        {"dist_amp", &c->dist_amp, NULL, NULL, 1}, {"dist_freq_rad_s", &c->dist_freq_rad_s, NULL, NULL, 1},
        {"dist_ts_s", &c->dist_ts_s, NULL, NULL, 1}, {"noise_cov", &c->noise_cov, NULL, NULL, 1},
        {"noise_ts_s", &c->noise_ts_s, NULL, NULL, 1}, {"seed", NULL, &c->seed, NULL, 1},
        {"sigma_att_deg", &c->sigma_att_deg, NULL, NULL, 1}, {"sigma_rate_dps", &c->sigma_rate_dps, NULL, NULL, 1},
    };
    char line[512]; int ln = 0, rc = 0;
    while (fgets(line, sizeof line, f)) {
        ++ln;
        char *hash = strchr(line, '#'); if (hash) *hash = 0;
        char *s = trim(line); if (!*s) continue;
        char *eq = strchr(s, '=');
        if (!eq) { fprintf(stderr, "config:%d: expected key = value\n", ln); rc = -1; break; }
        *eq = 0; char *k = trim(s), *v = trim(eq + 1);
        if (!strcmp(k, "noise_mode")) {
            if (!strcmp(v, "simulink")) c->noise_mode = NOISE_SIMULINK;
            else if (!strcmp(v, "spec")) c->noise_mode = NOISE_SPEC;
            else { fprintf(stderr, "config:%d: noise_mode must be simulink|spec\n", ln); rc = -1; break; }
            continue;
        }
        if (!strcmp(k, "noise_file")) { strncpy(c->noise_file, v, sizeof c->noise_file - 1); continue; }
        if (!strcmp(k, "out_file")) { strncpy(c->out_file, v, sizeof c->out_file - 1); continue; }
        int found = 0;
        for (size_t t = 0; t < sizeof tbl / sizeof tbl[0]; ++t) {
            if (strcmp(k, tbl[t].key)) continue;
            found = 1;
            double tmp[9];
            if (parse_doubles(v, tmp, tbl[t].count) != 0) { fprintf(stderr, "config:%d: bad value for '%s'\n", ln, k); rc = -1; break; }
            if (tbl[t].d) for (int j = 0; j < tbl[t].count; ++j) tbl[t].d[j] = tmp[j];
            if (tbl[t].u) *tbl[t].u = (uint32_t)tmp[0];
            if (tbl[t].i) *tbl[t].i = (tmp[0] != 0.0);
            break;
        }
        if (rc) break;
        if (!found) { fprintf(stderr, "config:%d: unknown key '%s'\n", ln, k); rc = -1; break; }
    }
    fclose(f);
    return rc;
}
