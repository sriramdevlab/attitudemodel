/* Mission computer -- Part A: non-real-time (simulation-time) closed loop.
 * usage: mission_computer [--config f.cfg] [--out out.csv] [--noise-file n.csv] [--noise-mode simulink|spec] */
#include <string.h>
#include "mc.h"

int main(int argc, char **argv) {
    Config cfg; config_defaults(&cfg);
    for (int i = 1; i + 1 < argc; ++i)                 /* pass 1: config file first, so explicit flags override it */
        if (!strcmp(argv[i], "--config") && config_load(argv[i + 1], &cfg) != 0) return 2;
    for (int i = 1; i < argc; ++i) {
        const int has = i + 1 < argc;
        if (!strcmp(argv[i], "--config")) ++i;
        else if (!strcmp(argv[i], "--out") && has) strncpy(cfg.out_file, argv[++i], sizeof cfg.out_file - 1);
        else if (!strcmp(argv[i], "--noise-file") && has) strncpy(cfg.noise_file, argv[++i], sizeof cfg.noise_file - 1);
        else if (!strcmp(argv[i], "--noise-mode") && has) {
            ++i;
            if (!strcmp(argv[i], "spec")) cfg.noise_mode = NOISE_SPEC;
            else if (!strcmp(argv[i], "simulink")) cfg.noise_mode = NOISE_SIMULINK;
            else { fprintf(stderr, "bad --noise-mode\n"); return 2; }
        } else { fprintf(stderr, "unknown/incomplete argument '%s'\n", argv[i]); return 2; }
    }
    const uint32_t base = cfg.base_rate_hz;
    const uint32_t rates[4] = {cfg.dynamics_hz, cfg.actuator_hz, cfg.controller_hz, cfg.sensor_hz};
    for (int i = 0; i < 4; ++i)
        if (rates[i] == 0 || base % rates[i] != 0) { fprintf(stderr, "every module rate must divide base_rate_hz\n"); return 2; }

    static Bus bus;                                    /* zero-initialised */
    Sensor sensor; Controller controller; Dynamics dynamics; Actuator actuator; Logger logger;
    logger.bus = &bus; logger.dt = 1.0 / base; logger.f = NULL;

    if (dynamics_init(&dynamics, &bus, &cfg)) { fprintf(stderr, "dynamics init failed\n"); return 1; }
    if (sensor_init(&sensor, &bus, &cfg)) return 1;
    if (controller_init(&controller, &bus, &cfg)) { fprintf(stderr, "controller init failed (Riccati)\n"); return 1; }
    if (actuator_init(&actuator, &bus, &cfg)) { fprintf(stderr, "actuator init failed\n"); return 1; }
    if (logger_open(&logger, cfg.out_file)) { fprintf(stderr, "cannot open %s\n", cfg.out_file); return 1; }

    Scheduler sched = {0};                             /* execution order inside a tick == Simulink data-flow order */
    sched_add(&sched, "sensor", base / cfg.sensor_hz, 0, sensor_task, &sensor);
    sched_add(&sched, "controller", base / cfg.controller_hz, 0, controller_task, &controller);
    sched_add(&sched, "actuator", base / cfg.actuator_hz, 0, actuator_task, &actuator);
    sched_add(&sched, "logger", 1, 0, logger_task, &logger);
    sched_add(&sched, "dynamics", base / cfg.dynamics_hz, 0, dynamics_task, &dynamics);

    const uint32_t n_ticks = (uint32_t)llround(cfg.t_end_s * base);
    for (uint32_t k = 0; k <= n_ticks; ++k) sched_run_tick(&sched, k);   /* row k = state at t=k/base, before the step */
    logger_close(&logger);
    sensor_free(&sensor);

    const TruthMsg t = bus_get_truth(&bus);
    const double *K = controller.K[controller.active];
    printf("K (3x6):\n");
    for (int i = 0; i < 3; ++i) { for (int j = 0; j < 6; ++j) printf(" %10.6f", K[i * 6 + j]); printf("\n"); }
    printf("Riccati solves: %u\n", controller.solves);
    printf("final euler [deg]: %.4f %.4f %.4f  | final |w| [deg/s]: %.5f\n", t.euler[0] * MC_RAD2DEG, t.euler[1] * MC_RAD2DEG,
           t.euler[2] * MC_RAD2DEG, sqrt((double)(t.w[0] * t.w[0] + t.w[1] * t.w[1] + t.w[2] * t.w[2])) * MC_RAD2DEG);
    printf("wrote %s\n", cfg.out_file);
    return 0;
}
