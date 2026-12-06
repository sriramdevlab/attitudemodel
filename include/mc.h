/* mc.h -- everything shared by all modules: types, config, messages, bus, module APIs.
 * Plain C99. No malloc in the flight path. Matrices are row-major flat arrays: A[i*cols + j]. */
#ifndef MC_H
#define MC_H
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef MC_USE_FLOAT
typedef float real_t;              /* Cortex-M4F: single-precision FPU */
#else
typedef double real_t;
#endif
#define MC_PI      3.14159265358979323846
#define MC_DEG2RAD (MC_PI / 180.0)
#define MC_RAD2DEG (180.0 / MC_PI)

/* ------------------------------------------------------------------ configuration */
typedef enum { NOISE_SIMULINK = 0, NOISE_SPEC = 1 } NoiseMode;

typedef struct {
    double t_end_s;
    uint32_t base_rate_hz, dynamics_hz, actuator_hz, controller_hz, sensor_hz;
    double q_diag[6], r_diag[3];                 /* LQR weights (Inputs.m) */
    double J[9];                                 /* inertia, row-major */
    double wheel_inertia, wheel_alpha, wheel_beta;
    int pinv_uses_radian_bug;                    /* Inputs.m evaluates cos(45) in radians */
    int couple_wheel_momentum;                   /* Simulink feeds constant hw=0 to the dynamics */
    double initial_hw[4];
    double euler_cmd_deg[3], euler_init_deg[3], w_init_dps[3], w_desired_dps[3];
    double dist_amp, dist_freq_rad_s, dist_ts_s; /* sine disturbance, sample time 0.1 s */
    NoiseMode noise_mode;
    double noise_cov, noise_ts_s;
    uint32_t seed;
    double sigma_att_deg, sigma_rate_dps;
    char noise_file[256], out_file[256];
} Config;

void config_defaults(Config *c);                 /* = Inputs.m values */
int  config_load(const char *path, Config *c);   /* host only; returns 0 on success */

/* ------------------------------------------------------------------ messages (Simulink Goto/From tags) */
typedef struct { real_t q[4], w[3], euler[3], h_wheel_bf[3]; } TruthMsg;  /* Dynamics -> all */
typedef struct { real_t q[4], w[3]; uint32_t seq; } MeasMsg;              /* Sensor -> Controller */
typedef struct { real_t tau[3], q_err[4]; } CmdMsg;                       /* Controller -> Dynamics/Actuator */
typedef struct { real_t torque[4], rate[4], momentum[4]; } WheelMsg;      /* Actuator -> logger */

/* ------------------------------------------------------------------ bus: latest-value mailboxes
 * Simulation: plain copies. Flight (-DMC_RTOS): copies inside a FreeRTOS critical section,
 * so a higher-priority task can never read a half-written message. */
#ifdef MC_RTOS
#include "FreeRTOS.h"
#include "task.h"
#define MC_LOCK()   taskENTER_CRITICAL()
#define MC_UNLOCK() taskEXIT_CRITICAL()
#else
#define MC_LOCK()   ((void)0)
#define MC_UNLOCK() ((void)0)
#endif

typedef struct {
    TruthMsg truth; MeasMsg meas; CmdMsg cmd; WheelMsg wheel;
    volatile uint32_t truth_seq, meas_seq, cmd_seq, wheel_seq;   /* lets a consumer detect stale data */
} Bus;

#define MC_TOPIC(NAME, TYPE)                                                                   \
    static inline void bus_put_##NAME(Bus *b, const TYPE *m) { MC_LOCK(); b->NAME = *m; b->NAME##_seq++; MC_UNLOCK(); } \
    static inline TYPE bus_get_##NAME(const Bus *b) { TYPE c; MC_LOCK(); c = b->NAME; MC_UNLOCK(); return c; }
MC_TOPIC(truth, TruthMsg)
MC_TOPIC(meas, MeasMsg)
MC_TOPIC(cmd, CmdMsg)
MC_TOPIC(wheel, WheelMsg)

/* ------------------------------------------------------------------ linear algebra (double, row-major) */
void   mat_mul(const double *a, const double *b, double *c, int r, int k, int n);  /* c(r x n) = a(r x k) * b(k x n) */
void   mat_transpose(const double *a, double *b, int r, int c);                    /* b(c x r) = a(r x c)' */
int    mat_inverse(const double *a, double *out, int n);                           /* n <= 12; 0 = ok, -1 = singular */
double mat_frobenius(const double *a, int n_elems);

/* ------------------------------------------------------------------ quaternions: scalar LAST [x y z w], Hamilton product */
void quat_normalize(const real_t q[4], real_t out[4]);
void quat_mul(const real_t a[4], const real_t b[4], real_t out[4]);
void quat_error(const real_t q_cmd[4], const real_t q_meas[4], real_t out[4]);     /* q_cmd^-1 (x) q_meas */
void eul2quat_zyx(real_t yaw, real_t pitch, real_t roll, real_t q[4]);             /* MATLAB eul2quat 'ZYX' */
void quat2eul_zyx(const real_t q[4], real_t eul[3]);                               /* MATLAB quat2eul 'ZYX' */
void quat2dcm(const real_t q[4], real_t A[9]);                                     /* ECI -> body */

/* ------------------------------------------------------------------ Riccati / LQR (matrix-sign-function method) */
int solve_care(const double A[36], const double B[18], const double Q[36], const double R[9], double P[36], int *iters);
int lqr_gain(const double A[36], const double B[18], const double Q[36], const double R[9], double K[18], int *iters);

/* ------------------------------------------------------------------ PRNG: PCG32 + Marsaglia polar Gaussian */
typedef struct { uint64_t state, inc; double spare; int have_spare; } Rng;
void   rng_seed(Rng *r, uint64_t seed);
double rng_gauss(Rng *r);

/* ------------------------------------------------------------------ scheduler (fixed-step, multi-rate, cooperative) */
typedef void (*TaskFn)(void *ctx, uint32_t tick);
#define SCHED_MAX_TASKS 8
typedef struct { const char *name; uint32_t period, phase; TaskFn fn; void *ctx; } TaskDef;
typedef struct { TaskDef t[SCHED_MAX_TASKS]; int n; } Scheduler;
int  sched_add(Scheduler *s, const char *name, uint32_t period, uint32_t phase, TaskFn fn, void *ctx);
void sched_run_tick(const Scheduler *s, uint32_t tick);

/* ------------------------------------------------------------------ modules */
typedef struct {
    Bus *bus; Config cfg; Rng rng;
    double *replay; size_t replay_len, replay_pos;   /* optional noise replay (host only) */
    uint32_t n_samples;
} Sensor;
int  sensor_init(Sensor *s, Bus *bus, const Config *cfg);
void sensor_step(Sensor *s, uint32_t tick);
void sensor_task(void *ctx, uint32_t tick);
void sensor_free(Sensor *s);

typedef struct {
    Bus *bus; Config cfg;
    real_t q_cmd[4]; double Jinv[9], Q[36], R[9];
    double K[2][18]; volatile uint8_t active;        /* double buffer: solve into the inactive one, then flip */
    double h_cached[3], h_pending[3], h_tol;
    int have_gain, stale, deferred;
    uint32_t solves; int last_iters;
} Controller;
int  controller_init(Controller *c, Bus *bus, const Config *cfg);
void controller_step(Controller *c, uint32_t tick);
void controller_task(void *ctx, uint32_t tick);
int  controller_refresh_gain(Controller *c);         /* solve for h_pending, install if OK; returns 1 if installed */
void controller_set_deferred(Controller *c, int on, double h_tol);

typedef struct {
    Bus *bus; Config cfg;
    real_t s[7];                                     /* state: q[4], w[3] (q kept un-normalised, like the Simulink integrator) */
    double J[9], Jinv[9], Wdist[12];
    real_t dt; uint32_t dist_div;
} Dynamics;
int  dynamics_init(Dynamics *d, Bus *bus, const Config *cfg);
void dynamics_step(Dynamics *d, uint32_t tick);
void dynamics_task(void *ctx, uint32_t tick);

typedef struct { Bus *bus; Config cfg; double pinv[12]; real_t jw, jw_inv, omega[4], dt; } Actuator;
int  actuator_init(Actuator *a, Bus *bus, const Config *cfg);
void actuator_step(Actuator *a, uint32_t tick);
void actuator_task(void *ctx, uint32_t tick);

typedef struct { Bus *bus; FILE *f; double dt; } Logger;
int  logger_open(Logger *l, const char *path);
void logger_step(Logger *l, uint32_t tick);
void logger_task(void *ctx, uint32_t tick);
void logger_close(Logger *l);

#endif
