/* Quaternion helpers. Convention of the Simulink model: scalar LAST, q = [x y z w], Hamilton product. */
#include "mc.h"

void quat_normalize(const real_t q[4], real_t out[4]) {
    const real_t n = (real_t)sqrt((double)(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]));
    const real_t s = (n > (real_t)1e-12) ? (real_t)1 / n : (real_t)1;
    for (int i = 0; i < 4; ++i) out[i] = q[i] * s;
}

/* a (x) b  -- verified numerically against the 'Quaternion Multiplication' subsystem of the .slx */
void quat_mul(const real_t a[4], const real_t b[4], real_t out[4]) {
    real_t r[4];                                 /* local result: out may alias a or b */
    r[0] = a[3] * b[0] + b[3] * a[0] + (a[1] * b[2] - a[2] * b[1]);
    r[1] = a[3] * b[1] + b[3] * a[1] + (a[2] * b[0] - a[0] * b[2]);
    r[2] = a[3] * b[2] + b[3] * a[2] + (a[0] * b[1] - a[1] * b[0]);
    r[3] = a[3] * b[3] - (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]);
    for (int i = 0; i < 4; ++i) out[i] = r[i];
}

/* 'Error Quaternion' subsystem: q_err = q_c^-1 (x) q_meas, where q_c^-1 = [-x -y -z w] .* (conjugate) */
void quat_error(const real_t q_cmd[4], const real_t q_meas[4], real_t out[4]) {
    const real_t inv[4] = {-q_cmd[0], -q_cmd[1], -q_cmd[2], q_cmd[3]};
    quat_mul(inv, q_meas, out);
}

void eul2quat_zyx(real_t yaw, real_t pitch, real_t roll, real_t q[4]) {
    const real_t cz = (real_t)cos((double)yaw / 2), sz = (real_t)sin((double)yaw / 2);
    const real_t cy = (real_t)cos((double)pitch / 2), sy = (real_t)sin((double)pitch / 2);
    const real_t cx = (real_t)cos((double)roll / 2), sx = (real_t)sin((double)roll / 2);
    q[0] = cz * cy * sx - sz * sy * cx;
    q[1] = cz * sy * cx + sz * cy * sx;
    q[2] = sz * cy * cx - cz * sy * sx;
    q[3] = cz * cy * cx + sz * sy * sx;
}

void quat2eul_zyx(const real_t q[4], real_t eul[3]) {
    const real_t x = q[0], y = q[1], z = q[2], w = q[3];
    real_t s = 2 * (w * y - z * x);
    if (s > 1) s = 1;
    if (s < -1) s = -1;
    eul[0] = (real_t)atan2((double)(2 * (w * z + x * y)), (double)(1 - 2 * (y * y + z * z)));
    eul[1] = (real_t)asin((double)s);
    eul[2] = (real_t)atan2((double)(2 * (w * x + y * z)), (double)(1 - 2 * (x * x + y * y)));
}

/* Attitude matrix (ECI -> body); equals the 'quat_attitude_matrix' of the Disturbance subsystem. */
void quat2dcm(const real_t q[4], real_t A[9]) {
    const real_t q1 = q[0], q2 = q[1], q3 = q[2], q4 = q[3];
    A[0] = q1 * q1 - q2 * q2 - q3 * q3 + q4 * q4; A[1] = 2 * (q1 * q2 + q3 * q4);               A[2] = 2 * (q1 * q3 - q2 * q4);
    A[3] = 2 * (q1 * q2 - q3 * q4);               A[4] = -q1 * q1 + q2 * q2 - q3 * q3 + q4 * q4; A[5] = 2 * (q2 * q3 + q1 * q4);
    A[6] = 2 * (q1 * q3 + q2 * q4);               A[7] = 2 * (q2 * q3 - q1 * q4);               A[8] = -q1 * q1 - q2 * q2 + q3 * q3 + q4 * q4;
}
