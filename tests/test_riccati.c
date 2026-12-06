/* Unit test: CARE residual + gain structure for the nominal (h = 0) plant. */
#include <math.h>
#include <stdio.h>
#include "mc.h"
int main(void) {
    const double J[9] = {2.1, 0, 0.01, 0, 2.3, -0.03, 0.01, -0.03, 1.72};
    double Ji[9], A[36] = {0}, B[18] = {0}, Q[36] = {0}, R[9] = {0}, P[36], K[18];
    if (mat_inverse(J, Ji, 3)) return 1;
    for (int i = 0; i < 3; ++i) { A[i * 6 + 3 + i] = 0.5; R[i * 3 + i] = 10; for (int j = 0; j < 3; ++j) B[(3 + i) * 3 + j] = Ji[i * 3 + j]; }
    for (int i = 0; i < 6; ++i) Q[i * 6 + i] = 0.01;
    int it = 0;
    if (solve_care(A, B, Q, R, P, &it)) { puts("FAIL: no convergence"); return 1; }
    /* residual = A'P + PA - P B R^-1 B' P + Q */
    double At[36], Rinv[9], Bt[18], BR[18], G[36], t1[36], t2[36], t3[36], t4[36], res[36];
    mat_transpose(A, At, 6, 6); mat_inverse(R, Rinv, 3); mat_transpose(B, Bt, 6, 3);
    mat_mul(B, Rinv, BR, 6, 3, 3); mat_mul(BR, Bt, G, 6, 3, 6);
    mat_mul(At, P, t1, 6, 6, 6); mat_mul(P, A, t2, 6, 6, 6); mat_mul(P, G, t3, 6, 6, 6); mat_mul(t3, P, t4, 6, 6, 6);
    for (int k = 0; k < 36; ++k) res[k] = t1[k] + t2[k] - t4[k] + Q[k];
    const double r = mat_frobenius(res, 36) / mat_frobenius(Q, 36);
    lqr_gain(A, B, Q, R, K, NULL);
    printf("iterations = %d\nrelative CARE residual = %.3e\nK(0,0) = %.9f  expected sqrt(Q/R) = %.9f\n", it, r, K[0], sqrt(0.01 / 10));
    return (r < 1e-10 && fabs(K[0] - sqrt(0.001)) < 1e-9) ? 0 : 1;
}
