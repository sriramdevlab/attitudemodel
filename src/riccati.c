/* Continuous-time algebraic Riccati equation  A'P + PA - P B R^-1 B' P + Q = 0  and the LQR gain K = R^-1 B' P.
 * Replaces MATLAB icare (called through coder.extrinsic in the Simulink model, so not portable).
 * Method: Roberts' matrix-sign-function iteration on the 12x12 Hamiltonian H = [A  -G; -Q  -A'], G = B R^-1 B'.
 * Z <- (c Z + Z^-1 / c)/2 converges to sign(H) = S; then  [S12; S22+I] P = -[S11+I; S21]  (least squares). */
#include <string.h>
#include "mc.h"

int solve_care(const double A[36], const double B[18], const double Q[36], const double R[9], double P[36], int *iters) {
    enum { n = 6, N = 12 };
    double Rinv[9], BR[18], Bt[18], G[36], At[36], Z[144], Zi[144], Zn[144], diff[144];

    if (mat_inverse(R, Rinv, 3) != 0) return -1;
    mat_mul(B, Rinv, BR, 6, 3, 3);
    mat_transpose(B, Bt, 6, 3);
    mat_mul(BR, Bt, G, 6, 3, 6);                 /* G = B R^-1 B' */
    mat_transpose(A, At, 6, 6);

    for (int i = 0; i < n; ++i)                  /* build Hamiltonian */
        for (int j = 0; j < n; ++j) {
            Z[i * N + j] = A[i * n + j];
            Z[i * N + j + n] = -G[i * n + j];
            Z[(i + n) * N + j] = -Q[i * n + j];
            Z[(i + n) * N + j + n] = -At[i * n + j];
        }

    int converged = 0;
    for (int it = 0; it < 100; ++it) {
        if (mat_inverse(Z, Zi, N) != 0) return -1;
        const double c = sqrt(mat_frobenius(Zi, 144) / mat_frobenius(Z, 144));   /* norm scaling speeds convergence */
        for (int k = 0; k < 144; ++k) { Zn[k] = 0.5 * (c * Z[k] + Zi[k] / c); diff[k] = Zn[k] - Z[k]; }
        const double delta = mat_frobenius(diff, 144);
        memcpy(Z, Zn, sizeof Z);
        if (iters) *iters = it + 1;
        if (delta <= 1e-13 * mat_frobenius(Z, 144)) { converged = 1; break; }
    }
    if (!converged) return -1;

    double M[72], Rhs[72], Mt[72], MtM[36], MtMinv[36], MtRhs[36];
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
            M[i * n + j] = Z[i * N + j + n];                                       /* S12      */
            M[(i + n) * n + j] = Z[(i + n) * N + j + n] + (i == j ? 1.0 : 0.0);   /* S22 + I  */
            Rhs[i * n + j] = -(Z[i * N + j] + (i == j ? 1.0 : 0.0));              /* -(S11+I) */
            Rhs[(i + n) * n + j] = -Z[(i + n) * N + j];                           /* -S21     */
        }
    mat_transpose(M, Mt, 12, 6);
    mat_mul(Mt, M, MtM, 6, 12, 6);               /* normal equations of the 12x6 least-squares problem */
    if (mat_inverse(MtM, MtMinv, 6) != 0) return -1;
    mat_mul(Mt, Rhs, MtRhs, 6, 12, 6);
    mat_mul(MtMinv, MtRhs, P, 6, 6, 6);
    for (int i = 0; i < n; ++i)                  /* symmetrise */
        for (int j = i + 1; j < n; ++j) { const double s = 0.5 * (P[i * n + j] + P[j * n + i]); P[i * n + j] = P[j * n + i] = s; }
    return 0;
}

int lqr_gain(const double A[36], const double B[18], const double Q[36], const double R[9], double K[18], int *iters) {
    double P[36], Rinv[9], Bt[18], BtP[18];
    if (solve_care(A, B, Q, R, P, iters) != 0) return -1;
    if (mat_inverse(R, Rinv, 3) != 0) return -1;
    mat_transpose(B, Bt, 6, 3);
    mat_mul(Bt, P, BtP, 3, 6, 6);
    mat_mul(Rinv, BtP, K, 3, 3, 6);
    return 0;
}
