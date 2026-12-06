/* Small dense linear algebra, row-major, double. */
#include <string.h>
#include "mc.h"

void mat_mul(const double *a, const double *b, double *c, int r, int k, int n) {
    for (int i = 0; i < r; ++i)
        for (int j = 0; j < n; ++j) {
            double s = 0.0;
            for (int p = 0; p < k; ++p) s += a[i * k + p] * b[p * n + j];
            c[i * n + j] = s;
        }
}

void mat_transpose(const double *a, double *b, int r, int c) {
    for (int i = 0; i < r; ++i)
        for (int j = 0; j < c; ++j) b[j * r + i] = a[i * c + j];
}

double mat_frobenius(const double *a, int n_elems) {
    double s = 0.0;
    for (int i = 0; i < n_elems; ++i) s += a[i] * a[i];
    return sqrt(s);
}

/* Gauss-Jordan with partial pivoting. Works on local copies, so 'a' and 'out' may alias. */
int mat_inverse(const double *a_in, double *out, int n) {
    double a[144], o[144];                      /* n <= 12 */
    if (n < 1 || n > 12) return -1;
    memcpy(a, a_in, sizeof(double) * (size_t)(n * n));
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) o[i * n + j] = (i == j) ? 1.0 : 0.0;

    for (int c = 0; c < n; ++c) {
        int p = c;
        double best = fabs(a[c * n + c]);
        for (int r = c + 1; r < n; ++r)
            if (fabs(a[r * n + c]) > best) { best = fabs(a[r * n + c]); p = r; }
        if (best < 1e-14) return -1;            /* singular */
        if (p != c)
            for (int j = 0; j < n; ++j) {       /* swap rows c and p in both matrices */
                double t = a[c * n + j]; a[c * n + j] = a[p * n + j]; a[p * n + j] = t;
                t = o[c * n + j]; o[c * n + j] = o[p * n + j]; o[p * n + j] = t;
            }
        const double inv_p = 1.0 / a[c * n + c];
        for (int j = 0; j < n; ++j) { a[c * n + j] *= inv_p; o[c * n + j] *= inv_p; }
        for (int r = 0; r < n; ++r) {           /* eliminate column c from every other row */
            if (r == c) continue;
            const double f = a[r * n + c];
            if (f == 0.0) continue;
            for (int j = 0; j < n; ++j) { a[r * n + j] -= f * a[c * n + j]; o[r * n + j] -= f * o[c * n + j]; }
        }
    }
    memcpy(out, o, sizeof(double) * (size_t)(n * n));
    return 0;
}
