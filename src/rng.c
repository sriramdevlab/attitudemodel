/* PCG32 + Marsaglia polar Gaussian. Deterministic, allocation-free. */
#include "mc.h"

static uint32_t next_u32(Rng *r) {
    const uint64_t old = r->state;
    r->state = old * 6364136223846793005ULL + r->inc;
    const uint32_t xorshifted = (uint32_t)(((old >> 18u) ^ old) >> 27u);
    const uint32_t rot = (uint32_t)(old >> 59u);
    return (xorshifted >> rot) | (xorshifted << ((~rot + 1u) & 31u));
}
static double uniform01(Rng *r) { return (next_u32(r) + 0.5) * (1.0 / 4294967296.0); }   /* (0,1) */

void rng_seed(Rng *r, uint64_t seed) {
    r->state = 0; r->inc = (0xda3e39cb94b95bdbULL << 1u) | 1u; r->have_spare = 0; r->spare = 0;
    next_u32(r); r->state += seed; next_u32(r);
}
double rng_gauss(Rng *r) {
    if (r->have_spare) { r->have_spare = 0; return r->spare; }
    double u, v, s;
    do { u = 2 * uniform01(r) - 1; v = 2 * uniform01(r) - 1; s = u * u + v * v; } while (s >= 1.0 || s == 0.0);
    const double m = sqrt(-2.0 * log(s) / s);
    r->spare = v * m; r->have_spare = 1;
    return u * m;
}
