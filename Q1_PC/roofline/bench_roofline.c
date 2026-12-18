/* bench_roofline.c : plafonds du modele roofline (Q1, CSC_5RO06_TA 2026).
 *
 * Mesure sur la machine :
 *   - la performance crete en calcul (GFLOP/s) : FMA scalaire et FMA AVX2 (256 bits)
 *   - la bande passante (GB/s) pour des tableaux dans L2, L3 et DRAM
 *
 * Compiler : gcc -O3 -march=native -fopenmp bench_roofline.c -o bench -lm
 * Lancer   : OMP_NUM_THREADS=8 OMP_PLACES=cores OMP_PROC_BIND=close ./bench
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <omp.h>
#include <immintrin.h>

#define REPS 5

static double now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

/* ---------------- calcul : 12 chaines FMA independantes ---------------- */

/* 12 accumulateurs > latence FMA (4 cycles) x 2 ports : les unites restent pleines */
__attribute__((noinline))
static double fma_avx2(long iters)
{
    const __m256d m = _mm256_set1_pd(0.999999), a = _mm256_set1_pd(1e-7);
    /* valeurs initiales toutes differentes : sinon gcc fusionne les chaines identiques */
    __m256d c0 = _mm256_set1_pd(1.00), c1 = _mm256_set1_pd(1.01), c2 = _mm256_set1_pd(1.02),
            c3 = _mm256_set1_pd(1.03), c4 = _mm256_set1_pd(1.04), c5 = _mm256_set1_pd(1.05),
            c6 = _mm256_set1_pd(1.06), c7 = _mm256_set1_pd(1.07), c8 = _mm256_set1_pd(1.08),
            c9 = _mm256_set1_pd(1.09), c10 = _mm256_set1_pd(1.10), c11 = _mm256_set1_pd(1.11);
    for (long i = 0; i < iters; ++i) {
        c0 = _mm256_fmadd_pd(c0, m, a);   c1 = _mm256_fmadd_pd(c1, m, a);
        c2 = _mm256_fmadd_pd(c2, m, a);   c3 = _mm256_fmadd_pd(c3, m, a);
        c4 = _mm256_fmadd_pd(c4, m, a);   c5 = _mm256_fmadd_pd(c5, m, a);
        c6 = _mm256_fmadd_pd(c6, m, a);   c7 = _mm256_fmadd_pd(c7, m, a);
        c8 = _mm256_fmadd_pd(c8, m, a);   c9 = _mm256_fmadd_pd(c9, m, a);
        c10 = _mm256_fmadd_pd(c10, m, a); c11 = _mm256_fmadd_pd(c11, m, a);
    }
    __m256d s = _mm256_add_pd(_mm256_add_pd(_mm256_add_pd(c0, c1), _mm256_add_pd(c2, c3)),
                _mm256_add_pd(_mm256_add_pd(c4, c5), _mm256_add_pd(c6, c7)));
    s = _mm256_add_pd(s, _mm256_add_pd(_mm256_add_pd(c8, c9), _mm256_add_pd(c10, c11)));
    double out[4];
    _mm256_storeu_pd(out, s);
    return out[0] + out[1] + out[2] + out[3];
}

/* meme chose en scalaire ; vectorisation interdite pour garder 1 double / instruction */
__attribute__((noinline, optimize("no-tree-vectorize", "no-tree-slp-vectorize")))
static double fma_scalar(long iters)
{
    const double m = 0.999999, a = 1e-7;
    double c0 = 1.00, c1 = 1.01, c2 = 1.02, c3 = 1.03, c4 = 1.04, c5 = 1.05,
           c6 = 1.06, c7 = 1.07, c8 = 1.08, c9 = 1.09, c10 = 1.10, c11 = 1.11;
    for (long i = 0; i < iters; ++i) {
        c0 = fma(c0, m, a);   c1 = fma(c1, m, a);   c2 = fma(c2, m, a);
        c3 = fma(c3, m, a);   c4 = fma(c4, m, a);   c5 = fma(c5, m, a);
        c6 = fma(c6, m, a);   c7 = fma(c7, m, a);   c8 = fma(c8, m, a);
        c9 = fma(c9, m, a);   c10 = fma(c10, m, a); c11 = fma(c11, m, a);
    }
    return c0 + c1 + c2 + c3 + c4 + c5 + c6 + c7 + c8 + c9 + c10 + c11;
}

static double peak_gflops(int avx2, long iters)
{
    const double flops_per_iter = 12.0 * 2.0 * (avx2 ? 4.0 : 1.0);
    double best = 0.0, sink = 0.0;
    for (int r = 0; r < REPS; ++r) {
        double t0 = 0.0, t1 = 0.0;
        #pragma omp parallel reduction(+ : sink)
        {
            #pragma omp barrier
            #pragma omp master
            t0 = now();
            sink += avx2 ? fma_avx2(iters) : fma_scalar(iters);
            #pragma omp barrier
            #pragma omp master
            t1 = now();
        }
        const double g = flops_per_iter * (double)iters * omp_get_max_threads() / (t1 - t0) * 1e-9;
        if (g > best) best = g;
    }
    if (sink == 42.0) printf("#\n");
    return best;
}

/* ---------------- memoire : a[i] = a[i]*s + t  (lecture 8 B + ecriture 8 B) ----------------
 * Meme motif d'acces que la mise a jour de covariance V2 (row[j] -= ...) : 16 octets / element. */
static double bandwidth_gbs(size_t total_bytes)
{
    const size_t n = total_bytes / sizeof(double);
    double *a = aligned_alloc(64, n * sizeof(double));
    if (!a) { perror("alloc"); exit(1); }

    #pragma omp parallel for schedule(static)
    for (size_t i = 0; i < n; ++i) a[i] = 1.0;    /* premier contact par le thread proprietaire */

    /* ~4 GB traites par mesure, au moins 3 passes */
    long passes = (long)(4e9 / (double)total_bytes);
    if (passes < 3) passes = 3;

    const double s = 0.999999, t = 1e-6;
    double best = 0.0;
    for (int r = 0; r < REPS; ++r) {
        const double t0 = now();
        #pragma omp parallel
        for (long p = 0; p < passes; ++p) {
            #pragma omp for schedule(static) nowait
            for (size_t i = 0; i < n; ++i) a[i] = a[i] * s + t;
        }
        const double t1 = now();
        const double g = 16.0 * (double)n * (double)passes / (t1 - t0) * 1e-9;
        if (g > best) best = g;
    }
    double chk = 0.0;
    for (size_t i = 0; i < n; i += 4096) chk += a[i];
    if (chk == 42.0) printf("#\n");
    free(a);
    return best;
}

int main(void)
{
    const int T = omp_get_max_threads();
    printf("threads=%d\n", T);
    printf("peak_scalar_fma_gflops=%.2f\n", peak_gflops(0, 200000000L));
    printf("peak_avx2_fma_gflops=%.2f\n", peak_gflops(1, 200000000L));
    /* L2 : 256 KiB par thread (L2 = 1.25 MiB / coeur) ;
     * L3 : 20 MiB au total (> 8 x L2 = 10 MiB, < L3 = 24 MiB) ;
     * DRAM : 1 GiB au total */
    printf("bw_L2_gbs=%.2f\n", bandwidth_gbs((size_t)T * 256 * 1024));
    printf("bw_L3_gbs=%.2f\n", bandwidth_gbs((size_t)20 * 1024 * 1024));
    printf("bw_DRAM_gbs=%.2f\n", bandwidth_gbs((size_t)1024 * 1024 * 1024));
    return 0;
}
