/* bench_roofline_arm.c : plafonds du modele roofline sur le Cortex-A9 (Q2, CSC_5RO06_TA 2026).
 *
 * Version bare-metal de Q1_PC/roofline/bench_roofline.c. Mesure sur la Zybo :
 *   - la performance crete en double (GFLOP/s) : VFPv3 scalaire uniquement,
 *     car le NEON du Cortex-A9 ne calcule pas en double ;
 *   - la bande passante (GB/s) pour des tableaux dans L1, L2 et DDR.
 *
 * Compile par run_roofline_arm.sh (arm-none-eabi-gcc + BSP de zybo_ps_platform),
 * lance sur la carte par ../xsdb_run.tcl, sortie UART lue par ../serial_log.py.
 */
#include <stdio.h>

#include "xparameters.h"
#include "xiltimer.h" /* XTime, XTime_GetTime */
#include "sleep.h"    /* usleep : demarre le Global Timer */

#define REPS 5

/* Global Timer du Cortex-A9 : CPU / 2 */
#define TIMER_HZ ((double)XPAR_CPU_CORE_CLOCK_FREQ_HZ / 2.0)

/* L1 D = 32 KiB, L2 = 512 KiB, DDR = 1 GiB */
#define L1_BYTES   (16u * 1024u)
#define L2_BYTES   (256u * 1024u)
#define DRAM_BYTES (32u * 1024u * 1024u)

static double buf[DRAM_BYTES / sizeof(double)] __attribute__((aligned(64)));

static double now(void)
{
    XTime t;

    XTime_GetTime(&t);

    return (double)t / TIMER_HZ;
}

/* ---------------- calcul : 12 chaines multiply-add independantes ----------------
 * 12 accumulateurs couvrent la latence du VMLA.F64 : l'unite flottante reste pleine.
 * Forme c = c + c*m : VMLA fait d = d + x*y, chaque chaine accumule dans son propre
 * registre. (Avec c = c*m + a, gcc passe tout par un seul registre -> chaines serialisees.)
 * m = -1e-7 : decroissance lente (~e^-2 en 20 M iterations), ni debordement ni denormaux. */
__attribute__((noinline))
static double mla_scalar(long iters)
{
    /* volatile : empeche gcc de propager la constante dans la boucle */
    volatile double vm = -1e-7;
    const double m = vm;
    /* valeurs initiales toutes differentes : sinon gcc fusionne les chaines identiques */
    double c0 = 1.00, c1 = 1.01, c2 = 1.02, c3 = 1.03, c4 = 1.04, c5 = 1.05,
           c6 = 1.06, c7 = 1.07, c8 = 1.08, c9 = 1.09, c10 = 1.10, c11 = 1.11;

    for (long i = 0; i < iters; ++i) {
        c0 += c0 * m;   c1 += c1 * m;   c2 += c2 * m;   c3 += c3 * m;
        c4 += c4 * m;   c5 += c5 * m;   c6 += c6 * m;   c7 += c7 * m;
        c8 += c8 * m;   c9 += c9 * m;   c10 += c10 * m; c11 += c11 * m;
    }

    return c0 + c1 + c2 + c3 + c4 + c5 + c6 + c7 + c8 + c9 + c10 + c11;
}

static double peak_gflops(long iters)
{
    double best = 0.0, sink = 0.0;

    for (int r = 0; r < REPS; ++r) {
        const double t0 = now();
        sink += mla_scalar(iters);
        const double t1 = now();
        const double g = 12.0 * 2.0 * (double)iters / (t1 - t0) * 1e-9;
        if (g > best) best = g;
    }
    if (sink == 42.0) printf("#\n");

    return best;
}

/* ---------------- memoire : a[i] = a[i]*s + t  (lecture 8 B + ecriture 8 B) ----------------
 * Meme motif d'acces que la mise a jour de covariance V2 (row[j] -= ...) : 16 octets / element. */
static double bandwidth_gbs(unsigned bytes)
{
    const unsigned n = bytes / sizeof(double);
    double *a = buf;

    for (unsigned i = 0; i < n; ++i) a[i] = 1.0;

    /* ~512 MB traites par mesure, au moins 3 passes */
    long passes = (long)(512e6 / (double)bytes);
    if (passes < 3) passes = 3;

    volatile double vs = 0.999999, vt = 1e-6;
    const double s = vs, t = vt;
    double best = 0.0;

    for (int r = 0; r < REPS; ++r) {
        const double t0 = now();
        for (long p = 0; p < passes; ++p) {
            for (unsigned i = 0; i < n; ++i) a[i] = a[i] * s + t;
            /* barriere : sinon -O3 fusionne deux passes en registres (moitie du trafic) */
            __asm__ volatile("" ::: "memory");
        }
        const double t1 = now();
        const double g = 16.0 * (double)n * (double)passes / (t1 - t0) * 1e-9;
        if (g > best) best = g;
    }

    double chk = 0.0;
    for (unsigned i = 0; i < n; i += 512) chk += a[i];
    if (chk == 42.0) printf("#\n");

    return best;
}

int main(void)
{
    usleep(1); /* xiltimer : demarre le Global Timer (XTime_GetTime ne le fait pas) */

    printf("platform=Zynq-7000 Cortex-A9 bare-metal (Vitis standalone)\n");
    printf("cpu_hz=%u\n", (unsigned)XPAR_CPU_CORE_CLOCK_FREQ_HZ);
    printf("peak_scalar_gflops=%.4f\n", peak_gflops(20000000L));
    printf("bw_L1_gbs=%.4f\n", bandwidth_gbs(L1_BYTES));
    printf("bw_L2_gbs=%.4f\n", bandwidth_gbs(L2_BYTES));
    printf("bw_DRAM_gbs=%.4f\n", bandwidth_gbs(DRAM_BYTES));
    /* marqueur de fin attendu par serial_log.py */
    printf("AUTO_CAMPAIGN_COMPLETE=YES\n");

    return 0;
}
