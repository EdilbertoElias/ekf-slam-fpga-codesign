/* bench_q4.c : mesure de l'accelerateur du downdate sur la carte (Q4, CSC_5RO06_TA 2026).
 *
 * Pour plusieurs dimensions n, applique R downdates successifs a la meme matrice :
 *   - en logiciel sur l'ARM (variante V2, comme en Q2) ;
 *   - sur l'accelerateur (acc_downdate : flush cache + calcul FPGA + invalidation).
 * Puis compare les deux matrices 835 x 835 bit a bit et affiche une ligne par n :
 *   BENCH|n=..|reps=..|sw_us=..|hw_us=..|flush_us=..|compute_us=..|inval_us=..|speedup=..|...
 * Temps par appel, en microsecondes (Global Timer, CPU/2).
 * Sortie UART lue par ../../Q2_ARM/serial_log.py (marqueur final AUTO_CAMPAIGN_COMPLETE). */
#include <stdio.h>
#include <string.h>

#include "xparameters.h"
#include "xiltimer.h"
#include "sleep.h"
#include "acc_hw.h"

#define NMAX 835                                   /* = EKF_NMAX : pas des lignes de P */
#define TIMER_HZ ((double)XPAR_CPU_CORE_CLOCK_FREQ_HZ / 2.0)

static double P0[NMAX * NMAX]   __attribute__((aligned(64)));
static double P_sw[NMAX * NMAX] __attribute__((aligned(64)));
static double P_hw[NMAX * NMAX] __attribute__((aligned(64)));
static double K[2 * NMAX]       __attribute__((aligned(64)));
static double PHt[2 * NMAX]     __attribute__((aligned(64)));
static double ph0[NMAX], ph1[NMAX];

/* reference logicielle : variante V2 de ekf_arm.c (sans la symetrisation periodique) */
static void sw_downdate(double *P, int n)
{
    for (int j = 0; j < n; ++j) {
        ph0[j] = PHt[2 * j];
        ph1[j] = PHt[2 * j + 1];
    }
    for (int i = 0; i < n; ++i) {
        const double a = K[2 * i], b = K[2 * i + 1];
        double *restrict row = &P[(long)i * NMAX];
        for (int j = 0; j < n; ++j)
            row[j] -= a * ph0[j] + b * ph1[j];
    }
}

static unsigned int g_seed = 12345u;
static double rnd(void)
{
    g_seed = g_seed * 1103515245u + 12345u;
    return (double)(g_seed >> 8) / 16777216.0 - 0.5;
}

static double us(unsigned long long ticks) { return (double)ticks / TIMER_HZ * 1e6; }

int main(void)
{
    static const int sizes[] = {16, 64, 128, 256, 400, 600, 835};
    int fails = 0;

    usleep(1); /* xiltimer : demarre le Global Timer */
    printf("\nQ4 BENCH : accelerateur downdate (base 0x%08x)\n", (unsigned)ACC_BASEADDR);
    if (acc_init() != 0) {
        printf("ERREUR : l'accelerateur ne repond pas (bitstream charge ?)\n");
        printf("BENCH_STATUS=FAIL\nAUTO_CAMPAIGN_COMPLETE=YES\n");
        return 1;
    }

    for (unsigned s = 0; s < sizeof sizes / sizeof sizes[0]; ++s) {
        const int n = sizes[s];
        const int reps = n <= 64 ? 200 : (n <= 256 ? 20 : 5);
        AccTimes t = {0, 0, 0, 0};
        XTime a, b;

        for (int k = 0; k < NMAX * NMAX; ++k) P0[k] = rnd();
        for (int k = 0; k < 2 * NMAX; ++k) { K[k] = rnd(); PHt[k] = rnd(); }
        memcpy(P_sw, P0, sizeof P0);
        memcpy(P_hw, P0, sizeof P0);

        XTime_GetTime(&a);
        for (int r = 0; r < reps; ++r) sw_downdate(P_sw, n);
        XTime_GetTime(&b);
        const double sw = us((unsigned long long)(b - a)) / reps;

        XTime_GetTime(&a);
        for (int r = 0; r < reps; ++r) acc_downdate(P_hw, K, PHt, n, NMAX, &t);
        XTime_GetTime(&b);
        const double hw = us((unsigned long long)(b - a)) / reps;

        int diff = 0;
        for (int k = 0; k < NMAX * NMAX; ++k)
            if (memcmp(&P_sw[k], &P_hw[k], sizeof(double)) != 0) ++diff;
        fails += diff != 0;

        const double comp = us(t.compute) / reps;
        printf("BENCH|n=%d|reps=%d|sw_us=%.1f|hw_us=%.1f|flush_us=%.1f|compute_us=%.1f"
               "|inval_us=%.1f|speedup=%.2f|compute_GBs=%.3f|diff=%d\n",
               n, reps, sw, hw, us(t.flush) / reps, comp, us(t.inval) / reps, sw / hw,
               16.0 * n * n / (comp * 1e-6) * 1e-9, diff);
    }

    printf("BENCH_STATUS=%s\n", fails ? "FAIL" : "PASS");
    printf("AUTO_CAMPAIGN_COMPLETE=YES\n");
    return 0;
}
