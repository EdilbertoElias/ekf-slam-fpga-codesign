/* acc_hw.c : appel de l'accelerateur HLS du downdate depuis l'ARM (Q4).
 *
 * L'accelerateur lit et ecrit la DDR directement (port HP0), sans passer par les caches
 * de l'ARM. A chaque appel :
 *   1) flush   : les lignes de cache modifiees de P, K et PH^T sont ecrites en DDR ;
 *   2) compute : adresses et dimensions dans les registres AXI-Lite, ap_start, attente ap_done ;
 *   3) inval   : les lignes de P presentes en cache sont invalidees, l'ARM relira la DDR.
 * Pin et Pout recoivent la meme adresse (voir Q3 : deux ports pour lire et ecrire en parallele).
 *
 * Maintenance du cache : les fonctions "Range" parcourent la zone ligne par ligne (32 octets).
 * Pour P entiere (5,6 Mo, ~175 000 lignes) c'est plus long que de traiter tout le cache
 * (L1 32 Kio + L2 512 Kio) d'un coup. Au-dessus de ACC_GLOBAL_FLUSH_BYTES, on utilise donc
 * Xil_DCacheFlush() (nettoie et invalide tout le cache) avant ET apres le calcul : apres, un
 * flush global est sur (il ecrit les donnees modifiees au lieu de les jeter) et invalide aussi
 * les lignes de P. */
#include "acc_hw.h"

#include <stdio.h>

#include "xil_cache.h"
#include "xiltimer.h"
#include "xparameters.h"
#include "xdowndate_accel.h"

#ifndef ACC_GLOBAL_FLUSH_BYTES
#define ACC_GLOBAL_FLUSH_BYTES (512u * 1024u)   /* taille du cache L2 */
#endif

/* attente maximale de ap_done : 2 s (le pire cas mesure est de l'ordre de 170 ms) */
#define ACC_TIMEOUT_TICKS ((XTime)(2.0 * (double)XPAR_CPU_CORE_CLOCK_FREQ_HZ / 2.0))

static XDowndate_accel g_acc;

int acc_init(void)
{
    g_acc.Control_BaseAddress = ACC_BASEADDR;
    g_acc.IsReady = XIL_COMPONENT_IS_READY;
    return XDowndate_accel_IsIdle(&g_acc) ? 0 : -1;
}

void acc_downdate(double *P, const double *K, const double *PHt, int n, int ld, AccTimes *t)
{
    /* zone de P reellement utilisee : lignes 0..n-1, n elements chacune, pas ld */
    const u32 p_bytes  = (u32)(((unsigned long)(n - 1) * ld + n) * sizeof(double));
    const u32 kp_bytes = (u32)(2u * n * sizeof(double));
    const int global = p_bytes > ACC_GLOBAL_FLUSH_BYTES;
    XTime t0, t1, t2, t3;

    XTime_GetTime(&t0);
    if (global) {
        Xil_DCacheFlush();
    } else {
        Xil_DCacheFlushRange((INTPTR)P, p_bytes);
        Xil_DCacheFlushRange((INTPTR)K, kp_bytes);
        Xil_DCacheFlushRange((INTPTR)PHt, kp_bytes);
    }
    XTime_GetTime(&t1);

    XDowndate_accel_Set_Pin(&g_acc, (u64)(UINTPTR)P);
    XDowndate_accel_Set_Pout(&g_acc, (u64)(UINTPTR)P);
    XDowndate_accel_Set_K(&g_acc, (u64)(UINTPTR)K);
    XDowndate_accel_Set_PHt(&g_acc, (u64)(UINTPTR)PHt);
    XDowndate_accel_Set_n(&g_acc, (u32)n);
    XDowndate_accel_Set_ld(&g_acc, (u32)ld);
    XDowndate_accel_Start(&g_acc);
    while (!XDowndate_accel_IsDone(&g_acc)) {
        XTime now;
        XTime_GetTime(&now);
        if (now - t1 > ACC_TIMEOUT_TICKS) {
            printf("ERREUR : accelerateur bloque (n = %d, pas de ap_done apres 2 s)\n", n);
            break;
        }
    }
    XTime_GetTime(&t2);

    if (global)
        Xil_DCacheFlush();
    else
        Xil_DCacheInvalidateRange((INTPTR)P, p_bytes);
    XTime_GetTime(&t3);

    if (t) {
        t->flush   += (unsigned long long)(t1 - t0);
        t->compute += (unsigned long long)(t2 - t1);
        t->inval   += (unsigned long long)(t3 - t2);
        t->calls++;
    }
}
