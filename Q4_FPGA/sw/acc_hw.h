/* acc_hw.h : appel de l'accelerateur HLS du downdate depuis l'ARM (Q4, CSC_5RO06_TA 2026). */
#ifndef ACC_HW_H
#define ACC_HW_H

/* Adresse de l'accelerateur vue par l'ARM (Address Editor de Vivado ;
 * build_hw.tcl l'ecrit dans hw/b/<cfg>/acc_baseaddr.txt). */
#ifndef ACC_BASEADDR
#define ACC_BASEADDR 0x40000000u
#endif

/* Temps cumules (en ticks du Global Timer) des trois phases d'un appel. */
typedef struct {
    unsigned long long flush;    /* Xil_DCacheFlushRange : donnees de l'ARM -> DDR       */
    unsigned long long compute;  /* registres + ap_start -> ap_done (travail du FPGA)    */
    unsigned long long inval;    /* Xil_DCacheInvalidateRange : l'ARM relira la DDR      */
    unsigned long calls;
} AccTimes;

/* Initialise le pilote ; renvoie 0 si l'accelerateur repond (idle). */
int acc_init(void);

/* P <- P - K (P H^T)^T sur l'accelerateur, meme calcul que la variante V2.
 *   P : n x n, pas de ld doubles entre lignes ; K, PHt : n x 2 entrelaces.
 *   t : temps des phases cumules (peut etre NULL). */
void acc_downdate(double *P, const double *K, const double *PHt, int n, int ld, AccTimes *t);

#endif
