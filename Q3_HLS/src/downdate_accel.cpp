/* downdate_accel.cpp : noyau HLS du downdate de covariance de rang 2 (Q3).
 *
 * Meme calcul que la variante V2 de la Q1/Q2 :  P[i][j] -= k0[i] * ph0[j] + k1[i] * ph1[j]
 * - K et P H^T (n x 2, 13 Ko au plus) sont copies en BRAM au debut de l'appel ;
 * - P (jusqu'a 5,6 Mo) reste en DDR et traverse l'accelerateur une seule fois, ligne par ligne.
 *
 * Par defaut : P est lu par Pin (port gmem0) et ecrit par Pout (port gmem2) ; les deux flux
 * tournent en parallele et la boucle accepte un element par cycle.
 * ACC_INPLACE (variante de code "naive") : P est lu et ecrit par le meme pointeur Pout, comme
 * dans le code C d'origine ; Pin n'est pas utilise.
 *
 * Les directives d'optimisation (pipeline, unroll, partition) sont dans le fichier .cfg et non
 * dans ce fichier : on explore plusieurs configurations sans toucher au code. */
#include "downdate_accel.h"

void downdate_accel(const acc_t *Pin, acc_t *Pout, const acc_t *K, const acc_t *PHt,
                    int n, int ld)
{
#pragma HLS INTERFACE mode=m_axi port=Pin  bundle=gmem0 offset=slave depth=697225
#pragma HLS INTERFACE mode=m_axi port=Pout bundle=gmem2 offset=slave depth=697225
#pragma HLS INTERFACE mode=m_axi port=K   bundle=gmem1 offset=slave depth=1670
#pragma HLS INTERFACE mode=m_axi port=PHt bundle=gmem1 offset=slave depth=1670
#pragma HLS INTERFACE mode=s_axilite port=n
#pragma HLS INTERFACE mode=s_axilite port=ld
#pragma HLS INTERFACE mode=s_axilite port=return

    acc_t k0[ACC_NMAX], k1[ACC_NMAX];
    acc_t ph0[ACC_NMAX], ph1[ACC_NMAX];

    /* 1) K et P H^T -> BRAM, desentrelaces (comme g_ph0 / g_ph1 en V2) */
LOAD:
    for (int i = 0; i < n; ++i) {
#pragma HLS LOOP_TRIPCOUNT min=3 max=835 avg=700
        k0[i]  = K[2 * i];
        k1[i]  = K[2 * i + 1];
        ph0[i] = PHt[2 * i];
        ph1[i] = PHt[2 * i + 1];
    }

    /* 2) une passe sur P, par lignes */
ROW:
    for (int i = 0; i < n; ++i) {
#pragma HLS LOOP_TRIPCOUNT min=3 max=835 avg=700
        const acc_t a = k0[i], b = k1[i];
        const long base = (long)i * ld;
COL:
        for (int j = 0; j < n; ++j) {
#pragma HLS LOOP_TRIPCOUNT min=3 max=835 avg=700
#ifdef ACC_INPLACE
            Pout[base + j] = Pout[base + j] - (a * ph0[j] + b * ph1[j]);
#else
            Pout[base + j] = Pin[base + j] - (a * ph0[j] + b * ph1[j]);
#endif
        }
    }
}
