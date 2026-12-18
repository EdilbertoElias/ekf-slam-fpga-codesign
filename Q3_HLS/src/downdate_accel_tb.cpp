/* downdate_accel_tb.cpp : banc de test C du noyau (Q3).
 * Compare downdate_accel() a la reference logicielle V2, bit a bit, pour plusieurs tailles n. */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "downdate_accel.h"

/* Reference : copie de la variante V2 de ekf_arm.c (sans la symetrisation periodique, faite par l'ARM) */
static void downdate_ref(acc_t *P, const acc_t *K, const acc_t *PHt, int n, int ld)
{
    for (int i = 0; i < n; ++i) {
        const acc_t a = K[2 * i], b = K[2 * i + 1];
        for (int j = 0; j < n; ++j)
            P[(long)i * ld + j] -= a * PHt[2 * j] + b * PHt[2 * j + 1];
    }
}

static acc_t rnd(void) { return (acc_t)(rand() / (double)RAND_MAX - 0.5); }

int main(void)
{
    const int sizes[] = {3, 5, 64, 263, 809, ACC_NMAX};
    const int ld = ACC_NMAX;
    int errors = 0;

    std::vector<acc_t> P0((size_t)ld * ld), P_hw, P_sw, K(2 * ld), PHt(2 * ld);
    srand(1234);

    for (int s = 0; s < (int)(sizeof sizes / sizeof sizes[0]); ++s) {
        const int n = sizes[s];
        for (auto &v : P0) v = rnd();
        for (auto &v : K) v = rnd();
        for (auto &v : PHt) v = rnd();
        P_hw = P0;
        P_sw = P0;

        downdate_accel(P_hw.data(), P_hw.data(), K.data(), PHt.data(), n, ld);
        downdate_ref(P_sw.data(), K.data(), PHt.data(), n, ld);

        /* toute la matrice ld x ld : les elements hors n x n ne doivent pas bouger */
        int diff = 0;
        for (size_t k = 0; k < P_hw.size(); ++k)
            if (std::memcmp(&P_hw[k], &P_sw[k], sizeof(acc_t)) != 0) ++diff;
        printf("n = %3d : %d element(s) differents\n", n, diff);
        errors += diff;
    }

    if (errors == 0) printf("TEST PASSE : resultat identique bit a bit a la reference\n");
    else             printf("TEST ECHOUE : %d difference(s)\n", errors);
    return errors != 0;
}
