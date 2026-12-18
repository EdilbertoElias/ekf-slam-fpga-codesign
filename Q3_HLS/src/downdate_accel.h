/* downdate_accel.h : accelerateur HLS du downdate de covariance (Q3, CSC_5RO06_TA 2026). */
#ifndef DOWNDATE_ACCEL_H
#define DOWNDATE_ACCEL_H

/* Dimension maximale de l'etat : 3 + 2 * 416 amers (identique a EKF_NMAX du code ARM). */
#define ACC_NMAX 835

/* Type flottant du noyau : double par defaut (resultat identique au logiciel).
 * -DACC_FLOAT : simple precision, seulement pour explorer les ressources. */
#ifdef ACC_FLOAT
typedef float acc_t;
#else
typedef double acc_t;
#endif

/* P <- P - K (P H^T)^T, ligne par ligne (meme calcul que la variante V2).
 *   Pin, Pout : la meme matrice n x n (le logiciel passe deux fois la meme adresse),
 *               stockee par lignes avec un pas de ld elements (ld = ACC_NMAX dans l'EKF).
 *               Lecture et ecriture passent par deux ports AXI differents.
 *   K, PHt    : n x 2, entrelaces (K[2i], K[2i+1]). */
void downdate_accel(const acc_t *Pin, acc_t *Pout, const acc_t *K, const acc_t *PHt,
                    int n, int ld);

#endif
