#ifndef SLAM_COMMON_H
#define SLAM_COMMON_H

#include <math.h>
#include "slam_config.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846264338327950288
#endif

typedef struct { double range, bearing; } SlamObs2D;

static inline double wrap_pi(double a) {
    while (a > M_PI) a -= 2.0*M_PI;
    while (a < -M_PI) a += 2.0*M_PI;
    return a;
}

/* pose <- pose * delta, where delta translation is in the current body frame. */
static inline void pose_compose(double pose[3], const double delta[3]) {
    const double c = cos(pose[2]), s = sin(pose[2]);
    const double dxw = c*delta[0] - s*delta[1];
    const double dyw = s*delta[0] + c*delta[1];
    pose[0] += dxw;
    pose[1] += dyw;
    pose[2] = wrap_pi(pose[2] + delta[2]);
}

static inline void landmark_from_obs(const double pose[3], const SlamObs2D *z, double lm[2]) {
    const double a = pose[2] + z->bearing;
    lm[0] = pose[0] + z->range*cos(a);
    lm[1] = pose[1] + z->range*sin(a);
}

static inline void predict_obs(const double pose[3], const double lm[2], SlamObs2D *z) {
    const double dx = lm[0]-pose[0], dy = lm[1]-pose[1];
    z->range = sqrt(dx*dx + dy*dy);
    z->bearing = wrap_pi(atan2(dy,dx) - pose[2]);
}

static inline void innovation2(const SlamObs2D *z, const SlamObs2D *h, double nu[2]) {
    nu[0] = z->range - h->range;
    nu[1] = wrap_pi(z->bearing - h->bearing);
}

static inline int inv2(const double A[2][2], double I[2][2], double *det_out) {
    const double det = A[0][0]*A[1][1] - A[0][1]*A[1][0];
    if (det_out) *det_out = det;
    if (fabs(det) < SLAM_EPS) return 0;
    const double q = 1.0/det;
    I[0][0]= A[1][1]*q; I[0][1]=-A[0][1]*q;
    I[1][0]=-A[1][0]*q; I[1][1]= A[0][0]*q;
    return 1;
}

static inline double maha2(const double nu[2], const double Sinv[2][2]) {
    const double t0 = Sinv[0][0]*nu[0] + Sinv[0][1]*nu[1];
    const double t1 = Sinv[1][0]*nu[0] + Sinv[1][1]*nu[1];
    return nu[0]*t0 + nu[1]*t1;
}

/* h=[range,bearing], robot=[x,y,yaw], landmark=[lx,ly]. */
static inline void measurement_jacobians(const double pose[3], const double lm[2],
                                         double Hr[2][3], double Hl[2][2]) {
    const double dx=lm[0]-pose[0], dy=lm[1]-pose[1];
    double q=dx*dx+dy*dy; if (q < SLAM_EPS) q=SLAM_EPS;
    const double r=sqrt(q);
    Hr[0][0]=-dx/r; Hr[0][1]=-dy/r; Hr[0][2]=0.0;
    Hr[1][0]= dy/q; Hr[1][1]=-dx/q; Hr[1][2]=-1.0;
    Hl[0][0]= dx/r; Hl[0][1]= dy/r;
    Hl[1][0]=-dy/q; Hl[1][1]= dx/q;
}

static inline void landmark_init_jacobians(const double pose[3], const SlamObs2D *z,
                                           double Jr[2][3], double Jz[2][2]) {
    const double a=pose[2]+z->bearing, c=cos(a), s=sin(a), r=z->range;
    Jr[0][0]=1.0; Jr[0][1]=0.0; Jr[0][2]=-r*s;
    Jr[1][0]=0.0; Jr[1][1]=1.0; Jr[1][2]= r*c;
    Jz[0][0]=c; Jz[0][1]=-r*s;
    Jz[1][0]=s; Jz[1][1]= r*c;
}

#endif
