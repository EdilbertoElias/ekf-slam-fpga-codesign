#ifndef SLAM_CONFIG_H
#define SLAM_CONFIG_H

/* Auto-generated 2D configuration from the supplied 3D Forest datasets. */
#define SLAM_ROBOT_DOF 3
#define SLAM_LM_DOF 2

#ifndef SLAM_USE_KNOWN_ASSOCIATION
#define SLAM_USE_KNOWN_ASSOCIATION 1
#endif

#ifndef FS_N_PARTICLES
#define FS_N_PARTICLES 100
#endif

/* Chi-square gate, 2 measurement DoF, p=0.99. */
#define SLAM_ASSOC_GATE_2D 9.210340371976184

#define SLAM_SIGMA_RANGE_M       0.05
#define SLAM_SIGMA_BEARING_RAD   0.008726646259971648 /* 0.5 deg */
#define SLAM_ODOM_NOISE_REF_DT   0.1
#define SLAM_SIGMA_ODOM_X_M      0.015
#define SLAM_SIGMA_ODOM_Y_M      0.015
#define SLAM_SIGMA_ODOM_YAW_RAD  0.006
#define SLAM_EPS 1e-10
#define FS_RESAMPLE_ESS_RATIO 0.50

/* Variant: projection_all */
#define SLAM_MAX_OBS 160
#define SLAM_ACTIVE_HORIZON 10
#define SLAM_MAX_ACTIVE_LANDMARKS 416
#define SLAM_MAX_LANDMARKS SLAM_MAX_ACTIVE_LANDMARKS

#endif
