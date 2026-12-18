/* ekf_q4.c : copie de Vitis/ekf_slam_arm/src/ekf_arm.c (Q2) + variante 4 (Q4) :
 *            le downdate de covariance est execute par l'accelerateur FPGA (acc_hw.c).
 *            Seules differences : blocs marques "Q4" ci-dessous. */
/* ekf_pc_q1.c : copie de EKF_SLAM/ekf_pc.c pour la Q1 (projet CSC_5RO06_TA 2026).
 * Seule difference : la mise a jour de covariance est deplacee dans cov_downdate()
 * avec 4 variantes (SLAM_DOWNDATE_VARIANT = 0..3). Compiler avec -I../EKF_SLAM. */
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <time.h>

#include "slam_common.h"

#if SLAM_DOWNDATE_VARIANT == 4 /* Q4 */
#include "acc_hw.h"
static AccTimes g_acc_times;
#endif

/*
 * ============================================================
 * EKF-SLAM 2D - PC/LINUX VERSION
 * ============================================================
 *
 * PC-only implementation.
 *
 * No Xilinx dependency.
 * No XTime.
 * No xtime_l.h.
 *
 * Timing:
 *   clock_gettime(CLOCK_MONOTONIC)
 *
 * Dataset:
 *   Forest01
 *   Forest02
 *
 * State:
 *   [x, y, yaw, lm1_x, lm1_y, ...]
 *
 * Observation:
 *   [range, bearing]
 *
 * Full EKF state dimension:
 *   3 + 2*N_active_landmarks
 *
 * ============================================================
 */


/* ============================================================
 * TIMER
 * ============================================================
 *
 * Q2 : sur Zynq bare-metal (Vitis standalone), clock_gettime
 * n'existe pas -> Global Timer du Cortex-A9 via XTime
 * (compte a CPU/2 = 333 MHz, COUNTS_PER_SECOND).
 */

#if defined(SLAM_XILINX_BAREMETAL) || (defined(__arm__) && !defined(__linux__))

#include "xparameters.h"
#include "xiltimer.h" /* XTime, XTime_GetTime (BSP 2026.1 : xtime_l.h n'est plus exporte) */
#include "sleep.h"

/* Le Global Timer du Cortex-A9 tourne toujours a CPU/2. Le BSP 2026.1
 * (flot SDT) definit XPAR_CPU_CORE_CLOCK_FREQ_HZ, tandis que
 * COUNTS_PER_SECOND depend de l'ancien nom de macro. */
#if defined(XPAR_CPU_CORE_CLOCK_FREQ_HZ)
#define SLAM_TIMER_HZ ((double)XPAR_CPU_CORE_CLOCK_FREQ_HZ / 2.0)
#else
#define SLAM_TIMER_HZ ((double)COUNTS_PER_SECOND)
#endif

#if SLAM_DOWNDATE_VARIANT == 4 /* Q4 */
#define SLAM_PLATFORM_STR "Zynq-7000 Cortex-A9 bare-metal + FPGA downdate accelerator"
#else
#define SLAM_PLATFORM_STR "Zynq-7000 Cortex-A9 bare-metal (Vitis standalone)"
#endif
#define SLAM_TIMER_STR    "XTime_GetTime (Global Timer, CPU/2)"

typedef XTime slam_tick_t;

static slam_tick_t slam_ticks_now(void)
{
    XTime t;

    XTime_GetTime(&t);

    return t;
}

static double slam_ticks_seconds(slam_tick_t ticks)
{
    return (double)ticks / SLAM_TIMER_HZ;
}

#else

#define SLAM_PLATFORM_STR "PC/Linux"
#define SLAM_TIMER_STR    "clock_gettime(CLOCK_MONOTONIC)"

typedef uint64_t slam_tick_t;

static slam_tick_t slam_ticks_now(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);

    return (slam_tick_t)ts.tv_sec * 1000000000ULL
         + (slam_tick_t)ts.tv_nsec;
}

static double slam_ticks_seconds(slam_tick_t ticks)
{
    return (double)ticks / 1.0e9;
}

#endif


/* ============================================================
 * DATASETS
 * ============================================================
 */

#define SlamStep2D SlamStep2D_Forest01
#define slam_steps slam_steps_forest01

#include "slam_dataset_forest01.h"

enum {
    FOREST01_N_STEPS = SLAM_N_STEPS,
    FOREST01_UNIQUE_IDS = SLAM_DATASET_UNIQUE_FEATURE_IDS
};

static const char FOREST01_NAME[] = SLAM_DATASET_NAME;

#undef SlamStep2D
#undef slam_steps
#undef SLAM_N_STEPS
#undef SLAM_DATASET_NAME
#undef SLAM_DATASET_UNIQUE_FEATURE_IDS
#undef SLAM_DATASET_IS_REAL


#define SlamStep2D SlamStep2D_Forest02
#define slam_steps slam_steps_forest02

#include "slam_dataset_forest02.h"

enum {
    FOREST02_N_STEPS = SLAM_N_STEPS,
    FOREST02_UNIQUE_IDS = SLAM_DATASET_UNIQUE_FEATURE_IDS
};

static const char FOREST02_NAME[] = SLAM_DATASET_NAME;

#undef SlamStep2D
#undef slam_steps
#undef SLAM_N_STEPS
#undef SLAM_DATASET_NAME
#undef SLAM_DATASET_UNIQUE_FEATURE_IDS
#undef SLAM_DATASET_IS_REAL


/* ============================================================
 * CONFIGURATION
 * ============================================================
 */

#ifndef SLAM_RUN_LIMIT

/*
 * 0 = complete dataset
 *
 * Example:
 *
 * gcc ... -DSLAM_RUN_LIMIT=5
 *
 * for a 5-step smoke test.
 */
#define SLAM_RUN_LIMIT 0

#endif


#ifndef SLAM_PROFILE_SECTIONS
#define SLAM_PROFILE_SECTIONS 1
#endif


#ifndef SLAM_PROGRESS_ENABLE
#define SLAM_PROGRESS_ENABLE 1
#endif


#ifndef SLAM_PROGRESS_INTERVAL
#define SLAM_PROGRESS_INTERVAL 10
#endif


/* ============================================================
 * INDEXING
 * ============================================================
 */

#define IDX(r,c,n) \
    ((size_t)(r) * (size_t)(n) + (size_t)(c))

#define EKF_NMAX \
    (SLAM_ROBOT_DOF + \
     SLAM_LM_DOF * SLAM_MAX_ACTIVE_LANDMARKS)


/* ============================================================
 * DATASET METADATA
 * ============================================================
 */

typedef struct {

    const char *name;

    int total_steps;

    int unique_ids;

    unsigned long long reference_observations;

    int obs_min;

    double obs_mean;

    int obs_max;

    int expected_peak_active_h10;

    double raw_rosbag_gb_decimal;

    size_t header_bytes;

    double sequence_time_s;

} DatasetMeta;


/* ============================================================
 * STEP REFERENCE
 * ============================================================
 */

typedef struct {

    double timestamp;

    double dt;

    const double *odom_delta;

    int n_obs;

    const int *obs_id;

    const double *obs_r;

    const double *obs_b;

    const double *gt;

    int has_gt;

} StepRef;


typedef void (*StepGetter)(int index, StepRef *out);


/* ============================================================
 * FOREST01 GETTER
 * ============================================================
 */

static void get_forest01_step(int index, StepRef *out)
{
    const SlamStep2D_Forest01 *s =
        &slam_steps_forest01[index];

    out->timestamp  = s->timestamp;
    out->dt         = s->dt;
    out->odom_delta = s->odom_delta;

    out->n_obs  = s->n_obs;
    out->obs_id = s->obs_id;
    out->obs_r  = s->obs_r;
    out->obs_b  = s->obs_b;

    out->gt      = s->gt;
    out->has_gt  = s->has_gt;
}


/* ============================================================
 * FOREST02 GETTER
 * ============================================================
 */

static void get_forest02_step(int index, StepRef *out)
{
    const SlamStep2D_Forest02 *s =
        &slam_steps_forest02[index];

    out->timestamp  = s->timestamp;
    out->dt         = s->dt;
    out->odom_delta = s->odom_delta;

    out->n_obs  = s->n_obs;
    out->obs_id = s->obs_id;
    out->obs_r  = s->obs_r;
    out->obs_b  = s->obs_b;

    out->gt      = s->gt;
    out->has_gt  = s->has_gt;
}


/* ============================================================
 * RUN LIMIT
 * ============================================================
 */

static int selected_run_steps(int total_steps)
{
    if (SLAM_RUN_LIMIT > 0 &&
        SLAM_RUN_LIMIT < total_steps)
    {
        return SLAM_RUN_LIMIT;
    }

    return total_steps;
}


/* ============================================================
 * PROGRESS
 * ============================================================
 */

#if SLAM_PROGRESS_ENABLE

static int progress_due(int completed_steps,
                        int total_steps)
{
    if (completed_steps == 1)
        return 1;

    if (completed_steps == total_steps)
        return 1;

    return (SLAM_PROGRESS_INTERVAL > 0) &&
           ((completed_steps %
             SLAM_PROGRESS_INTERVAL) == 0);
}


static double clean_elapsed_seconds(
    slam_tick_t start,
    unsigned long long progress_ticks)
{
    const slam_tick_t now =
        slam_ticks_now();

    const unsigned long long raw =
        (unsigned long long)(now - start);

    const unsigned long long clean =
        (raw > progress_ticks)
        ? (raw - progress_ticks)
        : 0ULL;

    return slam_ticks_seconds(
        (slam_tick_t)clean);
}

#endif


/* ============================================================
 * GLOBAL EKF BUFFERS
 * ============================================================
 *
 * These are static globals.
 *
 * This avoids dynamic memory allocation.
 *
 * The same algorithm can therefore be compared
 * against the ARM implementation.
 *
 * ============================================================
 */

static double g_x[EKF_NMAX];

static double g_P[
    (size_t)EKF_NMAX *
    (size_t)EKF_NMAX
];

static double g_scratch[
    (size_t)EKF_NMAX *
    (size_t)EKF_NMAX
];

static double g_K[
    (size_t)EKF_NMAX * 2u
];

static double g_PHt[
    (size_t)EKF_NMAX * 2u
];

static int g_ext_id[
    SLAM_MAX_ACTIVE_LANDMARKS
];

static int g_last_seen[
    SLAM_MAX_ACTIVE_LANDMARKS
];

static unsigned char g_used[
    SLAM_MAX_ACTIVE_LANDMARKS
];


/* ============================================================
 * STATISTICS
 * ============================================================
 */

typedef struct {

    unsigned long long observations;

    unsigned long long landmark_initializations;

    unsigned long long measurement_updates_attempted;

    unsigned long long measurement_updates_ok;

    unsigned long long numerical_failures;

    unsigned long long capacity_drops;

    unsigned long long evictions;

    int peak_active_landmarks;

    int peak_state_dim;

} EkfStats;


/* ============================================================
 * PROFILING
 * ============================================================
 */

#if SLAM_PROFILE_SECTIONS

#define PROFILE_NOW() \
    slam_ticks_now()

#else

#define PROFILE_NOW() \
    ((slam_tick_t)0)

#endif


typedef struct {

    unsigned long long calls;

    unsigned long long ticks;

    unsigned long long min_ticks;

    unsigned long long max_ticks;

} ProfileCounter;


static unsigned long long
g_timer_overhead_ticks = 0ULL;


/* ============================================================
 * PROFILE FUNCTIONS
 * ============================================================
 */

#if SLAM_PROFILE_SECTIONS

static unsigned long long
profile_ticks_diff(
    slam_tick_t a,
    slam_tick_t b)
{
    return (unsigned long long)(b - a);
}

#endif


static void profile_calibrate_timer(void)
{
#if SLAM_PROFILE_SECTIONS

    unsigned long long best = ~0ULL;

    for (int i = 0; i < 64; ++i)
    {
        const slam_tick_t a =
            slam_ticks_now();

        const slam_tick_t b =
            slam_ticks_now();

        const unsigned long long d =
            profile_ticks_diff(a, b);

        if (d < best)
            best = d;
    }

    g_timer_overhead_ticks =
        (best == ~0ULL)
        ? 0ULL
        : best;

#else

    g_timer_overhead_ticks = 0ULL;

#endif
}


static void profile_add(
    ProfileCounter *p,
    slam_tick_t a,
    slam_tick_t b)
{
#if SLAM_PROFILE_SECTIONS

    unsigned long long d =
        profile_ticks_diff(a, b);

    if (d > g_timer_overhead_ticks)
        d -= g_timer_overhead_ticks;
    else
        d = 0ULL;

    p->ticks += d;

    p->calls++;

    if (p->calls == 1ULL ||
        d < p->min_ticks)
    {
        p->min_ticks = d;
    }

    if (d > p->max_ticks)
        p->max_ticks = d;

#else

    (void)p;
    (void)a;
    (void)b;

#endif
}


/* ============================================================
 * PROFILE REPORT
 * ============================================================
 */

#if SLAM_PROFILE_SECTIONS

static double profile_seconds(
    const ProfileCounter *p)
{
    return slam_ticks_seconds(
        (slam_tick_t)p->ticks);
}


static void profile_line(
    const char *group,
    const char *name,
    const ProfileCounter *p,
    double total_s)
{
    const double s =
        profile_seconds(p);

    const double pct =
        (total_s > 0.0)
        ? 100.0 * s / total_s
        : 0.0;

    const double avg_us =
        p->calls
        ? 1.0e6 * s / (double)p->calls
        : 0.0;

    const double min_us =
        p->calls
        ? 1.0e6 *
          slam_ticks_seconds(
              (slam_tick_t)p->min_ticks)
        : 0.0;

    const double max_us =
        p->calls
        ? 1.0e6 *
          slam_ticks_seconds(
              (slam_tick_t)p->max_ticks)
        : 0.0;

    printf(
        "PROFILE|group=%s|block=%s|calls=%llu|"
        "time_s=%.9f|pct_total=%.3f|"
        "avg_us=%.3f|min_us=%.3f|max_us=%.3f\n",

        group,
        name,
        p->calls,
        s,
        pct,
        avg_us,
        min_us,
        max_us
    );
}


typedef struct {

    const char *name;

    double seconds;

} HotspotEntry;


static void print_hotspot_ranking(
    HotspotEntry *e,
    int n,
    double total_s)
{
    for (int i = 0; i < n; ++i)
    {
        for (int j = i + 1; j < n; ++j)
        {
            if (e[j].seconds >
                e[i].seconds)
            {
                HotspotEntry t =
                    e[i];

                e[i] = e[j];
                e[j] = t;
            }
        }
    }

    printf(
        "HOTSPOT_RANKING_BEGIN\n");

    for (int i = 0; i < n; ++i)
    {
        printf(
            "HOTSPOT|rank=%d|block=%s|"
            "time_s=%.9f|pct_total=%.3f\n",

            i + 1,
            e[i].name,
            e[i].seconds,

            total_s > 0.0
            ? 100.0 *
              e[i].seconds /
              total_s
            : 0.0
        );
    }

    printf(
        "HOTSPOT_RANKING_END\n");
}

#endif


/* ============================================================
 * EKF PROFILE
 * ============================================================
 */

typedef struct {

    ProfileCounter eviction;

    ProfileCounter prediction_total;

    ProfileCounter pred_jacobian_state;

    ProfileCounter pred_jacobian_delta;

    ProfileCounter pred_pose_compose;

    ProfileCounter pred_covariance;

    ProfileCounter association_lookup;

    ProfileCounter landmark_init_total;

    ProfileCounter init_geometry_jacobians;

    ProfileCounter init_cross_covariance;

    ProfileCounter init_landmark_covariance;

    ProfileCounter measurement_update_total;

    ProfileCounter meas_model_build;

    ProfileCounter spd2_solve;

    ProfileCounter update_gain;

    ProfileCounter update_state;

    ProfileCounter update_covariance;

    ProfileCounter gt_eval;

} EkfProfile;


static EkfProfile g_prof;


/* ============================================================
 * 2x2 SPD INVERSE
 * ============================================================
 */

static int spd2_inverse(
    const double Ain[2][2],
    double inv[2][2],
    double *logdet_out)
{
    const double a0 =
        Ain[0][0];

    const double b0 =
        0.5 *
        (Ain[0][1] +
         Ain[1][0]);

    const double d0 =
        Ain[1][1];

    const double maxdiag =
        fmax(a0, d0);

    if (!isfinite(maxdiag) ||
        !(maxdiag > 0.0))
    {
        return 0;
    }

    const double base_jitter =
        fmax(
            1e-15,
            1e-12 * maxdiag
        );

    for (int attempt = 0;
         attempt < 6;
         ++attempt)
    {
        const double jitter =
            (attempt == 0)
            ? 0.0
            : base_jitter *
              pow(
                  10.0,
                  (double)(attempt - 1)
              );

        const double a =
            a0 + jitter;

        const double b =
            b0;

        const double d =
            d0 + jitter;

        const double det =
            a * d - b * b;

        if (!(a > 0.0) ||
            !(det > 0.0) ||
            !isfinite(det))
        {
            continue;
        }

        const double q =
            1.0 / det;

        inv[0][0] =
            d * q;

        inv[0][1] =
            -b * q;

        inv[1][0] =
            -b * q;

        inv[1][1] =
            a * q;

        if (logdet_out)
        {
            *logdet_out =
                log(det);
        }

        return 1;
    }

    return 0;
}


/* ============================================================
 * MOTION JACOBIAN
 * ============================================================
 *
 * pose' = pose (*) delta
 *
 * x' =
 * x + cos(yaw)*dx - sin(yaw)*dy
 *
 * y' =
 * y + sin(yaw)*dx + cos(yaw)*dy
 *
 * yaw' =
 * yaw + dyaw
 *
 * ============================================================
 */

static void motion_jacobian_state(
    const double pose[3],
    const double delta[3],
    double F[3][3])
{
    const double c =
        cos(pose[2]);

    const double s =
        sin(pose[2]);

    const double dx =
        delta[0];

    const double dy =
        delta[1];

    F[0][0] = 1.0;
    F[0][1] = 0.0;
    F[0][2] =
        -s * dx -
         c * dy;

    F[1][0] = 0.0;
    F[1][1] = 1.0;
    F[1][2] =
         c * dx -
         s * dy;

    F[2][0] = 0.0;
    F[2][1] = 0.0;
    F[2][2] = 1.0;
}


static void motion_jacobian_delta(
    const double pose[3],
    double G[3][3])
{
    const double c =
        cos(pose[2]);

    const double s =
        sin(pose[2]);

    G[0][0] = c;
    G[0][1] = -s;
    G[0][2] = 0.0;

    G[1][0] = s;
    G[1][1] = c;
    G[1][2] = 0.0;

    G[2][0] = 0.0;
    G[2][1] = 0.0;
    G[2][2] = 1.0;
}


/* ============================================================
 * EKF PREDICTION
 * ============================================================
 */

static void predict_ekf(
    int dim,
    const double delta[3],
    double dt)
{
    const slam_tick_t tall0 =
        slam_ticks_now();

    double oldpose[3];

    double F[3][3];

    double G[3][3];

    memcpy(
        oldpose,
        g_x,
        sizeof(oldpose)
    );


    slam_tick_t t0 =
        PROFILE_NOW();

    motion_jacobian_state(
        oldpose,
        delta,
        F
    );

    slam_tick_t t1 =
        PROFILE_NOW();

    profile_add(
        &g_prof.pred_jacobian_state,
        t0,
        t1
    );


    t0 = PROFILE_NOW();

    motion_jacobian_delta(
        oldpose,
        G
    );

    t1 = PROFILE_NOW();

    profile_add(
        &g_prof.pred_jacobian_delta,
        t0,
        t1
    );


    t0 = PROFILE_NOW();

    pose_compose(
        g_x,
        delta
    );

    t1 = PROFILE_NOW();

    profile_add(
        &g_prof.pred_pose_compose,
        t0,
        t1
    );


    const double dt_scale =
        (dt > 0.0)
        ? dt / SLAM_ODOM_NOISE_REF_DT
        : 0.0;


    const double q[3] = {

        SLAM_SIGMA_ODOM_X_M *
        SLAM_SIGMA_ODOM_X_M *
        dt_scale,

        SLAM_SIGMA_ODOM_Y_M *
        SLAM_SIGMA_ODOM_Y_M *
        dt_scale,

        SLAM_SIGMA_ODOM_YAW_RAD *
        SLAM_SIGMA_ODOM_YAW_RAD *
        dt_scale
    };


    t0 = PROFILE_NOW();


    for (int i = 0;
         i < dim;
         ++i)
    {
        for (int j = 0;
             j < dim;
             ++j)
        {
            double v = 0.0;


            if (i < 3 &&
                j < 3)
            {
                for (int a = 0;
                     a < 3;
                     ++a)
                {
                    for (int b = 0;
                         b < 3;
                         ++b)
                    {
                        v +=
                            F[i][a] *
                            g_P[
                                IDX(
                                    a,
                                    b,
                                    EKF_NMAX
                                )
                            ] *
                            F[j][b];
                    }
                }


                for (int a = 0;
                     a < 3;
                     ++a)
                {
                    v +=
                        G[i][a] *
                        q[a] *
                        G[j][a];
                }
            }

            else if (i < 3)
            {
                for (int a = 0;
                     a < 3;
                     ++a)
                {
                    v +=
                        F[i][a] *
                        g_P[
                            IDX(
                                a,
                                j,
                                EKF_NMAX
                            )
                        ];
                }
            }

            else if (j < 3)
            {
                for (int b = 0;
                     b < 3;
                     ++b)
                {
                    v +=
                        g_P[
                            IDX(
                                i,
                                b,
                                EKF_NMAX
                            )
                        ] *
                        F[j][b];
                }
            }

            else
            {
                v =
                    g_P[
                        IDX(
                            i,
                            j,
                            EKF_NMAX
                        )
                    ];
            }

            g_scratch[
                IDX(
                    i,
                    j,
                    EKF_NMAX
                )
            ] = v;
        }
    }


    for (int i = 0;
         i < dim;
         ++i)
    {
        for (int j = 0;
             j < dim;
             ++j)
        {
            g_P[
                IDX(
                    i,
                    j,
                    EKF_NMAX
                )
            ] =
                g_scratch[
                    IDX(
                        i,
                        j,
                        EKF_NMAX
                    )
                ];
        }
    }


    t1 = PROFILE_NOW();

    profile_add(
        &g_prof.pred_covariance,
        t0,
        t1
    );


    const slam_tick_t tall1 =
        slam_ticks_now();

    profile_add(
        &g_prof.prediction_total,
        tall0,
        tall1
    );
}


/* ============================================================
 * ACTIVE MAP
 * ============================================================
 */

#if SLAM_USE_KNOWN_ASSOCIATION

static int find_landmark(
    int nLM,
    int ext_id)
{
    for (int k = 0;
         k < nLM;
         ++k)
    {
        if (g_ext_id[k] ==
            ext_id)
        {
            return k;
        }
    }

    return -1;
}

#endif


/* ============================================================
 * SWAP STATE INDICES
 * ============================================================
 */

static void swap_state_indices(
    int a,
    int b,
    int dim)
{
    if (a == b)
        return;


    double tx =
        g_x[a];

    g_x[a] =
        g_x[b];

    g_x[b] =
        tx;


    for (int c = 0;
         c < dim;
         ++c)
    {
        double t =
            g_P[
                IDX(
                    a,
                    c,
                    EKF_NMAX
                )
            ];

        g_P[
            IDX(
                a,
                c,
                EKF_NMAX
            )
        ] =
            g_P[
                IDX(
                    b,
                    c,
                    EKF_NMAX
                )
            ];

        g_P[
            IDX(
                b,
                c,
                EKF_NMAX
            )
        ] =
            t;
    }


    for (int r = 0;
         r < dim;
         ++r)
    {
        double t =
            g_P[
                IDX(
                    r,
                    a,
                    EKF_NMAX
                )
            ];

        g_P[
            IDX(
                r,
                a,
                EKF_NMAX
            )
        ] =
            g_P[
                IDX(
                    r,
                    b,
                    EKF_NMAX
                )
            ];

        g_P[
            IDX(
                r,
                b,
                EKF_NMAX
            )
        ] =
            t;
    }
}


/* ============================================================
 * REMOVE LANDMARK
 * ============================================================
 */

static void remove_landmark_slot(
    int slot,
    int *nLM)
{
    const int old_n =
        *nLM;

    const int last =
        old_n - 1;

    const int dim =
        3 + 2 * old_n;


    if (slot < 0 ||
        slot >= old_n)
    {
        return;
    }


    if (slot != last)
    {
        const int br =
            3 + 2 * slot;

        const int bl =
            3 + 2 * last;


        for (int a = 0;
             a < 2;
             ++a)
        {
            swap_state_indices(
                br + a,
                bl + a,
                dim
            );
        }


        g_ext_id[slot] =
            g_ext_id[last];

        g_last_seen[slot] =
            g_last_seen[last];
    }


    g_ext_id[last] =
        -1;

    g_last_seen[last] =
        -1;


    *nLM =
        old_n - 1;
}


/* ============================================================
 * EVICTION
 * ============================================================
 */

static void evict_stale_landmarks(
    int step,
    int *nLM,
    EkfStats *stats)
{
    int k = 0;


    while (k < *nLM)
    {
        if (step -
            g_last_seen[k]
            >
            SLAM_ACTIVE_HORIZON)
        {
            remove_landmark_slot(
                k,
                nLM
            );

            stats->evictions++;
        }
        else
        {
            ++k;
        }
    }
}


/* ============================================================
 * MEASUREMENT MODEL
 * ============================================================
 */

static int innovation_stats(
    int lm_id,
    const SlamObs2D *z,
    double nu[2],
    double S[2][2],
    double Sinv[2][2],
    double Hr[2][3],
    double Hl[2][2])
{
    const slam_tick_t tp0 =
        PROFILE_NOW();


    const int base =
        3 + 2 * lm_id;


    const double lm[2] = {

        g_x[base],

        g_x[base + 1]
    };


    SlamObs2D h;


    predict_obs(
        g_x,
        lm,
        &h
    );


    innovation2(
        z,
        &h,
        nu
    );


    measurement_jacobians(
        g_x,
        lm,
        Hr,
        Hl
    );


    /*
     * Non-zero columns of H:
     *
     * robot:
     *   x, y, yaw
     *
     * landmark:
     *   lx, ly
     *
     * Total = 5
     */

    int ix[5] = {

        0,
        1,
        2,
        base,
        base + 1
    };


    double hs[2][5];


    for (int a = 0;
         a < 2;
         ++a)
    {
        for (int j = 0;
             j < 3;
             ++j)
        {
            hs[a][j] =
                Hr[a][j];
        }

        for (int j = 0;
             j < 2;
             ++j)
        {
            hs[a][3 + j] =
                Hl[a][j];
        }
    }


    for (int a = 0;
         a < 2;
         ++a)
    {
        for (int b = 0;
             b < 2;
             ++b)
        {
            double v = 0.0;


            for (int u = 0;
                 u < 5;
                 ++u)
            {
                for (int vv = 0;
                     vv < 5;
                     ++vv)
                {
                    v +=
                        hs[a][u] *
                        g_P[
                            IDX(
                                ix[u],
                                ix[vv],
                                EKF_NMAX
                            )
                        ] *
                        hs[b][vv];
                }
            }


            S[a][b] =
                v;
        }
    }


    S[0][0] +=
        SLAM_SIGMA_RANGE_M *
        SLAM_SIGMA_RANGE_M;


    S[1][1] +=
        SLAM_SIGMA_BEARING_RAD *
        SLAM_SIGMA_BEARING_RAD;


    const slam_tick_t tp1 =
        PROFILE_NOW();


    profile_add(
        &g_prof.meas_model_build,
        tp0,
        tp1
    );


    const slam_tick_t ts0 =
        PROFILE_NOW();


    const int ok =
        spd2_inverse(
            S,
            Sinv,
            NULL
        );


    const slam_tick_t ts1 =
        PROFILE_NOW();


    profile_add(
        &g_prof.spd2_solve,
        ts0,
        ts1
    );


    return ok;
}


/* ============================================================
 * MAHALANOBIS ASSOCIATION
 * ============================================================
 */

#if !SLAM_USE_KNOWN_ASSOCIATION

static int associate(
    int nLM,
    const SlamObs2D *z)
{
    int best = -1;

    double bestd =
        SLAM_ASSOC_GATE_2D;


    for (int lm = 0;
         lm < nLM;
         ++lm)
    {
        if (g_used[lm])
            continue;


        double nu[2] = {
            0.0,
            0.0
        };


        double S[2][2] = {
            {0.0},
            {0.0}
        };


        double SI[2][2] = {
            {0.0},
            {0.0}
        };


        double Hr[2][3] = {
            {0.0},
            {0.0}
        };


        double Hl[2][2] = {
            {0.0},
            {0.0}
        };


        if (!innovation_stats(
                lm,
                z,
                nu,
                S,
                SI,
                Hr,
                Hl))
        {
            continue;
        }


        const double d =
            maha2(
                nu,
                SI
            );


        if (d < bestd)
        {
            bestd = d;

            best = lm;
        }
    }


    return best;
}

#endif


/* ============================================================
 * LANDMARK INITIALIZATION
 * ============================================================
 */

static int augment_landmark(
    int *nLM,
    int ext_id,
    int step,
    const SlamObs2D *z)
{
    if (*nLM >=
        SLAM_MAX_ACTIVE_LANDMARKS)
    {
        return -1;
    }


    const int slot =
        *nLM;


    const int dim =
        3 + 2 * slot;


    const int base =
        dim;


    double lm[2];

    double Jr[2][3];

    double Jz[2][2];


    slam_tick_t ti0 =
        PROFILE_NOW();


    landmark_from_obs(
        g_x,
        z,
        lm
    );


    landmark_init_jacobians(
        g_x,
        z,
        Jr,
        Jz
    );


    slam_tick_t ti1 =
        PROFILE_NOW();


    profile_add(
        &g_prof.init_geometry_jacobians,
        ti0,
        ti1
    );


    g_x[base] =
        lm[0];

    g_x[base + 1] =
        lm[1];


    /*
     * P_l,new-existing =
     *
     * Jr * P_robot,existing
     */

    ti0 =
        PROFILE_NOW();


    for (int a = 0;
         a < 2;
         ++a)
    {
        for (int j = 0;
             j < dim;
             ++j)
        {
            double v = 0.0;


            for (int k = 0;
                 k < 3;
                 ++k)
            {
                v +=
                    Jr[a][k] *
                    g_P[
                        IDX(
                            k,
                            j,
                            EKF_NMAX
                        )
                    ];
            }


            g_P[
                IDX(
                    base + a,
                    j,
                    EKF_NMAX
                )
            ] = v;


            g_P[
                IDX(
                    j,
                    base + a,
                    EKF_NMAX
                )
            ] = v;
        }
    }


    ti1 =
        PROFILE_NOW();


    profile_add(
        &g_prof.init_cross_covariance,
        ti0,
        ti1
    );


    const double rv[2] = {

        SLAM_SIGMA_RANGE_M *
        SLAM_SIGMA_RANGE_M,

        SLAM_SIGMA_BEARING_RAD *
        SLAM_SIGMA_BEARING_RAD
    };


    /*
     * P_new,new =
     *
     * Jr Prr Jr^T +
     * Jz R Jz^T
     */

    ti0 =
        PROFILE_NOW();


    for (int a = 0;
         a < 2;
         ++a)
    {
        for (int b = 0;
             b < 2;
             ++b)
        {
            double v = 0.0;


            for (int k = 0;
                 k < 3;
                 ++k)
            {
                for (int l = 0;
                     l < 3;
                     ++l)
                {
                    v +=
                        Jr[a][k] *
                        g_P[
                            IDX(
                                k,
                                l,
                                EKF_NMAX
                            )
                        ] *
                        Jr[b][l];
                }
            }


            for (int k = 0;
                 k < 2;
                 ++k)
            {
                v +=
                    Jz[a][k] *
                    rv[k] *
                    Jz[b][k];
            }


            g_P[
                IDX(
                    base + a,
                    base + b,
                    EKF_NMAX
                )
            ] = v;
        }
    }


    ti1 =
        PROFILE_NOW();


    profile_add(
        &g_prof.init_landmark_covariance,
        ti0,
        ti1
    );


    g_ext_id[slot] =
        ext_id;


    g_last_seen[slot] =
        step;


    *nLM =
        slot + 1;


    return slot;
}


/* ============================================================
 * MEASUREMENT UPDATE
 * ============================================================
 */


/* ============================================================
 * Q1 - VARIANTES DE LA MISE A JOUR DE COVARIANCE
 *      P <- P - K (P H^T)^T      (97-99 % du temps total)
 *
 *  SLAM_DOWNDATE_VARIANT 0 : reference (copie dans g_scratch puis
 *                            symetrisation complete : 3 passes sur P,
 *                            dont une lecture par colonne)
 *  SLAM_DOWNDATE_VARIANT 1 : en place, triangle superieur + miroir
 *                            (moitie des paires, resultat identique
 *                            bit a bit a la variante 0, mais acces
 *                            par colonne pour P[j][i])
 *  SLAM_DOWNDATE_VARIANT 2 : en place, une seule passe par lignes
 *                            (acces contigus, vectorisable), PH^T
 *                            desentrelace, symetrisation toutes les
 *                            SLAM_SYM_PERIOD mises a jour
 *  SLAM_DOWNDATE_VARIANT 3 : variante 2 + OpenMP sur les lignes
 *                            (compiler avec -fopenmp)
 * ============================================================
 */
#ifndef SLAM_DOWNDATE_VARIANT
#define SLAM_DOWNDATE_VARIANT 0
#endif

#ifndef SLAM_SYM_PERIOD
#define SLAM_SYM_PERIOD 128
#endif

#if SLAM_DOWNDATE_VARIANT == 3
#include <omp.h>
#endif

#if SLAM_DOWNDATE_VARIANT >= 2
#if SLAM_DOWNDATE_VARIANT != 4 /* Q4 : inutiles, l'accelerateur desentrelace PH^T lui-meme */
static double g_ph0[EKF_NMAX];
static double g_ph1[EKF_NMAX];
#endif

static void symmetrize_blocked(int dim)
{
    const int B = 32;
    for (int ii = 0; ii < dim; ii += B) {
        const int iend = (ii + B < dim) ? ii + B : dim;
        for (int jj = ii; jj < dim; jj += B) {
            const int jend = (jj + B < dim) ? jj + B : dim;
            for (int i = ii; i < iend; ++i) {
                const int j0 = (jj == ii) ? i + 1 : jj;
                for (int j = j0; j < jend; ++j) {
                    const double m = 0.5 * (g_P[IDX(i, j, EKF_NMAX)]
                                          + g_P[IDX(j, i, EKF_NMAX)]);
                    g_P[IDX(i, j, EKF_NMAX)] = m;
                    g_P[IDX(j, i, EKF_NMAX)] = m;
                }
            }
        }
    }
}
#endif

static void cov_downdate(int dim)
{
#if SLAM_DOWNDATE_VARIANT == 0

    for (int i = 0; i < dim; ++i) {
        for (int j = 0; j < dim; ++j) {
            const double v = g_K[2 * (size_t)i]     * g_PHt[2 * (size_t)j]
                           + g_K[2 * (size_t)i + 1] * g_PHt[2 * (size_t)j + 1];
            g_scratch[IDX(i, j, EKF_NMAX)] = g_P[IDX(i, j, EKF_NMAX)] - v;
        }
    }
    for (int i = 0; i < dim; ++i) {
        for (int j = 0; j < dim; ++j) {
            g_P[IDX(i, j, EKF_NMAX)] = 0.5 * (g_scratch[IDX(i, j, EKF_NMAX)]
                                            + g_scratch[IDX(j, i, EKF_NMAX)]);
        }
    }

#elif SLAM_DOWNDATE_VARIANT == 1

    for (int i = 0; i < dim; ++i) {
        const double ki0 = g_K[2 * (size_t)i],   ki1 = g_K[2 * (size_t)i + 1];
        const double pi0 = g_PHt[2 * (size_t)i], pi1 = g_PHt[2 * (size_t)i + 1];

        /* diagonale : 0.5*((P-a)+(P-a)) == P-a exactement */
        g_P[IDX(i, i, EKF_NMAX)] -= ki0 * pi0 + ki1 * pi1;

        for (int j = i + 1; j < dim; ++j) {
            const double a = ki0 * g_PHt[2 * (size_t)j]
                           + ki1 * g_PHt[2 * (size_t)j + 1];
            const double b = g_K[2 * (size_t)j]     * pi0
                           + g_K[2 * (size_t)j + 1] * pi1;
            const double m = 0.5 * ((g_P[IDX(i, j, EKF_NMAX)] - a)
                                  + (g_P[IDX(j, i, EKF_NMAX)] - b));
            g_P[IDX(i, j, EKF_NMAX)] = m;
            g_P[IDX(j, i, EKF_NMAX)] = m;
        }
    }

#elif SLAM_DOWNDATE_VARIANT == 4 /* Q4 */

    /* meme calcul que V2, sur l'accelerateur (flush cache, calcul, invalidation) */
    acc_downdate(g_P, g_K, g_PHt, dim, EKF_NMAX, &g_acc_times);

    static unsigned long s_updates = 0;
    if (++s_updates % SLAM_SYM_PERIOD == 0)
        symmetrize_blocked(dim);

#else /* variantes 2 et 3 */

    for (int j = 0; j < dim; ++j) {
        g_ph0[j] = g_PHt[2 * (size_t)j];
        g_ph1[j] = g_PHt[2 * (size_t)j + 1];
    }

#if SLAM_DOWNDATE_VARIANT == 3
    #pragma omp parallel for schedule(static) if (dim > 64)
#endif
    for (int i = 0; i < dim; ++i) {
        const double ki0 = g_K[2 * (size_t)i], ki1 = g_K[2 * (size_t)i + 1];
        double *restrict row = &g_P[IDX(i, 0, EKF_NMAX)];
        const double *restrict p0 = g_ph0;
        const double *restrict p1 = g_ph1;
        for (int j = 0; j < dim; ++j)
            row[j] -= ki0 * p0[j] + ki1 * p1[j];
    }

    static unsigned long s_updates = 0;
    if (++s_updates % SLAM_SYM_PERIOD == 0)
        symmetrize_blocked(dim);

#endif
}

static int update_landmark(
    int dim,
    int lm_id,
    const SlamObs2D *z)
{
    double nu[2] = {
        0.0,
        0.0
    };


    double S[2][2] = {
        {0.0},
        {0.0}
    };


    double SI[2][2] = {
        {0.0},
        {0.0}
    };


    double Hr[2][3] = {
        {0.0},
        {0.0}
    };


    double Hl[2][2] = {
        {0.0},
        {0.0}
    };


    if (!innovation_stats(
            lm_id,
            z,
            nu,
            S,
            SI,
            Hr,
            Hl))
    {
        return 0;
    }


    const int base =
        3 + 2 * lm_id;


    int ix[5] = {

        0,
        1,
        2,
        base,
        base + 1
    };


    double hs[2][5];


    for (int a = 0;
         a < 2;
         ++a)
    {
        for (int j = 0;
             j < 3;
             ++j)
        {
            hs[a][j] =
                Hr[a][j];
        }


        for (int j = 0;
             j < 2;
             ++j)
        {
            hs[a][3 + j] =
                Hl[a][j];
        }
    }


    /* --------------------------------------------------------
     * P H^T and K
     * --------------------------------------------------------
     */

    slam_tick_t t0 =
        PROFILE_NOW();


    for (int i = 0;
         i < dim;
         ++i)
    {
        double pht[2] = {
            0.0,
            0.0
        };


        for (int a = 0;
             a < 2;
             ++a)
        {
            for (int u = 0;
                 u < 5;
                 ++u)
            {
                pht[a] +=
                    g_P[
                        IDX(
                            i,
                            ix[u],
                            EKF_NMAX
                        )
                    ] *
                    hs[a][u];
            }
        }


        g_PHt[
            2 * (size_t)i
        ] =
            pht[0];


        g_PHt[
            2 * (size_t)i + 1
        ] =
            pht[1];


        for (int b = 0;
             b < 2;
             ++b)
        {
            g_K[
                2 * (size_t)i +
                (size_t)b
            ] =
                pht[0] *
                SI[0][b]
                +
                pht[1] *
                SI[1][b];
        }
    }


    slam_tick_t t1 =
        PROFILE_NOW();


    profile_add(
        &g_prof.update_gain,
        t0,
        t1
    );


    /* --------------------------------------------------------
     * State correction
     * --------------------------------------------------------
     */

    t0 =
        PROFILE_NOW();


    for (int i = 0;
         i < dim;
         ++i)
    {
        g_x[i] +=
            g_K[
                2 * (size_t)i
            ] *
            nu[0]
            +
            g_K[
                2 * (size_t)i + 1
            ] *
            nu[1];
    }


    g_x[2] =
        wrap_pi(
            g_x[2]
        );


    t1 =
        PROFILE_NOW();


    profile_add(
        &g_prof.update_state,
        t0,
        t1
    );


    /* --------------------------------------------------------
     * Covariance downdate
     *
     * P <- P - K(PH^T)^T
     * --------------------------------------------------------
     */

    t0 =
        PROFILE_NOW();


    cov_downdate(dim);


    t1 =
        PROFILE_NOW();


    profile_add(
        &g_prof.update_covariance,
        t0,
        t1
    );


    return 1;
}


/* ============================================================
 * REPORT
 * ============================================================
 */

static void print_report(
    const DatasetMeta *meta,
    const EkfStats *st,
    int run_steps,
    int nLM,
    double sec,
    double wall_s,
    double progress_io_s,
    double sqp,
    double sqyaw,
    int ngt)
{
    const double obs_per_step =
        run_steps > 0
        ? (double)st->observations /
          (double)run_steps
        : 0.0;


    const double ms_per_step =
        run_steps > 0
        ? sec * 1000.0 /
          (double)run_steps
        : 0.0;


    const size_t work_bytes =

        sizeof(g_x)
        +

        sizeof(g_P)
        +

        sizeof(g_scratch)
        +

        sizeof(g_K)
        +

        sizeof(g_PHt)

        +

        sizeof(g_ext_id)

        +

        sizeof(g_last_seen)

        +

        sizeof(g_used);


    printf(
        "\n============================================================\n"
    );

    printf(
        " EKF-SLAM 2D DOUBLE -- REFERENCE REPORT\n"
    );

    printf(
        "============================================================\n"
    );


    printf(
        "dataset_name=%s\n",
        meta->name
    );


    printf(
        "dataset_total_steps=%d\n",
        meta->total_steps
    );


    printf(
        "executed_steps=%d\n",
        run_steps
    );


    printf(
        "dataset_unique_feature_ids=%d\n",
        meta->unique_ids
    );


    printf(
        "raw_rosbag_size_GB_decimal=%.1f\n",
        meta->raw_rosbag_gb_decimal
    );


    printf(
        "dataset_reference_observations=%llu\n",
        meta->reference_observations
    );


    printf(
        "dataset_reference_obs_min=%d\n",
        meta->obs_min
    );


    printf(
        "dataset_reference_obs_mean=%.6f\n",
        meta->obs_mean
    );


    printf(
        "dataset_reference_obs_max=%d\n",
        meta->obs_max
    );


    printf(
        "dataset_reference_peak_active_H10=%d\n",
        meta->expected_peak_active_h10
    );


    printf(
        "profile_sections=%s\n",
        SLAM_PROFILE_SECTIONS
        ? "ON"
        : "OFF"
    );


    printf(
        "dataset_header_bytes=%llu\n",
        (unsigned long long)
        meta->header_bytes
    );


    printf(
        "sequence_time_s=%.9f\n",
        meta->sequence_time_s
    );


    printf(
        "association_mode=%s\n",

        SLAM_USE_KNOWN_ASSOCIATION
        ? "KNOWN_GLOBAL_IDS"
        : "MAHALANOBIS_GATE"
    );


    printf(
        "precision=double\n"
    );


    printf(
        "robot_dof=%d\n",
        SLAM_ROBOT_DOF
    );


    printf(
        "landmark_dof=%d\n",
        SLAM_LM_DOF
    );


    printf(
        "measurement_dof=2\n"
    );


    printf(
        "measurement_model=range_2d,bearing\n"
    );


    printf(
        "max_observations_per_step=%d\n",
        SLAM_MAX_OBS
    );


    printf(
        "active_horizon_steps=%d\n",
        SLAM_ACTIVE_HORIZON
    );


    printf(
        "active_landmark_capacity=%d\n",
        SLAM_MAX_ACTIVE_LANDMARKS
    );


    printf(
        "ekf_state_capacity=%d\n",
        EKF_NMAX
    );


    printf(
        "static_working_memory_bytes=%llu\n",
        (unsigned long long)
        work_bytes
    );


    printf(
        "static_working_memory_MiB=%.3f\n",
        (double)work_bytes /
        (1024.0 * 1024.0)
    );


    printf(
        "observations=%llu\n",
        st->observations
    );


    printf(
        "observations_per_step=%.3f\n",
        obs_per_step
    );


    printf(
        "landmark_initializations=%llu\n",
        st->landmark_initializations
    );


    printf(
        "measurement_updates_attempted=%llu\n",
        st->measurement_updates_attempted
    );


    printf(
        "measurement_updates_ok=%llu\n",
        st->measurement_updates_ok
    );


    printf(
        "numerical_failures=%llu\n",
        st->numerical_failures
    );


    printf(
        "capacity_drops=%llu\n",
        st->capacity_drops
    );


    printf(
        "landmark_evictions=%llu\n",
        st->evictions
    );


    printf(
        "peak_active_landmarks=%d\n",
        st->peak_active_landmarks
    );


    printf(
        "final_active_landmarks=%d\n",
        nLM
    );


    printf(
        "peak_state_dimension=%d\n",
        st->peak_state_dim
    );


    printf(
        "algorithm_s=%.9f\n",
        sec
    );


    printf(
        "wall_s_including_progress=%.9f\n",
        wall_s
    );


    printf(
        "progress_output_s=%.9f\n",
        progress_io_s
    );


    printf(
        "ms_per_step=%.6f\n",
        ms_per_step
    );


    printf(
        "steps_per_s=%.3f\n",
        sec > 0.0
        ? (double)run_steps / sec
        : 0.0
    );


    printf(
        "observations_per_s=%.3f\n",
        sec > 0.0
        ? (double)st->observations / sec
        : 0.0
    );


    printf(
        "gt_samples=%d\n",
        ngt
    );


    if (ngt > 0)
    {
        printf(
            "rmse_position_2d_m=%.9f\n",
            sqrt(
                sqp /
                (double)ngt
            )
        );


        printf(
            "rmse_yaw_rad=%.9f\n",
            sqrt(
                sqyaw /
                (double)ngt
            )
        );


        printf(
            "accuracy_status=AVAILABLE_ON_HAS_GT_SAMPLES\n"
        );
    }
    else
    {
        printf(
            "rmse_position_2d_m=N/A\n"
        );


        printf(
            "rmse_yaw_rad=N/A\n"
        );


        printf(
            "accuracy_status=NO_VALID_GT_SAMPLES\n"
        );
    }


    printf(
        "final_pose_xy_yaw=%.9f,%.9f,%.9f\n",
        g_x[0],
        g_x[1],
        g_x[2]
    );


    printf(
        "platform=" SLAM_PLATFORM_STR "\n"
    );


    printf(
        "build_date=%s\n",
        __DATE__
    );


    printf(
        "build_time=%s\n",
        __TIME__
    );


    printf(
        "benchmark_complete=%s\n",

        run_steps ==
        meta->total_steps
        ? "YES"
        : "NO_DEBUG_RUN_LIMIT"
    );


    printf(
        "status=%s\n",

        (
            st->capacity_drops == 0 &&
            st->numerical_failures == 0
        )
        ? "PASS"
        : "CHECK_WARNINGS"
    );


    printf(
        "============================================================\n"
    );
}


/* ============================================================
 * PROFILE REPORT
 * ============================================================
 */

static void print_profile_report(
    double total_s)
{
#if SLAM_PROFILE_SECTIONS

    printf(
        "\n================ EKF-SLAM 2D SECTION PROFILING ================\n"
    );


    printf(
        "profiling_enabled=YES\n"
    );


    printf(
        "profiling_note=Use SLAM_PROFILE_SECTIONS=0 for final clean latency after hotspot selection.\n"
    );


    printf(
        "timer_overhead_ticks_estimate=%llu\n",
        g_timer_overhead_ticks
    );


    profile_line(
        "MAJOR",
        "active_map_eviction",
        &g_prof.eviction,
        total_s
    );


    profile_line(
        "MAJOR",
        "prediction_total",
        &g_prof.prediction_total,
        total_s
    );


    profile_line(
        "MAJOR",
        "association_lookup",
        &g_prof.association_lookup,
        total_s
    );


    profile_line(
        "MAJOR",
        "landmark_initialization_total",
        &g_prof.landmark_init_total,
        total_s
    );


    profile_line(
        "MAJOR",
        "measurement_update_total",
        &g_prof.measurement_update_total,
        total_s
    );


    profile_line(
        "MAJOR",
        "ground_truth_eval",
        &g_prof.gt_eval,
        total_s
    );


    printf(
        "PROFILE_DETAIL_BEGIN\n"
    );


    profile_line(
        "PREDICTION_DETAIL",
        "motion_jacobian_state_F_3x3",
        &g_prof.pred_jacobian_state,
        total_s
    );


    profile_line(
        "PREDICTION_DETAIL",
        "motion_jacobian_delta_G_3x3",
        &g_prof.pred_jacobian_delta,
        total_s
    );


    profile_line(
        "PREDICTION_DETAIL",
        "pose_compose_se2",
        &g_prof.pred_pose_compose,
        total_s
    );


    profile_line(
        "PREDICTION_DETAIL",
        "covariance_propagation_FPF_GQG",
        &g_prof.pred_covariance,
        total_s
    );


    profile_line(
        "INIT_DETAIL",
        "geometry_and_jacobians_2d",
        &g_prof.init_geometry_jacobians,
        total_s
    );


    profile_line(
        "INIT_DETAIL",
        "cross_covariance_2d",
        &g_prof.init_cross_covariance,
        total_s
    );


    profile_line(
        "INIT_DETAIL",
        "landmark_covariance_2d",
        &g_prof.init_landmark_covariance,
        total_s
    );


    profile_line(
        "UPDATE_DETAIL",
        "measurement_model_H_S_2d",
        &g_prof.meas_model_build,
        total_s
    );


    profile_line(
        "UPDATE_DETAIL",
        "spd2_inverse",
        &g_prof.spd2_solve,
        total_s
    );


    profile_line(
        "UPDATE_DETAIL",
        "PHt_and_K_gain_rank2",
        &g_prof.update_gain,
        total_s
    );


    profile_line(
        "UPDATE_DETAIL",
        "state_correction_2d",
        &g_prof.update_state,
        total_s
    );


    profile_line(
        "UPDATE_DETAIL",
        "covariance_rank2_downdate",
        &g_prof.update_covariance,
        total_s
    );


    printf(
        "PROFILE_DETAIL_END\n"
    );


    const double major_sum =

        profile_seconds(
            &g_prof.eviction
        )

        +

        profile_seconds(
            &g_prof.prediction_total
        )

        +

        profile_seconds(
            &g_prof.association_lookup
        )

        +

        profile_seconds(
            &g_prof.landmark_init_total
        )

        +

        profile_seconds(
            &g_prof.measurement_update_total
        )

        +

        profile_seconds(
            &g_prof.gt_eval
        );


    printf(
        "profile_major_sum_s=%.9f\n",
        major_sum
    );


    printf(
        "profile_unattributed_loop_s=%.9f\n",

        total_s > major_sum
        ? total_s - major_sum
        : 0.0
    );


    HotspotEntry h[] = {

        {
            "prediction_total",
            profile_seconds(
                &g_prof.prediction_total
            )
        },

        {
            "measurement_update_total",
            profile_seconds(
                &g_prof.measurement_update_total
            )
        },

        {
            "landmark_initialization_total",
            profile_seconds(
                &g_prof.landmark_init_total
            )
        },

        {
            "association_lookup",
            profile_seconds(
                &g_prof.association_lookup
            )
        },

        {
            "active_map_eviction",
            profile_seconds(
                &g_prof.eviction
            )
        }
    };


    print_hotspot_ranking(
        h,
        (int)(
            sizeof(h) /
            sizeof(h[0])
        ),
        total_s
    );


    printf(
        "IP_CANDIDATE_GUIDE=The dense EKF covariance propagation and rank-2 update remain primary accelerator candidates.\n"
    );


    printf(
        "===============================================================\n"
    );

#else

    (void)total_s;

    printf(
        "profiling_enabled=NO\n"
    );

#endif
}


/* ============================================================
 * RESET EKF
 * ============================================================
 */

static void reset_ekf_state(void)
{
    memset(
        g_x,
        0,
        sizeof(g_x)
    );


    memset(
        g_P,
        0,
        sizeof(g_P)
    );


    memset(
        g_scratch,
        0,
        sizeof(g_scratch)
    );


    memset(
        g_K,
        0,
        sizeof(g_K)
    );


    memset(
        g_PHt,
        0,
        sizeof(g_PHt)
    );


    memset(
        g_used,
        0,
        sizeof(g_used)
    );


    memset(
        &g_prof,
        0,
        sizeof(g_prof)
    );


    profile_calibrate_timer();


    for (int i = 0;
         i < SLAM_MAX_ACTIVE_LANDMARKS;
         ++i)
    {
        g_ext_id[i] =
            -1;

        g_last_seen[i] =
            -1;
    }


    for (int i = 0;
         i < 3;
         ++i)
    {
        g_P[
            IDX(
                i,
                i,
                EKF_NMAX
            )
        ] =
            0.01 * 0.01;
    }
}


/* ============================================================
 * RUN ONE DATASET
 * ============================================================
 */

static int run_ekf_dataset(
    const DatasetMeta *meta,
    StepGetter get_step)
{
    reset_ekf_state();


    int nLM = 0;


    EkfStats stats = {
        0
    };


    double sqp = 0.0;

    double sqyaw = 0.0;


    int ngt = 0;


    const int run_steps =
        selected_run_steps(
            meta->total_steps
        );


    FILE *traj = NULL;


    /*
     * PC trajectory output.
     */

    char path[256];


    snprintf(
        path,
        sizeof(path),
        "results/ekf_%s_trajectory.csv",
        meta->name
    );


    traj =
        fopen(
            path,
            "w"
        );


    if (traj)
    {
        fprintf(
            traj,
            "timestamp,x,y,yaw,"
            "active_landmarks,has_gt,"
            "gt_x,gt_y,gt_yaw\n"
        );
    }
    else
    {
        fprintf(
            stderr,
            "WARNING: cannot create trajectory file: %s\n",
            path
        );
    }


    printf(
        "\nAUTO_DATASET_BEGIN=%s\n",
        meta->name
    );


    printf(
        "AUTO_DATASET_STEPS=%d\n",
        run_steps
    );


    const slam_tick_t t0 =
        slam_ticks_now();


    unsigned long long progress_ticks =
        0ULL;


#if SLAM_PROGRESS_ENABLE

    printf(
        "PROGRESS_BEGIN|algo=EKF_SLAM_2D|"
        "dataset=%s|steps=%d|interval=%d\n",

        meta->name,
        run_steps,
        SLAM_PROGRESS_INTERVAL
    );


    fflush(stdout);

#endif


    /* ========================================================
     * MAIN LOOP
     * ========================================================
     */

    for (int s = 0;
         s < run_steps;
         ++s)
    {
        StepRef step;


        get_step(
            s,
            &step
        );


        /*
         * Evict stale landmarks.
         */

        slam_tick_t tp0 =
            PROFILE_NOW();


        evict_stale_landmarks(
            s,
            &nLM,
            &stats
        );


        slam_tick_t tp1 =
            PROFILE_NOW();


        profile_add(
            &g_prof.eviction,
            tp0,
            tp1
        );


        /*
         * Current EKF dimension.
         */

        int dim =
            3 + 2 * nLM;


        /*
         * Prediction.
         */

        predict_ekf(
            dim,
            step.odom_delta,
            step.dt
        );


        memset(
            g_used,
            0,
            sizeof(g_used)
        );


        /*
         * Process observations.
         */

        for (int oi = 0;
             oi < step.n_obs;
             ++oi)
        {
            const SlamObs2D z = {

                step.obs_r[oi],

                step.obs_b[oi]
            };


            stats.observations++;


            int lm = -1;

            int ext_id = -1;


            /*
             * Association.
             */

            tp0 =
                PROFILE_NOW();


#if SLAM_USE_KNOWN_ASSOCIATION

            ext_id =
                step.obs_id[oi];


            lm =
                find_landmark(
                    nLM,
                    ext_id
                );

#else

            lm =
                associate(
                    nLM,
                    &z
                );

#endif


            tp1 =
                PROFILE_NOW();


            profile_add(
                &g_prof.association_lookup,
                tp0,
                tp1
            );


            /*
             * New landmark.
             */

            if (lm < 0)
            {
                tp0 =
                    PROFILE_NOW();


                const int slot =
                    augment_landmark(
                        &nLM,
                        ext_id,
                        s,
                        &z
                    );


                tp1 =
                    PROFILE_NOW();


                profile_add(
                    &g_prof.landmark_init_total,
                    tp0,
                    tp1
                );


                if (slot >= 0)
                {
                    g_used[slot] =
                        1;

                    stats.landmark_initializations++;
                }
                else
                {
                    stats.capacity_drops++;
                }
            }


            /*
             * Existing landmark update.
             */

            else
            {
                g_last_seen[lm] =
                    s;


                stats.measurement_updates_attempted++;


                dim =
                    3 + 2 * nLM;


                tp0 =
                    PROFILE_NOW();


                const int update_ok =
                    update_landmark(
                        dim,
                        lm,
                        &z
                    );


                tp1 =
                    PROFILE_NOW();


                profile_add(
                    &g_prof.measurement_update_total,
                    tp0,
                    tp1
                );


                if (update_ok)
                {
                    g_used[lm] =
                        1;

                    stats.measurement_updates_ok++;
                }
                else
                {
                    stats.numerical_failures++;
                }
            }
        }


        /*
         * Update statistics.
         */

        if (nLM >
            stats.peak_active_landmarks)
        {
            stats.peak_active_landmarks =
                nLM;
        }


        dim =
            3 + 2 * nLM;


        if (dim >
            stats.peak_state_dim)
        {
            stats.peak_state_dim =
                dim;
        }


        /*
         * Save trajectory.
         */

        if (traj)
        {
            fprintf(
                traj,

                "%.9f,"
                "%.12g,"
                "%.12g,"
                "%.12g,"
                "%d,"
                "%d,"
                "%.12g,"
                "%.12g,"
                "%.12g\n",

                step.timestamp,

                g_x[0],

                g_x[1],

                g_x[2],

                nLM,

                step.has_gt,

                step.gt[0],

                step.gt[1],

                step.gt[2]
            );
        }


        /*
         * Ground truth evaluation.
         */

        if (step.has_gt)
        {
            tp0 =
                PROFILE_NOW();


            const double dx =
                g_x[0] -
                step.gt[0];


            const double dy =
                g_x[1] -
                step.gt[1];


            const double de =
                wrap_pi(
                    g_x[2] -
                    step.gt[2]
                );


            sqp +=
                dx * dx +
                dy * dy;


            sqyaw +=
                de * de;


            ++ngt;


            tp1 =
                PROFILE_NOW();


            profile_add(
                &g_prof.gt_eval,
                tp0,
                tp1
            );
        }


        /*
         * Progress output.
         */

#if SLAM_PROGRESS_ENABLE

        {
            const int completed =
                s + 1;


            if (progress_due(
                    completed,
                    run_steps))
            {
                const double elapsed =
                    clean_elapsed_seconds(
                        t0,
                        progress_ticks
                    );


                const double pct =
                    100.0 *
                    (double)completed /
                    (double)run_steps;


                const double eta =
                    (
                        completed > 0 &&
                        elapsed >= 0.0
                    )
                    ?

                    elapsed *
                    (double)(
                        run_steps -
                        completed
                    ) /
                    (double)completed

                    :

                    0.0;


                const int current_dim =
                    3 + 2 * nLM;


                const slam_tick_t pr0 =
                    slam_ticks_now();


                printf(
                    "PROGRESS|algo=EKF_SLAM_2D|"
                    "dataset=%s|"
                    "step=%d/%d|"
                    "pct=%.1f|"
                    "elapsed_s=%.1f|"
                    "eta_s=%.1f|"
                    "obs_done=%llu|"
                    "active_lm=%d|"
                    "state_dim=%d|"
                    "gt=%d|"
                    "num_fail=%llu|"
                    "capacity_drops=%llu\n",

                    meta->name,

                    completed,

                    run_steps,

                    pct,

                    elapsed,

                    eta,

                    stats.observations,

                    nLM,

                    current_dim,

                    ngt,

                    stats.numerical_failures,

                    stats.capacity_drops
                );


                fflush(stdout);


                const slam_tick_t pr1 =
                    slam_ticks_now();


                progress_ticks +=
                    (unsigned long long)
                    (pr1 - pr0);
            }
        }

#endif

    }


    /* ========================================================
     * END TIMING
     * ========================================================
     */

    const slam_tick_t t_end =
        slam_ticks_now();


    const unsigned long long wall_ticks =
        (unsigned long long)
        (t_end - t0);


    const unsigned long long clean_ticks =
        (wall_ticks >
         progress_ticks)

        ?

        (wall_ticks -
         progress_ticks)

        :

        0ULL;


    const double wall_s =
        slam_ticks_seconds(
            (slam_tick_t)
            wall_ticks
        );


    const double progress_io_s =
        slam_ticks_seconds(
            (slam_tick_t)
            progress_ticks
        );


    const double sec =
        slam_ticks_seconds(
            (slam_tick_t)
            clean_ticks
        );


    if (traj)
        fclose(traj);


#if SLAM_PROGRESS_ENABLE

    printf(
        "PROGRESS_END|"
        "algo=EKF_SLAM_2D|"
        "dataset=%s|"
        "completed=%d|"
        "algorithm_s=%.3f|"
        "wall_s=%.3f\n",

        meta->name,

        run_steps,

        sec,

        wall_s
    );


    fflush(stdout);

#endif


    /*
     * Reports.
     */

    print_report(
        meta,
        &stats,
        run_steps,
        nLM,
        sec,
        wall_s,
        progress_io_s,
        sqp,
        sqyaw,
        ngt
    );


    print_profile_report(
        sec
    );


    const int ok =
        (
            stats.capacity_drops == 0 &&
            stats.numerical_failures == 0
        );


    printf(
        "AUTO_DATASET_END=%s|status=%s\n",

        meta->name,

        ok
        ? "PASS"
        : "CHECK_WARNINGS"
    );


    return ok
        ? 0
        : 3;
}


/* ============================================================
 * MAIN
 * ============================================================
 */

int main(void)



{
#if defined(SLAM_XILINX_BAREMETAL) || (defined(__arm__) && !defined(__linux__))
    usleep(1); /* xiltimer : demarre le Global Timer (XTime_GetTime ne le fait pas) */
#endif
#if SLAM_DOWNDATE_VARIANT == 4 /* Q4 */
    if (acc_init() != 0) {
        printf("ERREUR : l'accelerateur ne repond pas (bitstream charge ?)\n");
        printf("AUTO_CAMPAIGN_COMPLETE=YES\n");
        return 1;
    }
#endif
    printf("q1_downdate_variant=%d\n", SLAM_DOWNDATE_VARIANT);
#if SLAM_DOWNDATE_VARIANT == 3
    printf("q1_omp_threads=%d\n", omp_get_max_threads());
#else
    printf("q1_omp_threads=1\n");
#endif

    /*
     * Forest01 metadata.
     */

    const DatasetMeta forest01 = {

        FOREST01_NAME,

        FOREST01_N_STEPS,

        FOREST01_UNIQUE_IDS,

        84668ULL,

        110,

        137.225283630470,

        157,

        403,

        21.9,

        sizeof(
            slam_steps_forest01
        ),

        slam_steps_forest01[
            FOREST01_N_STEPS - 1
        ].timestamp

        -

        slam_steps_forest01[
            0
        ].timestamp
    };


    /*
     * Forest02 metadata.
     */

    const DatasetMeta forest02 = {

        FOREST02_NAME,

        FOREST02_N_STEPS,

        FOREST02_UNIQUE_IDS,

        152460ULL,

        120,

        143.424270931326,

        158,

        381,

        22.4,

        sizeof(
            slam_steps_forest02
        ),

        slam_steps_forest02[
            FOREST02_N_STEPS - 1
        ].timestamp

        -

        slam_steps_forest02[
            0
        ].timestamp
    };


    /*
     * Campaign header.
     */

    printf(
        "\n============================================================\n"
    );


    printf(
        " EKF-SLAM 2D AUTOMATED CAMPAIGN: FOREST01 -> FOREST02\n"
    );


    printf(
        " state=[x,y,yaw, lm1_x,lm1_y,...]\n"
    );


    printf(
        " obs=[range,bearing]\n"
    );


    printf(
        " One executable, two independent dataset runs.\n"
    );


    printf(
        " Platform: " SLAM_PLATFORM_STR "\n"
    );


    printf(
        " Timer: " SLAM_TIMER_STR "\n"
    );


    printf(
        "============================================================\n"
    );


    /*
     * Create output directory.
     *
     * The directory can also be created manually with:
     *
     * mkdir -p results
     */




    /*
     * Forest01.
     */

    const int rc1 =
        run_ekf_dataset(
            &forest01,
            get_forest01_step
        );


    printf(
        "\nAUTO_NEXT_DATASET=Forest02\n"
    );


    /*
     * Forest02.
     */

    const int rc2 =
        run_ekf_dataset(
            &forest02,
            get_forest02_step
        );


    /*
     * Final campaign result.
     */

#if SLAM_DOWNDATE_VARIANT == 4 /* Q4 : repartition du temps du downdate (Forest01 + Forest02) */
    printf("ACC|calls=%lu|flush_s=%.3f|compute_s=%.3f|inval_s=%.3f\n",
           g_acc_times.calls,
           (double)g_acc_times.flush / SLAM_TIMER_HZ,
           (double)g_acc_times.compute / SLAM_TIMER_HZ,
           (double)g_acc_times.inval / SLAM_TIMER_HZ);
#endif

    printf(
        "\nAUTO_CAMPAIGN_COMPLETE=YES\n"
    );


    printf(
        "FOREST01_STATUS=%s\n",
        rc1 == 0
        ? "PASS"
        : "CHECK_WARNINGS"
    );


    printf(
        "FOREST02_STATUS=%s\n",
        rc2 == 0
        ? "PASS"
        : "CHECK_WARNINGS"
    );


    return (
        rc1 == 0 &&
        rc2 == 0
    )
    ? 0
    : 3;
}