#ifndef SLAM_PLATFORM_H
#define SLAM_PLATFORM_H

#include <stdint.h>

/*
 * Timing abstraction:
 *
 * Zynq-7000 bare-metal:
 *     XTime / XTime_GetTime()
 *
 * Host/Linux:
 *     clock_gettime(CLOCK_MONOTONIC)
 */

#if defined(SLAM_XILINX_BAREMETAL) || defined(__XILINX__)

#include "xtime_l.h"

typedef XTime slam_tick_t;

static inline slam_tick_t slam_ticks_now(void)
{
    XTime t;
    XTime_GetTime(&t);
    return t;
}

static inline double slam_ticks_seconds(slam_tick_t dt)
{
    return (double)dt / (double)COUNTS_PER_SECOND;
}

#else

#include <time.h>

typedef uint64_t slam_tick_t;

static inline slam_tick_t slam_ticks_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);

    return (slam_tick_t)ts.tv_sec * 1000000000ULL
         + (slam_tick_t)ts.tv_nsec;
}

static inline double slam_ticks_seconds(slam_tick_t dt)
{
    return (double)dt * 1e-9;
}

#endif

#endif