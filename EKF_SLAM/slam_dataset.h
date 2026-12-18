#ifndef SLAM_DATASET_H
#define SLAM_DATASET_H
#include "slam_config.h"
#if defined(SLAM_DATASET_FOREST01) && defined(SLAM_DATASET_FOREST02)
#error "Select only one dataset"
#elif defined(SLAM_DATASET_FOREST01)
#include "slam_dataset_forest01.h"
#elif defined(SLAM_DATASET_FOREST02)
#include "slam_dataset_forest02.h"
#else
#error "Define SLAM_DATASET_FOREST01 or SLAM_DATASET_FOREST02"
#endif
#endif
