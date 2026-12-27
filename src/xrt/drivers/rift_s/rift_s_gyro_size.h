// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Learns how much too little or too much turning the gyroscope of the headset measures.
 * @ingroup drv_rift_s
 *
 * The factory's calibration has the size of the gyroscope's values, but it changes with age and temperature: on one
 * headset the cameras see 0.7 % more turning when warm and 0.4 % when it has just started. Over a turn of 20 degrees
 * that is 0.14 degrees, which head tracking takes for 4 mm of movement at 1.8 m, until the cameras correct it.
 *
 * Over half a second or more head tracking follows the cameras. So the turning between two of its poses is compared with
 * what the gyroscope measured in that time. What differs is explained by a wrong size, a constant error and pictures
 * that are later or earlier than thought. All in the frame of the motion sensor. Costs next to nothing, no locks.
 */
#pragma once

#include "xrt/xrt_defines.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RIFT_S_GYRO_SIZE_SAMPLES 2048 //!< About two seconds
#define RIFT_S_GYRO_SIZE_VALUES 5     //!< Size, three of the constant error, time
#define RIFT_S_GYRO_SIZE_SURE_ENOUGH 0.0018f

struct rift_s_gyro_size_sample
{
	int64_t ts_ns;
	double q[4];           //!< All turning so far, x y z w
	double turned[3];      //!< Sum of the turning, in the frame at the start
	double frames[3][3];   //!< Sum of the frames over time, for a constant error
	double rate[3];        //!< rad/s
};

struct rift_s_gyro_size
{
	struct rift_s_gyro_size_sample samples[RIFT_S_GYRO_SIZE_SAMPLES];
	uint32_t count, last;

	//! The pose of head tracking that the next one is compared with.
	bool have_pose;
	int64_t pose_ns;
	double pose_q[4];

	double normal[RIFT_S_GYRO_SIZE_VALUES][RIFT_S_GYRO_SIZE_VALUES], right[RIFT_S_GYRO_SIZE_VALUES];
	double misfit;         //!< How much larger the errors are than thought, squared
	uint32_t used, refused, refused_in_a_row;

	float learned, sure;   //!< 0.007: the cameras see 0.7 % more turning. And its uncertainty
	float later_s;         //!< So much later than thought are the pictures
	float now;             //!< What is used: follows @ref learned slowly once that is sure enough
};

//! Start with what was learned last time, or with 0 and a large @p sure.
void
rift_s_gyro_size_init(struct rift_s_gyro_size *g, float learned, float sure);

//! A sample of the gyroscope in rad/s, before any correction.
void
rift_s_gyro_size_imu(struct rift_s_gyro_size *g, int64_t ts_ns, const struct xrt_vec3 *gyro);

//! A pose of head tracking, not a predicted or smoothed one.
void
rift_s_gyro_size_pose(struct rift_s_gyro_size *g, int64_t ts_ns, const struct xrt_quat *orientation);

//! Head tracking started again, so its next pose has nothing to do with the last.
void
rift_s_gyro_size_lost(struct rift_s_gyro_size *g);

//! From the last session.
bool
rift_s_gyro_size_load(const char *path, float *out_learned, float *out_sure);

bool
rift_s_gyro_size_save(const char *path, float learned, float sure);

#ifdef __cplusplus
}
#endif
