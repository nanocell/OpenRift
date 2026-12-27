// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Steady mapping of the headset's clock to the computer's.
 * @ingroup drv_rift_s
 */

#pragma once

#include "xrt/xrt_defines.h"
#include "util/u_time.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RIFT_S_CLOCK_BUCKETS 8

/*!
 * The motion sensor's samples and the camera pictures carry the headset's own time, which is exact. Reports reach us
 * anything from a few tenths of a millisecond to many milliseconds later, in bursts. Following the average of that
 * moves the time of every sample back and forth, and not alike for the motion sensor and the pictures: a picture is
 * converted tens of milliseconds after the motion sensor samples of the same moment.
 *
 * So follow the reports that came through quickest, over a few seconds, and move towards them no faster than two
 * crystals can drift apart. All zeros is a valid start.
 */
struct rift_s_clock
{
	bool valid;
	time_duration_ns offset_ns; //!< Add to the headset's time to get the computer's
	time_duration_ns average_ns; //!< The same as a running average of the last reports, to compare with

	time_duration_ns quickest_ns[RIFT_S_CLOCK_BUCKETS]; //!< Smallest offset seen in each stretch of time
	timepoint_ns bucket_start_ns;
	uint32_t bucket;
	uint32_t bucket_count;
	timepoint_ns last_ns;

	//! For the log: how late reports were, and how far a running average would have moved.
	struct
	{
		timepoint_ns start_ns;
		uint32_t count;
		uint32_t over_2ms;
		uint32_t over_8ms;
		time_duration_ns sum_ns;
		time_duration_ns max_ns;
		time_duration_ns average_low_ns;
		time_duration_ns average_high_ns;
		time_duration_ns first_offset_ns;
	} log;
};

/*!
 * A report arrived.
 *
 * @param device_ns When the headset made it, by the headset's clock
 * @param local_ns  When we got it, by the computer's clock
 * @return How far the mapping jumped, 0 when it moved at the pace of two drifting crystals
 */
time_duration_ns
rift_s_clock_push(struct rift_s_clock *c, uint64_t device_ns, timepoint_ns local_ns);

//! Forget everything, for example when the headset was reconnected.
void
rift_s_clock_reset(struct rift_s_clock *c);

#ifdef __cplusplus
}
#endif
