// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Blends small corrections of a predicted pose in, instead of showing them as jumps.
 * @ingroup aux_tracking
 */

#pragma once

#include "xrt/xrt_defines.h"
#include "util/u_time.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * Every new SLAM sample replaces the prediction made from the sample before it, and the two differ by a millimetre
 * or so. Showing that difference at once makes a still view tremble. This keeps the difference as an offset that
 * fades out, continuous in position and velocity.
 *
 * It adds no latency to motion: the offset holds only what the predictions disagree about, never the motion that
 * they share.
 */
struct t_pose_blend
{
	bool active;
	timepoint_ns ts;             //!< When the offset below was measured
	double tau_s;                //!< Time constant of the fade
	double tau_still_s;          //!< Time constant while the head is still, 0 for the usual one. Shorter in motion
	struct xrt_vec3 position;    //!< Shown minus predicted position, metres
	struct xrt_vec3 velocity;    //!< Shown minus predicted velocity, metres per second
	struct xrt_vec3 orientation; //!< Shown relative to predicted orientation, world space rotation vector
};

//! Forget the offset, for example when the tracker starts a new map.
void
t_pose_blend_reset(struct t_pose_blend *b);

/*!
 * A new sample replaced the one that predictions start from.
 *
 * @param before Prediction for @p ts from the old sample, without blending
 * @param after  Prediction for @p ts from the new sample, without blending
 */
void
t_pose_blend_update(struct t_pose_blend *b,
                    const struct xrt_space_relation *before,
                    const struct xrt_space_relation *after,
                    timepoint_ns ts);

//! Add what is left of the offset at @p ts to a prediction for that time.
void
t_pose_blend_apply(const struct t_pose_blend *b, timepoint_ns ts, struct xrt_space_relation *inout_relation);

#ifdef __cplusplus
}
#endif
