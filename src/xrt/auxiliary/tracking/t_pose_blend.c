// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Blends small corrections of a predicted pose in, instead of showing them as jumps.
 * @ingroup aux_tracking
 */

#include "t_pose_blend.h"

#include "math/m_api.h"
#include "math/m_vec3.h"

#include <math.h>
#include <string.h>

// Time constants of the fade. A still head shows every tremble, a fast one needs corrections soon.
#define TAU_STILL_S 0.05
#define TAU_FAST_S 0.03
#define FAST_SPEED_M_S 0.6f
#define FAST_RATE_RAD_S 2.0f

// A larger difference is a tracker that found its place again, not noise: show it at once.
#define MAX_POSITION_M 0.03f
#define MAX_ORIENTATION_RAD 0.035f

//! The rotation that a rotation vector stands for.
static struct xrt_quat
rotation_of(const struct xrt_vec3 *vector)
{
	struct xrt_vec3 half = m_vec3_mul_scalar(*vector, 0.5f);
	struct xrt_quat q;
	math_quat_exp(&half, &q);
	return q;
}

static bool
usable(const struct xrt_space_relation *r)
{
	const enum xrt_space_relation_flags needed =
	    XRT_SPACE_RELATION_POSITION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_VALID_BIT;
	// Not math_pose_validate: many small gyro steps leave a predicted orientation slightly off unit length.
	return (r->relation_flags & needed) == needed && math_vec3_validate(&r->pose.position) &&
	       math_quat_validate_within_1_percent(&r->pose.orientation);
}

//! What is left of the offset at @p ts: critically damped, so it neither jumps, kinks nor swings back.
static void
offset_at(const struct t_pose_blend *b,
          timepoint_ns ts,
          struct xrt_vec3 *out_position,
          struct xrt_vec3 *out_velocity,
          struct xrt_vec3 *out_orientation)
{
	*out_position = (struct xrt_vec3)XRT_VEC3_ZERO;
	*out_velocity = (struct xrt_vec3)XRT_VEC3_ZERO;
	*out_orientation = (struct xrt_vec3)XRT_VEC3_ZERO;
	if (!b->active) {
		return;
	}
	double s = ts > b->ts ? time_ns_to_s(ts - b->ts) : 0.0;
	double fade = exp(-s / b->tau_s);
	struct xrt_vec3 slope = m_vec3_add(b->velocity, m_vec3_mul_scalar(b->position, (float)(1.0 / b->tau_s)));
	*out_position =
	    m_vec3_mul_scalar(m_vec3_add(b->position, m_vec3_mul_scalar(slope, (float)s)), (float)fade);
	*out_velocity = m_vec3_mul_scalar(
	    m_vec3_sub(b->velocity, m_vec3_mul_scalar(slope, (float)(s / b->tau_s))), (float)fade);
	*out_orientation = m_vec3_mul_scalar(b->orientation, (float)((1.0 + s / b->tau_s) * fade));
}

void
t_pose_blend_reset(struct t_pose_blend *b)
{
	double tau_still_s = b->tau_still_s;
	memset(b, 0, sizeof(*b));
	b->tau_still_s = tau_still_s;
}

void
t_pose_blend_update(struct t_pose_blend *b,
                    const struct xrt_space_relation *before,
                    const struct xrt_space_relation *after,
                    timepoint_ns ts)
{
	if (!usable(before) || !usable(after)) {
		t_pose_blend_reset(b);
		return;
	}

	struct xrt_vec3 position, velocity, orientation;
	offset_at(b, ts, &position, &velocity, &orientation);

	// What was shown for this time, minus what the new sample says about it.
	position = m_vec3_add(position, m_vec3_sub(before->pose.position, after->pose.position));
	velocity = m_vec3_add(velocity, m_vec3_sub(before->linear_velocity, after->linear_velocity));

	struct xrt_quat shown = rotation_of(&orientation), inverse, difference;
	math_quat_rotate(&shown, &before->pose.orientation, &shown);
	math_quat_invert(&after->pose.orientation, &inverse);
	math_quat_rotate(&shown, &inverse, &difference);
	if (difference.w < 0) {
		difference = (struct xrt_quat){-difference.x, -difference.y, -difference.z, -difference.w};
	}
	math_quat_normalize(&difference);
	struct xrt_vec3 axis = {difference.x, difference.y, difference.z};
	float sine = m_vec3_len(axis);
	float angle = 2.0f * atan2f(sine, difference.w);
	orientation = sine > 1e-9f ? m_vec3_mul_scalar(axis, angle / sine) : m_vec3_mul_scalar(axis, 2.0f);

	if (!(m_vec3_len(position) <= MAX_POSITION_M) || !(angle <= MAX_ORIENTATION_RAD) ||
	    !isfinite(m_vec3_len(velocity))) {
		t_pose_blend_reset(b);
		return;
	}

	float motion = fmaxf(m_vec3_len(after->linear_velocity) / FAST_SPEED_M_S,
	                     m_vec3_len(after->angular_velocity) / FAST_RATE_RAD_S);
	motion = isfinite(motion) ? fminf(motion, 1.0f) : 1.0f;

	b->active = true;
	b->ts = ts;
	double tau_still_s = b->tau_still_s > 0 ? b->tau_still_s : TAU_STILL_S;
	b->tau_s = tau_still_s * (1.0 + (TAU_FAST_S / TAU_STILL_S - 1.0) * motion);
	b->position = position;
	b->velocity = velocity;
	b->orientation = orientation;
}

void
t_pose_blend_apply(const struct t_pose_blend *b, timepoint_ns ts, struct xrt_space_relation *inout_relation)
{
	if (!b->active || !usable(inout_relation)) {
		return;
	}
	struct xrt_vec3 position, velocity, orientation;
	offset_at(b, ts, &position, &velocity, &orientation);
	inout_relation->pose.position = m_vec3_add(inout_relation->pose.position, position);
	inout_relation->linear_velocity = m_vec3_add(inout_relation->linear_velocity, velocity);
	struct xrt_quat turn = rotation_of(&orientation);
	math_quat_rotate(&turn, &inout_relation->pose.orientation, &inout_relation->pose.orientation);
	math_quat_normalize(&inout_relation->pose.orientation);
}
