// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Rejects diverged SLAM poses and supplies the fallback HMD pose.
 *
 * Validate source samples, separately from historical and predicted queries. A lost pose holds
 * position and follows IMU attitude. Ordinary loss retains the map alignment; a backend reset
 * invalidates it. Temporary tracking does not confirm a saved boundary's world frame.
 * @ingroup drv_rift_s
 */
#include "rift_s_slam_guard.h"

#include "math/m_api.h"
#include "math/m_vec3.h"

#include <math.h>
#include <string.h>

static const struct xrt_quat identity_quat = {0, 0, 0, 1};

static bool
pose_is_finite(const struct xrt_pose *p)
{
	return isfinite(p->position.x) && isfinite(p->position.y) && isfinite(p->position.z) &&
	       isfinite(p->orientation.x) && isfinite(p->orientation.y) && isfinite(p->orientation.z) &&
	       isfinite(p->orientation.w);
}

bool
rift_s_slam_guard_pose_usable(const struct xrt_pose *p, const struct xrt_quat *fusion)
{
	if (!pose_is_finite(p)) return false;
	float norm = p->orientation.x * p->orientation.x + p->orientation.y * p->orientation.y +
	             p->orientation.z * p->orientation.z + p->orientation.w * p->orientation.w;
	if (!(norm > 0.9f && norm < 1.1f)) return false;
	// Compare gravity in the body frame: world yaw is arbitrary, physical head tilt is not.
	struct xrt_vec3 up = {0, 1, 0}, slam_up, imu_up;
	struct xrt_quat inverse;
	math_quat_invert(&p->orientation, &inverse);
	math_quat_rotate_vec3(&inverse, &up, &slam_up);
	math_quat_invert(fusion, &inverse);
	math_quat_rotate_vec3(&inverse, &up, &imu_up);
	return m_vec3_dot(slam_up, imu_up) >= 0.70710678f;
}

//! Published head pose with another alignment.
static void
head_in(const struct rift_s_slam_guard *g, const struct xrt_pose *world_from_slam, struct xrt_pose *out)
{
	struct xrt_pose inverse, raw_good;
	math_pose_invert(&g->align, &inverse);
	math_pose_transform(&inverse, &g->good, &raw_good);
	math_pose_transform(world_from_slam, &raw_good, out);
}

static float
angle_between(const struct xrt_quat *a, const struct xrt_quat *b)
{
	return 2 * acosf(fminf(1, fabsf(a->x * b->x + a->y * b->y + a->z * b->z + a->w * b->w)));
}

//! Glide to another alignment at the given speeds at the head, within the given time.
static void
start_transition(struct rift_s_slam_guard *g,
                 const struct xrt_pose *to,
                 float distance_m,
                 float angle_rad,
                 float speed_mps,
                 float speed_rps,
                 float max_s,
                 bool with_head)
{
	float seconds = fminf(max_s, fmaxf(2.0f, fmaxf(distance_m / speed_mps, angle_rad / speed_rps)));
	g->world_transition = true;
	g->transition_from = g->align;
	g->transition_to = *to;
	g->transition_progress = 0;
	g->transition_with_head = with_head;
	g->transition_duration_ns = (int64_t)(seconds * 1e9f);
}

/*!
 * How fast a slow correction may go, 0 to 1, for the head movement between two samples in the SLAM frame.
 * At full speed, 5 mm/s, it is under 2 % of the movement that hides it. The first centimetres and degrees per
 * second are the trembling of a head at rest and of the tracking itself.
 */
static float
head_hides(const struct xrt_pose *from, const struct xrt_pose *to, float dt_s)
{
	if (!(dt_s > 1e-4f)) return 0;
	float speed = m_vec3_len(m_vec3_sub(to->position, from->position)) / dt_s;
	float rate = angle_between(&from->orientation, &to->orientation) / dt_s;
	float hidden = fmaxf(0, (speed - 0.05f) / 0.30f) + fmaxf(0, (rate - DEG_TO_RAD(6)) / DEG_TO_RAD(40));
	return isfinite(hidden) ? fminf(1, hidden) : 0;
}

// Evaluate the correction at the head, not at the SLAM origin. A reset can put
// that origin anywhere while the recovered head still agrees with the room.
static void
correct_head(const struct rift_s_slam_guard *g,
             const struct xrt_pose *world_from_slam,
             struct xrt_pose *out_corrected,
             float *out_distance,
             float *out_angle)
{
	struct xrt_pose corrected = g->good;
	if (g->world_valid && g->have_good) head_in(g, world_from_slam, &corrected);
	*out_corrected = corrected;
	*out_distance = m_vec3_len(m_vec3_sub(corrected.position, g->good.position));
	*out_angle = angle_between(&g->good.orientation, &corrected.orientation);
}

//! The published frame was corrected: @ref rift_s_slam_guard::align was @p from until now.
static void
note_shift(struct rift_s_slam_guard *g, const struct xrt_pose *from, bool slow)
{
	struct xrt_pose inverse, step, sum;
	math_pose_invert(from, &inverse);
	math_pose_transform(&g->align, &inverse, &step);
	math_pose_transform(&step, &g->room_shift.pose, &sum);
	rift_s_slam_guard_yaw_of(&sum.orientation, &sum.orientation);
	g->room_shift.pose = sum;
	g->room_shift.count++;
	g->room_shift.slow = slow;
}

bool
rift_s_slam_guard_correction(const struct rift_s_slam_guard *g,
                             const struct xrt_pose *world_from_slam,
                             float *out_distance_m,
                             float *out_angle_rad)
{
	*out_distance_m = *out_angle_rad = 0;
	if (!g->world_valid || !g->have_good || !pose_is_finite(world_from_slam)) {
		return false;
	}
	struct xrt_pose corrected;
	correct_head(g, world_from_slam, &corrected, out_distance_m, out_angle_rad);
	return true;
}

bool
rift_s_slam_guard_follow_world(struct rift_s_slam_guard *g, const struct xrt_pose *world_from_slam)
{
	if (g->state != RIFT_S_SLAM_GUARD_TRACKING || !g->world_valid || !g->have_good || !g->room_continuous ||
	    !pose_is_finite(world_from_slam))
		return false;
	struct xrt_pose corrected;
	float distance, angle;
	correct_head(g, world_from_slam, &corrected, &distance, &angle);
	if (distance > RIFT_S_SLAM_GUARD_MAX_DRIFT_M || angle > DEG_TO_RAD(RIFT_S_SLAM_GUARD_MAX_DRIFT_DEG))
		return false;
	rift_s_slam_guard_set_world(g, world_from_slam);
	return true;
}

void
rift_s_slam_guard_set_world(struct rift_s_slam_guard *g, const struct xrt_pose *world_from_slam)
{
	struct xrt_pose corrected;
	float distance, angle;
	correct_head(g, world_from_slam, &corrected, &distance, &angle);
	bool small = distance <= 0.5f && angle <= DEG_TO_RAD(15);
	bool changed = distance > 1e-5f || angle > DEG_TO_RAD(0.01);
	g->world_transition = g->room_continuous && small && changed && g->world_valid && g->have_good &&
	                      g->state == RIFT_S_SLAM_GUARD_TRACKING;
	g->world_vote_count = 0;
	if (g->world_transition) {
		// Not longer than this: the room counts as lost meanwhile, and the user is told so after 5 s.
		start_transition(g, world_from_slam, distance, angle, 0.02f, DEG_TO_RAD(1), 4.0f, false);
		g->world_following = false;
	} else {
		const struct xrt_pose before = g->align;
		const bool shown = g->world_valid && g->have_good && g->state == RIFT_S_SLAM_GUARD_TRACKING;
		if (g->have_good) {
			// The 3DoF orientation goes on in the corrected heading.
			struct xrt_quat inverse, turn;
			math_quat_invert(&g->good.orientation, &inverse);
			math_quat_rotate(&corrected.orientation, &inverse, &turn);
			rift_s_slam_guard_yaw_of(&turn, &turn);
			math_quat_rotate(&turn, &g->fallback_yaw, &g->fallback_yaw);
		}
		g->good = corrected;
		g->align = *world_from_slam;
		if (shown && changed) {
			note_shift(g, &before, false);
		}
	}
	g->boundary_confirmed = true;
	g->room_continuous = true;
	g->world_valid = true;
}

static float
median(float *v, uint32_t n)
{
	for (uint32_t i = 1; i < n; i++) {
		float x = v[i];
		uint32_t j = i;
		for (; j > 0 && v[j - 1] > x; j--) v[j] = v[j - 1];
		v[j] = x;
	}
	return n % 2 ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

bool
rift_s_slam_guard_vote_world(struct rift_s_slam_guard *g,
                             const struct xrt_pose *world_from_slam,
                             int64_t ts_ns,
                             float *out_distance_m,
                             float *out_angle_rad)
{
	*out_distance_m = *out_angle_rad = 0;
	if (g->state != RIFT_S_SLAM_GUARD_TRACKING || !g->world_valid || !g->have_good || !g->room_continuous ||
	    !g->boundary_confirmed || !pose_is_finite(world_from_slam)) {
		return false;
	}
	uint32_t slot = g->world_vote_count++ % RIFT_S_SLAM_GUARD_WORLD_VOTES;
	g->world_votes[slot] = *world_from_slam;
	g->world_vote_ns[slot] = ts_ns;

	// Where the head would be with each vote, relative to where it is shown.
	float x[RIFT_S_SLAM_GUARD_WORLD_VOTES], y[RIFT_S_SLAM_GUARD_WORLD_VOTES], z[RIFT_S_SLAM_GUARD_WORLD_VOTES],
	    yaw[RIFT_S_SLAM_GUARD_WORLD_VOTES];
	uint32_t stored = g->world_vote_count < RIFT_S_SLAM_GUARD_WORLD_VOTES ? g->world_vote_count
	                                                                     : RIFT_S_SLAM_GUARD_WORLD_VOTES;
	uint32_t n = 0;
	struct xrt_quat inverse;
	math_quat_invert(&g->align.orientation, &inverse);
	for (uint32_t i = 0; i < stored; i++) {
		if (ts_ns - g->world_vote_ns[i] > RIFT_S_SLAM_GUARD_WORLD_VOTE_AGE_NS) continue;
		struct xrt_pose head;
		struct xrt_quat turn;
		head_in(g, &g->world_votes[i], &head);
		math_quat_rotate(&g->world_votes[i].orientation, &inverse, &turn);
		struct xrt_vec3 d = m_vec3_sub(head.position, g->good.position);
		x[n] = d.x;
		y[n] = d.y;
		z[n] = d.z;
		yaw[n++] = 2 * atanf(turn.y / (fabsf(turn.w) > 1e-6f ? turn.w : 1e-6f));
	}
	if (n < RIFT_S_SLAM_GUARD_WORLD_VOTES_MIN) return false;

	struct xrt_vec3 move = {median(x, n), median(y, n), median(z, n)};
	float turn_rad = median(yaw, n), distance = m_vec3_len(move);
	// Less than this is the noise of the recognition itself.
	if (distance < 0.015f && fabsf(turn_rad) < DEG_TO_RAD(0.5f)) return false;

	// Turn about the head, then move it.
	struct xrt_pose to;
	struct xrt_quat turn = {0, sinf(turn_rad / 2), 0, cosf(turn_rad / 2)};
	struct xrt_vec3 arm = m_vec3_sub(g->align.position, g->good.position);
	math_quat_rotate(&turn, &g->align.orientation, &to.orientation);
	math_quat_normalize(&to.orientation);
	math_quat_rotate_vec3(&turn, &arm, &to.position);
	to.position = m_vec3_add(m_vec3_add(to.position, g->good.position), move);
	start_transition(g, &to, distance, fabsf(turn_rad), 0.005f, DEG_TO_RAD(0.25f), 20.0f, true);
	g->world_following = true;
	*out_distance_m = distance;
	*out_angle_rad = fabsf(turn_rad);
	return true;
}

static void
apply_align(const struct xrt_pose *align, const struct xrt_pose *raw, struct xrt_pose *out)
{
	struct xrt_pose result;
	math_quat_rotate(&align->orientation, &raw->orientation, &result.orientation);
	math_quat_normalize(&result.orientation);
	math_quat_rotate_vec3(&align->orientation, &raw->position, &result.position);
	result.position = m_vec3_add(result.position, align->position);
	*out = result;
}

//! Checks a step from @p from to @p to against the jump and speed limits.
static enum rift_s_slam_guard_reason
check_step(const struct xrt_vec3 *from, int64_t from_ns, const struct xrt_vec3 *to, int64_t to_ns, float *out_step)
{
	float step = m_vec3_len(m_vec3_sub(*to, *from));
	double dt_s = fabs((double)(to_ns - from_ns)) / 1e9;
	*out_step = step;
	if (step > RIFT_S_SLAM_GUARD_MAX_STEP_M) {
		return RIFT_S_SLAM_GUARD_JUMP;
	}
	if (step > RIFT_S_SLAM_GUARD_STEP_TOLERANCE_M + RIFT_S_SLAM_GUARD_MAX_SPEED_MPS * dt_s) {
		return RIFT_S_SLAM_GUARD_SPEED;
	}
	return RIFT_S_SLAM_GUARD_OK;
}

//! Height outside the room (below the nominal floor or far above it).
static bool
outside_room(const struct xrt_vec3 *p, const struct xrt_vec3 *no_pose_position)
{
	float floor_y = no_pose_position->y - RIFT_S_SLAM_GUARD_EYE_HEIGHT_M;
	return p->y < floor_y - RIFT_S_SLAM_GUARD_BELOW_FLOOR_M || p->y > floor_y + RIFT_S_SLAM_GUARD_ABOVE_FLOOR_M;
}

bool
rift_s_slam_guard_query(const struct rift_s_slam_guard *g, const struct xrt_pose *raw, int64_t query_ns,
                         const struct xrt_quat *fusion, const struct xrt_vec3 *no_pose_position,
                         struct xrt_pose *out)
{
	if (g->state != RIFT_S_SLAM_GUARD_TRACKING || !g->world_valid ||
	    !rift_s_slam_guard_pose_usable(raw, fusion)) return false;
	struct xrt_pose aligned;
	apply_align(&g->align, raw, &aligned);
	float step;
	if (m_vec3_len(aligned.position) > RIFT_S_SLAM_GUARD_MAX_DISTANCE_M ||
	    outside_room(&aligned.position, no_pose_position) ||
	    check_step(&g->good.position, g->good_ns, &aligned.position, query_ns, &step) != RIFT_S_SLAM_GUARD_OK)
		return false;
	*out = aligned;
	return true;
}

static bool
reset_due(const struct rift_s_slam_guard *g, int64_t ts_ns)
{
	if (g->reset_pending) {
		return false;
	}
	return !g->have_reset || (ts_ns - g->last_reset_ns) >= RIFT_S_SLAM_GUARD_RESET_INTERVAL_NS;
}

void
rift_s_slam_guard_init(struct rift_s_slam_guard *g)
{
	memset(g, 0, sizeof(*g));
	g->state = RIFT_S_SLAM_GUARD_ACQUIRING;
	g->good.orientation = identity_quat;
	g->align.orientation = identity_quat;
	g->fallback_yaw = identity_quat;
	g->stable_last.orientation = identity_quat;
	g->room_shift.pose.orientation = identity_quat;
}

struct xrt_vec3
rift_s_slam_guard_no_pose_position(float origin_offset_y)
{
	struct xrt_vec3 p = {0, RIFT_S_SLAM_GUARD_EYE_HEIGHT_M - origin_offset_y, 0};
	return p;
}

void
rift_s_slam_guard_yaw_of(const struct xrt_quat *q, struct xrt_quat *out_yaw)
{
	struct xrt_quat yaw = {0, q->y, 0, q->w};
	float len = sqrtf(yaw.y * yaw.y + yaw.w * yaw.w);
	if (!(len > 1e-6f)) {
		*out_yaw = identity_quat;
		return;
	}
	yaw.y /= len;
	yaw.w /= len;
	*out_yaw = yaw;
}

void
rift_s_slam_guard_fallback_pose(const struct rift_s_slam_guard *g,
                                const struct xrt_quat *fusion_orientation,
                                const struct xrt_vec3 *no_pose_position,
                                struct xrt_pose *out_pose)
{
	math_quat_rotate(&g->fallback_yaw, fusion_orientation, &out_pose->orientation);
	float norm = out_pose->orientation.x * out_pose->orientation.x + out_pose->orientation.y * out_pose->orientation.y +
	             out_pose->orientation.z * out_pose->orientation.z + out_pose->orientation.w * out_pose->orientation.w;
	if (isfinite(norm) && norm > 0.5f) math_quat_normalize(&out_pose->orientation);
	else out_pose->orientation = g->have_good ? g->good.orientation : identity_quat;
	out_pose->position = g->have_good ? g->good.position : *no_pose_position;
}

/*!
 * Take over an accepted pose. The 3DoF orientation can take its place at any moment, also without a loss being declared,
 * such as for a sample that comes late. So its heading must always be the one that is shown now.
 */
static void
accept(struct rift_s_slam_guard *g, const struct xrt_pose *pose, int64_t ts_ns, const struct xrt_quat *fusion_orientation)
{
	g->good = *pose;
	g->good_ns = ts_ns;
	g->have_good = true;

	struct xrt_quat inv_fusion, delta;
	math_quat_invert(fusion_orientation, &inv_fusion);
	math_quat_rotate(&pose->orientation, &inv_fusion, &delta);
	rift_s_slam_guard_yaw_of(&delta, &g->fallback_yaw);
}

void
rift_s_slam_guard_backend_started(struct rift_s_slam_guard *g, int64_t ts_ns)
{
	g->reset_pending = false;
	g->invalid_since_ns = 0;
	g->have_reset = true;
	g->last_reset_ns = ts_ns;
	g->stable_samples = 0;
}

bool
rift_s_slam_guard_take_reset(struct rift_s_slam_guard *g, int64_t ts_ns)
{
	if (!g->reset_pending) {
		return false;
	}
	g->reset_pending = false;
	g->have_reset = true;
	g->last_reset_ns = ts_ns;
	g->resets++;
	g->world_valid = false;
	g->boundary_confirmed = false;
	g->world_transition = false;
	g->world_vote_count = 0;
	// Samples queued before the reset belong to the diverged run.
	g->stable_samples = 0;
	return true;
}

static void
enter_diverged(struct rift_s_slam_guard *g,
               int64_t ts_ns,
               bool diverged,
               float distance,
               float step)
{
	if (g->state == RIFT_S_SLAM_GUARD_TRACKING) {
		// From here on the place of the head is held, and tracking continues from there.
		g->room_shift.frame_since_ns = g->good_ns;
	}
	g->state = RIFT_S_SLAM_GUARD_DIVERGED;
	g->stable_samples = 0;
	// A held pose is still useful, but saved bounds need fresh visual confirmation
	// after tracking loss. Do not publish a stale binding during recovery.
	g->boundary_confirmed = false;
	g->world_transition = false;
	g->world_vote_count = 0;

	if (diverged) {
		g->divergences++;
		g->last_reject_distance_m = distance;
		g->last_reject_step_m = step;
		if (reset_due(g, ts_ns)) {
			g->reset_pending = true;
		}
	}
}

void
rift_s_slam_guard_suspend(struct rift_s_slam_guard *g)
{
	g->boundary_confirmed = false;
	g->world_transition = false;
	g->world_vote_count = 0;
	if (g->state == RIFT_S_SLAM_GUARD_TRACKING) {
		enter_diverged(g, 0, false, 0.0f, 0.0f);
	}
}

bool
rift_s_slam_guard_verify_world(struct rift_s_slam_guard *g, const struct xrt_pose *world_from_slam,
                               uint32_t confirmations)
{
	if (confirmations < 3) return true;
	const struct xrt_pose *alignment = g->world_transition ? &g->transition_to : &g->align;
	// At the head, because a small turn moves a distant SLAM origin far. Smaller drift is for the slow correction.
	struct xrt_pose now = *alignment, voted = *world_from_slam;
	if (g->have_good) {
		head_in(g, alignment, &now);
		head_in(g, world_from_slam, &voted);
	}
	bool agrees = pose_is_finite(world_from_slam) &&
	              m_vec3_len(m_vec3_sub(now.position, voted.position)) < RIFT_S_SLAM_GUARD_WORLD_DRIFT_M &&
	              angle_between(&now.orientation, &voted.orientation) < DEG_TO_RAD(3);
	if (!agrees) {
		g->boundary_confirmed = false;
		g->world_transition = false;
		g->world_vote_count = 0;
	}
	return agrees;
}

//! Feeds a raw sample into the stability run used while acquiring or diverged.
static enum rift_s_slam_guard_reason
settle(struct rift_s_slam_guard *g, bool slam_valid, const struct xrt_pose *raw, int64_t ts_ns)
{
	if (!slam_valid) {
		g->stable_samples = 0;
		if (g->have_good && ts_ns - g->good_ns > RIFT_S_SLAM_GUARD_RESET_INTERVAL_NS && reset_due(g, ts_ns))
			g->reset_pending = true;
		return RIFT_S_SLAM_GUARD_NO_POSE;
	}

	enum rift_s_slam_guard_reason reason = RIFT_S_SLAM_GUARD_OK;
	float step = 0.0f;
	if (!pose_is_finite(raw)) {
		reason = RIFT_S_SLAM_GUARD_NOT_FINITE;
	} else if (m_vec3_len(raw->position) > RIFT_S_SLAM_GUARD_MAX_DISTANCE_M) {
		reason = RIFT_S_SLAM_GUARD_TOO_FAR;
	} else if (g->stable_samples > 0) {
		reason = check_step(&g->stable_last.position, g->stable_last_ns, &raw->position, ts_ns, &step);
	}

	bool far_off = reason == RIFT_S_SLAM_GUARD_NOT_FINITE || reason == RIFT_S_SLAM_GUARD_TOO_FAR;
	bool still_diverging = far_off || (reason != RIFT_S_SLAM_GUARD_OK && g->state == RIFT_S_SLAM_GUARD_DIVERGED);
	if (still_diverging && reset_due(g, ts_ns)) {
		// Retry the re-initialisation at the rate limit.
		g->reset_pending = true;
	}
	if (far_off) {
		g->stable_samples = 0;
		return reason;
	}

	if (reason != RIFT_S_SLAM_GUARD_OK || g->stable_samples == 0) {
		// A jump starts a new run here: a re-initialised SLAM snaps to its new origin.
		g->stable_samples = 0;
		g->stable_start_ns = ts_ns;
	}
	g->stable_samples++;
	g->stable_last = *raw;
	g->stable_last_ns = ts_ns;

	if (reason != RIFT_S_SLAM_GUARD_OK) {
		return reason;
	}
	if (g->stable_samples < RIFT_S_SLAM_GUARD_STABLE_SAMPLES ||
	    (ts_ns - g->stable_start_ns) < RIFT_S_SLAM_GUARD_STABLE_NS) {
		return RIFT_S_SLAM_GUARD_SETTLING;
	}
	return RIFT_S_SLAM_GUARD_OK;
}

bool
rift_s_slam_guard_update(struct rift_s_slam_guard *g,
                         bool slam_valid,
                         const struct xrt_pose *slam_pose,
                         int64_t ts_ns,
                         const struct xrt_quat *fusion_orientation,
                         const struct xrt_vec3 *no_pose_position,
                         struct xrt_pose *out_pose,
                         enum rift_s_slam_guard_reason *out_reason)
{
	bool usable = slam_valid && rift_s_slam_guard_pose_usable(slam_pose, fusion_orientation);
	if (usable) {
		g->invalid_since_ns = 0;
	} else {
		if (g->invalid_since_ns == 0)
			g->invalid_since_ns = ts_ns;
		if (ts_ns - g->invalid_since_ns >= RIFT_S_SLAM_GUARD_RESET_INTERVAL_NS && reset_due(g, ts_ns))
			g->reset_pending = true;
	}
	if (slam_valid && pose_is_finite(slam_pose) && !usable) {
		*out_reason = RIFT_S_SLAM_GUARD_TILT;
		if (g->state == RIFT_S_SLAM_GUARD_TRACKING)
			enter_diverged(g, ts_ns, true, 0, 0);
		g->stable_samples = 0;
		rift_s_slam_guard_fallback_pose(g, fusion_orientation, no_pose_position, out_pose);
		return false;
	}
	if (g->state == RIFT_S_SLAM_GUARD_TRACKING) {
		// Duplicate/out-of-order reads cannot change the source anchor or trigger a reset.
		if (slam_valid && ts_ns <= g->good_ns) {
			*out_pose = g->good;
			*out_reason = RIFT_S_SLAM_GUARD_OK;
			return true;
		}
		if (!slam_valid || !pose_is_finite(slam_pose)) {
			*out_reason = slam_valid ? RIFT_S_SLAM_GUARD_NOT_FINITE : RIFT_S_SLAM_GUARD_NO_POSE;
			// A lost SLAM pose is not a divergence; a non-finite one is.
			enter_diverged(g, ts_ns, slam_valid, NAN, NAN);
			rift_s_slam_guard_fallback_pose(g, fusion_orientation, no_pose_position, out_pose);
			return false;
		}

		if (g->world_transition) {
			// Move the published frame slowly. Reframe history too, so this deliberate
			// correction cannot masquerade as a physical head jump in the source guard.
			struct xrt_pose previous = g->align, inverse, raw_good;
			math_pose_invert(&previous, &inverse);
			math_pose_transform(&inverse, &g->good, &raw_good);
			float dt_s = fminf(0.2f, (float)((double)(ts_ns - g->good_ns) / 1e9));
			float pace = g->transition_with_head ? head_hides(&raw_good, slam_pose, dt_s) : 1.0f;
			g->transition_progress += pace * dt_s / (float)((double)g->transition_duration_ns / 1e9);
			float t = fminf(1.0f, fmaxf(0.0f, g->transition_progress));
			math_pose_interpolate(&g->transition_from, &g->transition_to, t, &g->align);
			apply_align(&g->align, &raw_good, &g->good);
			note_shift(g, &previous, g->transition_with_head);
			g->world_transition = t < 1.0f;
		}
		struct xrt_pose aligned;
		apply_align(&g->align, slam_pose, &aligned);
		float distance = m_vec3_len(aligned.position);
		float step = 0.0f;
		enum rift_s_slam_guard_reason reason =
		    check_step(&g->good.position, g->good_ns, &aligned.position, ts_ns, &step);
		if (distance > RIFT_S_SLAM_GUARD_MAX_DISTANCE_M) {
			reason = RIFT_S_SLAM_GUARD_TOO_FAR;
		} else if (outside_room(&aligned.position, no_pose_position)) {
			reason = RIFT_S_SLAM_GUARD_HEIGHT;
		}

		if (reason == RIFT_S_SLAM_GUARD_OK) {
			accept(g, &aligned, ts_ns, fusion_orientation);
			*out_pose = aligned;
			*out_reason = RIFT_S_SLAM_GUARD_OK;
			return true;
		}

		*out_reason = reason;
		enter_diverged(g, ts_ns, true, distance, step);
		rift_s_slam_guard_fallback_pose(g, fusion_orientation, no_pose_position, out_pose);
		return false;
	}

	// Acquiring or diverged: publish the fallback until SLAM has been consistent for a while.
	struct xrt_pose fallback;
	rift_s_slam_guard_fallback_pose(g, fusion_orientation, no_pose_position, &fallback);

	if (g->stable_samples > 0 && ts_ns <= g->stable_last_ns) {
		*out_reason = RIFT_S_SLAM_GUARD_SETTLING;
		*out_pose = fallback;
		return false;
	}
	enum rift_s_slam_guard_reason reason = settle(g, slam_valid, slam_pose, ts_ns);
	if (reason != RIFT_S_SLAM_GUARD_OK) {
		*out_reason = reason;
		*out_pose = fallback;
		return false;
	}

	if (!g->world_valid || g->have_good) {
		// Recovery reanchors even an unannounced backend frame change onto the held pose.
		// Before first room admission this is an uncalibrated session frame. After
		// admission, room_continuous keeps the floor calibration through recovery.
		struct xrt_quat inv_raw, delta;
		math_quat_invert(&slam_pose->orientation, &inv_raw);
		math_quat_rotate(&fallback.orientation, &inv_raw, &delta);
		rift_s_slam_guard_yaw_of(&delta, &g->align.orientation);
		struct xrt_vec3 rotated;
		math_quat_rotate_vec3(&g->align.orientation, &slam_pose->position, &rotated);
		g->align.position = m_vec3_sub(fallback.position, rotated);
		g->world_valid = true;
	}
	if (g->state == RIFT_S_SLAM_GUARD_DIVERGED) {
		g->recoveries++;
	}

	g->state = RIFT_S_SLAM_GUARD_TRACKING;
	g->stable_samples = 0;
	struct xrt_pose aligned;
	apply_align(&g->align, slam_pose, &aligned);
	accept(g, &aligned, ts_ns, fusion_orientation);
	*out_pose = g->good;
	*out_reason = RIFT_S_SLAM_GUARD_OK;
	return true;
}

const char *
rift_s_slam_guard_reason_str(enum rift_s_slam_guard_reason reason)
{
	switch (reason) {
	case RIFT_S_SLAM_GUARD_OK: return "ok";
	case RIFT_S_SLAM_GUARD_NO_POSE: return "no_pose";
	case RIFT_S_SLAM_GUARD_NOT_FINITE: return "not_finite";
	case RIFT_S_SLAM_GUARD_TOO_FAR: return "too_far";
	case RIFT_S_SLAM_GUARD_HEIGHT: return "height";
	case RIFT_S_SLAM_GUARD_JUMP: return "jump";
	case RIFT_S_SLAM_GUARD_SPEED: return "speed";
	case RIFT_S_SLAM_GUARD_SETTLING: return "settling";
	case RIFT_S_SLAM_GUARD_TILT: return "gravity_mismatch";
	case RIFT_S_SLAM_GUARD_RELOCALIZING: return "relocalizing";
	}
	return "unknown";
}

enum rift_s_slam_feature_event
rift_s_slam_feature_gate_update(struct rift_s_slam_feature_gate *gate, bool known, int count, int64_t ts_ns)
{
	if (!known || ts_ns <= gate->last_ts_ns) {
		return RIFT_S_SLAM_FEATURES_NO_CHANGE;
	}
	gate->last_ts_ns = ts_ns;
	gate->last_count = count;

	bool low = count < RIFT_S_SLAM_FEATURES_MIN;
	if (low != gate->lost) {
		if (!gate->crossing) {
			gate->crossing = true;
			gate->crossing_since_ns = ts_ns;
		}
		if (ts_ns - gate->crossing_since_ns >= RIFT_S_SLAM_FEATURES_DWELL_NS) {
			gate->lost = low;
			gate->crossing = false;
			if (low) return RIFT_S_SLAM_FEATURES_LOST;
			// Startup poses can have no features until VIO initializes. Restarting on
			// that first acquisition puts the replacement backend into the same loop.
			bool reacquired = gate->have_features;
			gate->have_features = true;
			return reacquired ? RIFT_S_SLAM_FEATURES_RETURNED : RIFT_S_SLAM_FEATURES_NO_CHANGE;
		}
	} else {
		gate->crossing = false;
		if (!low) gate->have_features = true;
	}
	return RIFT_S_SLAM_FEATURES_NO_CHANGE;
}
