// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Says where the room is when enough looks at the whole map agree, also with others in between.
 * @ingroup drv_rift_s
 */
#pragma once

#include "math/m_api.h"
#include "math/m_vec3.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

//! A look about every 1.6 s, of which half find something.
#define RIFT_S_ROOM_VOTES 16
#define RIFT_S_ROOM_VOTE_AGE_NS 30000000000LL
#define RIFT_S_ROOM_VOTES_NEEDED 3
#define RIFT_S_ROOM_VOTE_M 0.04f
#define RIFT_S_ROOM_VOTE_RAD 0.0523599f

struct rift_s_room_vote
{
	struct xrt_pose world_from_slam; //!< Turned about the vertical only.
	int64_t ts_ns;
};

//! For one session of head tracking. Clear it for the next one.
struct rift_s_room_votes
{
	struct rift_s_room_vote votes[RIFT_S_ROOM_VOTES];
	uint32_t count;
};

//! How far apart two votes put the head.
static inline void
rift_s_room_vote_apart(const struct xrt_pose *a,
                       const struct xrt_pose *b,
                       const struct xrt_vec3 *head_in_slam,
                       float *out_m,
                       float *out_rad)
{
	struct xrt_vec3 pa, pb;
	math_pose_transform_point(a, head_in_slam, &pa);
	math_pose_transform_point(b, head_in_slam, &pb);
	const struct xrt_quat *p = &a->orientation, *q = &b->orientation;
	*out_m = m_vec3_len(m_vec3_sub(pa, pb));
	*out_rad = 2 * acosf(fminf(1, fabsf(p->x * q->x + p->y * q->y + p->z * q->z + p->w * q->w)));
}

/*!
 * Add a look. Head tracking slides little in half a minute, so right answers come back to the same place, and wrong
 * ones are here and there.
 *
 * @param[out] out_agree How many votes say the same as this one, itself included
 * @param[out] out_other The most that agree on some other place
 * @return true when this place has enough votes, and more than twice as many as any other
 */
static inline bool
rift_s_room_votes_add(struct rift_s_room_votes *v,
                      const struct xrt_pose *world_from_slam,
                      const struct xrt_vec3 *head_in_slam,
                      int64_t ts_ns,
                      uint32_t *out_agree,
                      uint32_t *out_other)
{
	struct rift_s_room_vote *vote = &v->votes[v->count++ % RIFT_S_ROOM_VOTES];
	vote->world_from_slam = *world_from_slam;
	vote->ts_ns = ts_ns;
	const uint32_t stored = v->count < RIFT_S_ROOM_VOTES ? v->count : RIFT_S_ROOM_VOTES;

	*out_agree = *out_other = 0;
	for (uint32_t i = 0; i < stored; i++) {
		if (ts_ns - v->votes[i].ts_ns > RIFT_S_ROOM_VOTE_AGE_NS)
			continue;
		float m, rad;
		rift_s_room_vote_apart(&v->votes[i].world_from_slam, world_from_slam, head_in_slam, &m, &rad);
		if (m < RIFT_S_ROOM_VOTE_M && rad < RIFT_S_ROOM_VOTE_RAD) {
			(*out_agree)++;
			continue;
		}
		// Just outside is the same place, seen badly.
		if (m < 3 * RIFT_S_ROOM_VOTE_M && rad < 3 * RIFT_S_ROOM_VOTE_RAD)
			continue;
		uint32_t agree = 0;
		for (uint32_t j = 0; j < stored; j++) {
			if (ts_ns - v->votes[j].ts_ns > RIFT_S_ROOM_VOTE_AGE_NS)
				continue;
			rift_s_room_vote_apart(&v->votes[i].world_from_slam, &v->votes[j].world_from_slam, head_in_slam,
			                       &m, &rad);
			agree += m < RIFT_S_ROOM_VOTE_M && rad < RIFT_S_ROOM_VOTE_RAD;
		}
		if (agree > *out_other)
			*out_other = agree;
	}
	return *out_agree >= RIFT_S_ROOM_VOTES_NEEDED && *out_agree > 2 * *out_other;
}

//! Quick looks that may fail before a place is given up.
#define RIFT_S_ROOM_HINT_TRIES 6
//! Quick looks settle a place only with a picture this much later than the one of the whole map, or seen from elsewhere.
#define RIFT_S_ROOM_HINT_LATER_NS 1000000000LL
#define RIFT_S_ROOM_HINT_MOVED_M 0.1f
#define RIFT_S_ROOM_HINT_TURNED_RAD 0.1745329f

/*!
 * Where a look at the whole map found the room. Such a look takes over a second and seldom finds anything, but a quick
 * one near the right place mostly does, and near a wrong place hardly ever. So the next looks go there.
 */
struct rift_s_room_hint
{
	struct xrt_pose world_from_slam;
	uint64_t generation; //!< Session of head tracking.
	uint32_t tries;      //!< Left, 0 without a hint.
	//! The picture that the look at the whole map was at, in head tracking's own frame.
	struct xrt_pose first_pose;
	int64_t first_ns;
};

static inline bool
rift_s_room_hint_wanted(const struct rift_s_room_hint *h, uint64_t generation)
{
	return h->tries > 0 && h->generation == generation;
}

//! A place to look at, from the whole map and a picture taken at @p ts_ns with the head at @p head_in_slam.
static inline void
rift_s_room_hint_set(struct rift_s_room_hint *h,
                     const struct xrt_pose *world_from_slam,
                     uint64_t generation,
                     const struct xrt_pose *head_in_slam,
                     int64_t ts_ns)
{
	h->world_from_slam = *world_from_slam;
	h->generation = generation;
	h->tries = RIFT_S_ROOM_HINT_TRIES;
	h->first_pose = *head_in_slam;
	h->first_ns = ts_ns;
}

//! A quick look found the room there, and says better where.
static inline void
rift_s_room_hint_seen(struct rift_s_room_hint *h, const struct xrt_pose *world_from_slam)
{
	h->world_from_slam = *world_from_slam;
	h->tries = RIFT_S_ROOM_HINT_TRIES;
}

/*!
 * What fooled the look at the whole map fools the quick looks at nearly the same picture as well. So they don't settle
 * a place before one of another picture has agreed.
 */
static inline bool
rift_s_room_hint_is_new_picture(const struct rift_s_room_hint *h, const struct xrt_pose *head_in_slam, int64_t ts_ns)
{
	float m, rad;
	const struct xrt_vec3 head = XRT_VEC3_ZERO;
	rift_s_room_vote_apart(&h->first_pose, head_in_slam, &head, &m, &rad);
	return ts_ns - h->first_ns >= RIFT_S_ROOM_HINT_LATER_NS || m >= RIFT_S_ROOM_HINT_MOVED_M ||
	       rad >= RIFT_S_ROOM_HINT_TURNED_RAD;
}

static inline void
rift_s_room_hint_missed(struct rift_s_room_hint *h)
{
	if (h->tries > 0)
		h->tries--;
}
