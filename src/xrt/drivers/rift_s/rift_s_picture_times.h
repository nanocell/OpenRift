// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  How long head tracking takes for each camera picture, and how many it leaves out.
 * @ingroup drv_rift_s
 */
#pragma once

#include "util/u_time.h"

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIFT_S_PICTURES_WAITING 16
#define RIFT_S_PICTURE_TIME_BINS 200

struct rift_s_picture_times
{
	//! Given to head tracking and without a pose so far, oldest first.
	struct
	{
		timepoint_ns picture_ns, given_ns;
	} waiting[RIFT_S_PICTURES_WAITING];
	uint32_t waiting_count;

	//! Pictures with a pose, by the time from giving the picture to the pose in ms. The last one is for all longer times.
	uint32_t bins[RIFT_S_PICTURE_TIME_BINS];
	uint32_t count;
	//! Pictures that head tracking dropped for a newer one.
	uint32_t left_out;
	double max_ms;
};

//! Starts a new count. Pictures that wait for their pose stay.
static inline void
rift_s_picture_times_reset(struct rift_s_picture_times *p)
{
	memset(p->bins, 0, sizeof(p->bins));
	p->count = p->left_out = 0;
	p->max_ms = 0;
}

static inline void
rift_s_picture_times_remove_oldest(struct rift_s_picture_times *p, uint32_t n)
{
	p->waiting_count -= n;
	memmove(&p->waiting[0], &p->waiting[n], p->waiting_count * sizeof(p->waiting[0]));
}

//! Head tracking gets this picture now.
static inline void
rift_s_picture_times_given(struct rift_s_picture_times *p, timepoint_ns picture_ns, timepoint_ns now_ns)
{
	if (p->waiting_count == RIFT_S_PICTURES_WAITING) {
		rift_s_picture_times_remove_oldest(p, 1);
		p->left_out++;
	}
	p->waiting[p->waiting_count].picture_ns = picture_ns;
	p->waiting[p->waiting_count].given_ns = now_ns;
	p->waiting_count++;
}

//! The pose for this picture has arrived. There won't be any for the older ones that still wait.
static inline void
rift_s_picture_times_arrived(struct rift_s_picture_times *p, timepoint_ns picture_ns, timepoint_ns now_ns)
{
	uint32_t done = 0;
	for (; done < p->waiting_count && p->waiting[done].picture_ns <= picture_ns; done++) {
		if (p->waiting[done].picture_ns != picture_ns) {
			p->left_out++;
			continue;
		}
		double ms = (double)(now_ns - p->waiting[done].given_ns) / U_TIME_1MS_IN_NS;
		ms = ms < 0 ? 0 : ms;
		p->bins[ms < RIFT_S_PICTURE_TIME_BINS - 1 ? (uint32_t)ms : RIFT_S_PICTURE_TIME_BINS - 1]++;
		p->count++;
		p->max_ms = ms > p->max_ms ? ms : p->max_ms;
	}
	rift_s_picture_times_remove_oldest(p, done);
}

//! At most this many ms for the @p part of the pictures, such as 0.95. 0 without pictures.
static inline double
rift_s_picture_times_ms(const struct rift_s_picture_times *p, double part)
{
	uint32_t seen = 0;
	for (uint32_t i = 0; p->count > 0 && i < RIFT_S_PICTURE_TIME_BINS - 1; i++) {
		seen += p->bins[i];
		if (seen >= part * p->count)
			return i + 1 < p->max_ms ? i + 1 : p->max_ms;
	}
	return p->max_ms;
}

#ifdef __cplusplus
}
#endif
