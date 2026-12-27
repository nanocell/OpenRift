// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What happened in the last seconds, written to the log when the headset drops off USB.
 * @ingroup drv_rift_s
 */
#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RIFT_S_LAST_STEP_NS 100000000LL
#define RIFT_S_LAST_PER_LINE 10
#define RIFT_S_LAST_COUNT (12 * RIFT_S_LAST_PER_LINE)

//! A tenth of a second.
struct rift_s_last_step
{
	int64_t index; //!< Time in steps, 0 for one that was never used.
	uint32_t samples;
	float turn_dps;             //!< Fastest.
	float accel_min, accel_max; //!< In g: 1 is lying still.
	uint32_t pictures;
	uint32_t commands;
};

//! Used by the USB thread only.
struct rift_s_last_seconds
{
	struct rift_s_last_step steps[RIFT_S_LAST_COUNT];
	uint32_t pictures_seen;
};

static inline struct rift_s_last_step *
rift_s_last_at(struct rift_s_last_seconds *l, int64_t now_ns)
{
	const int64_t index = now_ns / RIFT_S_LAST_STEP_NS;
	struct rift_s_last_step *s = &l->steps[index % RIFT_S_LAST_COUNT];
	if (s->index != index) {
		memset(s, 0, sizeof(*s));
		s->index = index;
	}
	return s;
}

static inline void
rift_s_last_motion(struct rift_s_last_seconds *l, int64_t now_ns, float turn_dps, float accel_g)
{
	struct rift_s_last_step *s = rift_s_last_at(l, now_ns);
	s->turn_dps = fmaxf(s->turn_dps, turn_dps);
	s->accel_min = s->samples == 0 ? accel_g : fminf(s->accel_min, accel_g);
	s->accel_max = fmaxf(s->accel_max, accel_g);
	s->samples++;
}

//! @param total Counted since the cameras started.
static inline void
rift_s_last_pictures(struct rift_s_last_seconds *l, int64_t now_ns, uint32_t total)
{
	if (total == l->pictures_seen)
		return;
	// A smaller number: the cameras have started again.
	rift_s_last_at(l, now_ns)->pictures += total > l->pictures_seen ? total - l->pictures_seen : total;
	l->pictures_seen = total;
}

static inline void
rift_s_last_command(struct rift_s_last_seconds *l, int64_t now_ns)
{
	rift_s_last_at(l, now_ns)->commands++;
}

/*!
 * One line of the log, for a second: `samples/turn/lowest-highest/pictures/commands` for each tenth, `-` where nothing
 * arrived. Line 0 is the oldest.
 *
 * @return false for a second in which nothing arrived at all
 */
static inline bool
rift_s_last_line(const struct rift_s_last_seconds *l, int64_t now_ns, int line, char *out, size_t size)
{
	const int64_t first = now_ns / RIFT_S_LAST_STEP_NS - RIFT_S_LAST_COUNT + 1 + line * RIFT_S_LAST_PER_LINE;
	bool any = false;
	size_t used = 0;
	out[0] = '\0';
	for (int64_t i = first; i < first + RIFT_S_LAST_PER_LINE && used < size; i++) {
		const struct rift_s_last_step *s = i > 0 ? &l->steps[i % RIFT_S_LAST_COUNT] : NULL;
		if (s == NULL || s->index != i) {
			used += (size_t)snprintf(out + used, size - used, " -");
			continue;
		}
		any = true;
		used += (size_t)snprintf(out + used, size - used, " %u/%.0f/%.2f-%.2f/%u/%u", s->samples,
		                         (double)s->turn_dps, (double)s->accel_min, (double)s->accel_max, s->pictures,
		                         s->commands);
	}
	return any;
}
