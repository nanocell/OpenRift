// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Values that can be tried out while the driver runs.
 * @ingroup aux_util
 *
 * The driver writes what there is to `rift-s-tune-list.txt` at its start, one value a line, separated by tabs: name,
 * normal value, lowest, highest, step, restart (1: head tracking starts again by itself), label.
 *
 * A menu writes `rift-s-tune.conf` when the user presses Apply, all at once: a line `apply=<number>`, one higher each
 * time, and lines `name=value`. A value that isn't in there, or not a number, is normal. Without a new number nothing
 * changes.
 *
 * The driver answers in `rift-s-tune-status.txt`: `apply=<number>` of the wish that it answers, 0 for none,
 * `state=restarting`, `ready` or `failed`, with `failed` a line `reason=<sentence>`, and a line `use.<name>=<value>` for
 * every value, those in use now. `restarting` lasts until head tracking knows its place in the room again. If it doesn't
 * find it in time, it starts once more with the last good values, which are written to `rift-s-tune.conf` as well, and
 * then the state is `failed`. Lines `good.<name>=<value>` are for the driver's next start.
 */

#pragma once

#include "xrt/xrt_compiler.h"

#ifdef __cplusplus
extern "C" {
#endif

//! In the order in which they are listed: what is most likely to help comes first.
enum u_tune_id
{
	U_TUNE_IGNORE_MISFITS, //!< Head tracking leaves out points that move by themselves, such as on an arm.
	U_TUNE_IGNORE_SCREENS, //!< Head tracking doesn't follow points on a screen that shows a moving picture.
	U_TUNE_LEARN_ROOM, //!< The room is learned in other light while playing.
	U_TUNE_GYRO_LEARNED, //!< Otherwise the gyroscope's values are used as the factory calibrated them.
	U_TUNE_DISPLAY_OFF, //!< The display is off while nobody wears the headset.
	U_TUNE_EXACT_LENS,
	U_TUNE_SENSOR_SHIFT, //!< Moves the motion sensor by -5 20 -25 mm, on top of the three below.
	U_TUNE_PICTURE_TIME_MS,
	U_TUNE_SENSOR_Z_MM,
	U_TUNE_SENSOR_Y_MM,
	U_TUNE_EYES_FORWARD_MM,
	U_TUNE_HEAD_FILTER,
	U_TUNE_HEAD_FILTER_STRENGTH,
	U_TUNE_PREDICTION_MS,
	U_TUNE_IPD_MM,
	U_TUNE_KEYFRAMES,
	U_TUNE_KEYFRAME_GAP,
	U_TUNE_FOREARM_MASKS,
	U_TUNE_BLEND_MS,
	U_TUNE_EYES_UP_MM,
	U_TUNE_SENSOR_X_MM,
	U_TUNE_BLEND,
	U_TUNE_CONTROLLERS_CALM,
	U_TUNE_ALL_SAMPLES,
	U_TUNE_STEADY_CLOCK,
	U_TUNE_HEADSET_LOG, //!< The headset's own log is copied into the driver's.
	U_TUNE_COUNT,
};

//! The value to use now. Safe from every thread.
float
u_tune_get(enum u_tune_id id);

static inline bool
u_tune_on(enum u_tune_id id)
{
	return u_tune_get(id) >= 0.5f;
}

//! As in the files.
const char *
u_tune_name(enum u_tune_id id);

//! Counts up whenever a value changed.
uint32_t
u_tune_generation(void);

//! Counts up when head tracking must start again for new values. It answers with @ref u_tune_report.
uint32_t
u_tune_restart_generation(void);

enum u_tune_outcome
{
	U_TUNE_SETTLED,
	U_TUNE_NOT_SETTLED,
	U_TUNE_INTERRUPTED, //!< The headset left meanwhile, which says nothing about the values. They stay.
};

//! Head tracking has started again for this @ref u_tune_restart_generation, and this came of it. From any thread.
void
u_tune_report(uint32_t restart, enum u_tune_outcome outcome);

//! Set what is normal, for a value that is found out at the start, such as from an option.
void
u_tune_set_normal(enum u_tune_id id, float value);

/*!
 * Use the values from the last time, if head tracking settled with them. Call it at the start, before anything asks for
 * a value, and before @ref u_tune_poll.
 *
 * @param dir Where the files are, or NULL for the usual place
 */
void
u_tune_load(const char *dir);

/*!
 * Look for a new wish if half a second has passed. Call it often, from one thread.
 *
 * @param dir Where the files are, or NULL for the usual place
 */
void
u_tune_poll(const char *dir, int64_t now_ns);

//! Write the list of what there is. Call it after the last @ref u_tune_set_normal.
bool
u_tune_write_list(const char *dir);

#ifdef __cplusplus
}
#endif
