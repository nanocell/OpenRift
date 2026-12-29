// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Values that can be tried out while the driver runs.
 * @ingroup aux_util
 */

#include "u_tune.h"

#include "os/os_file.h"
#include "os/os_threading.h"
#include "util/u_logging.h"
#include "util/u_time.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define POLL_NS (500 * (int64_t)U_TIME_1MS_IN_NS)

struct value
{
	const char *name;
	float normal;
	float lowest;
	float highest;
	float step;
	bool restart;
	const char *label;
};

// The motion sensor's place is what the factory says, 0 0 0: a guided recording with much movement confirms it to 4 mm.
// A short one seemed to say -5 20 -25, but there a tracked path that is about 15 % too long explains it as well.
static struct value values[U_TUNE_COUNT] = {
    [U_TUNE_IGNORE_MISFITS] = {"ignore_misfits", 1, 0, 1, 1, true, "Ignore points that don't fit"},
    [U_TUNE_IGNORE_SCREENS] = {"ignore_screens", 1, 0, 1, 1, false, "Ignore moving screens"},
    [U_TUNE_LEARN_ROOM] = {"learn_room", 1, 0, 1, 1, false, "Learn the room in other light"},
    [U_TUNE_GYRO_LEARNED] = {"gyro_learned", 0, 0, 1, 1, false, "Corrected gyroscope"},
    [U_TUNE_DISPLAY_OFF] = {"display_off", 1, 0, 1, 1, false, "Display off when taken off"},
    [U_TUNE_EXACT_LENS] = {"exact_lens", 1, 0, 1, 1, true, "Exact camera lenses"},
    [U_TUNE_SENSOR_SHIFT] = {"sensor_shift", 0, 0, 1, 1, true, "Motion sensor 3 cm shift"},
    [U_TUNE_PICTURE_TIME_MS] = {"picture_time_ms", 0, -20, 20, 1, true, "Picture time (ms)"},
    [U_TUNE_SENSOR_Z_MM] = {"sensor_z_mm", 0, -60, 60, 5, true, "Motion sensor Z (mm)"},
    [U_TUNE_SENSOR_Y_MM] = {"sensor_y_mm", 0, -60, 60, 5, true, "Motion sensor Y (mm)"},
    [U_TUNE_EYES_FORWARD_MM] = {"eyes_forward_mm", 0, -60, 60, 5, false, "Eyes further forward (mm)"},
    [U_TUNE_HEAD_FILTER] = {"head_filter", 0, 0, 1, 1, false, "Head smoothing"},
    [U_TUNE_HEAD_FILTER_STRENGTH] = {"head_filter_strength", 5, 1, 10, 1, false, "Head smoothing strength"},
    [U_TUNE_PREDICTION_MS] = {"prediction_ms", 0, -30, 30, 2, false, "Look further ahead (ms)"},
    [U_TUNE_IPD_MM] = {"ipd_mm", 63.5f, 55, 73, 0.5f, false, "Eye distance (mm)"},
    [U_TUNE_KEYFRAMES] = {"keyframes", 0, 0, 15, 1, true, "Pictures remembered (0: usual)"},
    [U_TUNE_KEYFRAME_GAP] = {"keyframe_gap", 0, 0, 30, 1, true, "Pictures between them (0: usual)"},
    [U_TUNE_FOREARM_MASKS] = {"forearm_masks", 0, 0, 2, 1, false, "Ignore forearms (2: in turns)"},
    [U_TUNE_BLEND_MS] = {"blend_ms", 50, 10, 300, 10, false, "Fade time (ms)"},
    [U_TUNE_EYES_UP_MM] = {"eyes_up_mm", 0, -40, 40, 5, false, "Eyes further up (mm)"},
    [U_TUNE_SENSOR_X_MM] = {"sensor_x_mm", 0, -60, 60, 5, true, "Motion sensor X (mm)"},
    [U_TUNE_BLEND] = {"blend", 1, 0, 1, 1, false, "Fade corrections in"},
    [U_TUNE_CONTROLLERS_CALM] = {"controllers_calm", 1, 0, 1, 1, false, "Calm controllers"},
    [U_TUNE_ALL_SAMPLES] = {"all_samples", 1, 0, 1, 1, false, "Use every motion sample"},
    [U_TUNE_STEADY_CLOCK] = {"steady_clock", 1, 0, 1, 1, false, "Steady headset clock"},
    [U_TUNE_HEADSET_LOG] = {"headset_log", 0, 0, 1, 1, false, "Debug: the headset's USB log"},
};

//! Bits of a float each, used where @ref changed is not zero.
static xrt_atomic_s32_t current[U_TUNE_COUNT];
static xrt_atomic_s32_t changed[U_TUNE_COUNT];
static xrt_atomic_s32_t generation;
static xrt_atomic_s32_t restart_generation;
//! What head tracking says about the restart @ref reported_for.
static xrt_atomic_s32_t reported;
static xrt_atomic_s32_t reported_for;

enum state
{
	STATE_RESTARTING,
	STATE_READY,
	STATE_FAILED,
};

//! A set of values, those that are not normal.
struct set
{
	bool has[U_TUNE_COUNT];
	float value[U_TUNE_COUNT];
};

// From here on only for the thread that polls.
static int64_t next_poll_ns;
static enum state state = STATE_READY;
//! Head tracking did not settle with the wanted values and is starting with the last good ones.
static bool going_back;
static const char *reason;
//! The number of the wish that is answered, 0 for none.
static uint32_t request;
//! The last ones that head tracking settled with.
static struct set good;

static int32_t
to_bits(float f)
{
	int32_t i;
	memcpy(&i, &f, sizeof(i));
	return i;
}

static float
from_bits(int32_t i)
{
	float f;
	memcpy(&f, &i, sizeof(f));
	return f;
}

static void
path_of(const char *dir, const char *name, char *out, size_t size)
{
	if (dir != NULL) {
		snprintf(out, size, "%s/%s", dir, name);
		return;
	}
#ifdef XRT_OS_WINDOWS
	const char *local = getenv("LOCALAPPDATA");
	snprintf(out, size, "%s/monado/%s", local != NULL ? local : ".", name);
#else
	const char *home = getenv("HOME");
	snprintf(out, size, "%s/%s", home != NULL ? home : ".", name);
#endif
}

float
u_tune_get(enum u_tune_id id)
{
	return xrt_atomic_s32_load(&changed[id]) != 0 ? from_bits(xrt_atomic_s32_load(&current[id])) : values[id].normal;
}

const char *
u_tune_name(enum u_tune_id id)
{
	return values[id].name;
}

uint32_t
u_tune_generation(void)
{
	return (uint32_t)xrt_atomic_s32_load(&generation);
}

uint32_t
u_tune_restart_generation(void)
{
	return (uint32_t)xrt_atomic_s32_load(&restart_generation);
}

void
u_tune_set_normal(enum u_tune_id id, float value)
{
	values[id].normal = value;
}

/*!
 * Read lines `name=value` whose names begin with @p prefix.
 *
 * @param[out] out_state What a line `state=` says, or an empty string
 * @return the number in the line `apply=`, or 0 without a file or such a line
 */
static uint32_t
read_file(const char *dir, const char *name, const char *prefix, struct set *out, char out_state[16])
{
	*out = (struct set){0};
	out_state[0] = '\0';
	char path[512];
	path_of(dir, name, path, sizeof(path));
	FILE *file = fopen(path, "r");
	if (file == NULL) {
		return 0;
	}
	uint32_t apply = 0;
	char line[256];
	while (fgets(line, sizeof(line), file) != NULL) {
		char *equals = strchr(line, '=');
		if (equals == NULL) {
			continue;
		}
		*equals = '\0';
		const char *text = equals + 1;
		if (strcmp(line, "apply") == 0) {
			apply = (uint32_t)strtoul(text, NULL, 10);
			continue;
		}
		if (strcmp(line, "state") == 0) {
			snprintf(out_state, 16, "%.*s", (int)strcspn(text, "\r\n"), text);
			continue;
		}
		if (strncmp(line, prefix, strlen(prefix)) != 0) {
			continue;
		}
		char *end = NULL;
		float value = strtof(text, &end);
		for (int i = 0; i < U_TUNE_COUNT; i++) {
			if (strcmp(line + strlen(prefix), values[i].name) == 0 && end != text && isfinite(value)) {
				out->value[i] = fminf(fmaxf(value, values[i].lowest), values[i].highest);
				out->has[i] = true;
			}
		}
	}
	fclose(file);
	return apply;
}

static bool
replace_file(const char *dir, const char *name, bool (*write)(FILE *file))
{
	char path[512], temporary[520];
	path_of(dir, name, path, sizeof(path));
	snprintf(temporary, sizeof(temporary), "%s.new", path);
	FILE *file = fopen(temporary, "w");
	if (file == NULL) {
		return false;
	}
	bool ok = write(file);
	ok &= fclose(file) == 0;
	return ok && os_file_replace(temporary, path);
}

static bool
write_status(FILE *file)
{
	static const char *const names[] = {
	    [STATE_RESTARTING] = "restarting",
	    [STATE_READY] = "ready",
	    [STATE_FAILED] = "failed",
	};
	bool ok = fprintf(file, "apply=%u\nstate=%s\n", request, names[state]) > 0;
	if (state == STATE_FAILED && reason != NULL) {
		ok &= fprintf(file, "reason=%s\n", reason) > 0;
	}
	for (int i = 0; i < U_TUNE_COUNT; i++) {
		ok &= fprintf(file, "use.%s=%g\n", values[i].name, u_tune_get((enum u_tune_id)i)) > 0;
	}
	// For the next start, if this one ends before head tracking has settled.
	for (int i = 0; i < U_TUNE_COUNT; i++) {
		if (good.has[i]) {
			ok &= fprintf(file, "good.%s=%g\n", values[i].name, good.value[i]) > 0;
		}
	}
	return ok;
}

static bool
write_good_values(FILE *file)
{
	bool ok = fprintf(file, "apply=%u\n", request) > 0;
	for (int i = 0; i < U_TUNE_COUNT; i++) {
		if (good.has[i]) {
			ok &= fprintf(file, "%s=%g\n", values[i].name, good.value[i]) > 0;
		}
	}
	return ok;
}

static void
set_state(const char *dir, enum state now)
{
	state = now;
	static const char *const words[] = {
	    [STATE_RESTARTING] = "head tracking starts again",
	    [STATE_READY] = "ready",
	    [STATE_FAILED] = "failed, the last good values are back",
	};
	U_LOG_IFL_I(U_LOGGING_INFO, "Tuning: wish %u: %s", request, words[now]);
	if (!replace_file(dir, "rift-s-tune-status.txt", write_status)) {
		U_LOG_W("Tuning: the status could not be written");
	}
}

//! Use these values. Returns whether head tracking has to start again for them.
static bool
use(const struct set *set)
{
	bool any = false, restart = false;
	for (int i = 0; i < U_TUNE_COUNT; i++) {
		float before = u_tune_get((enum u_tune_id)i);
		if (set->has[i]) {
			xrt_atomic_s32_store(&current[i], to_bits(set->value[i]));
		}
		xrt_atomic_s32_store(&changed[i], set->has[i]);
		float after = u_tune_get((enum u_tune_id)i);
		if (before == after) {
			continue;
		}
		any = true;
		restart |= values[i].restart;
		// Always, because the default level of the log is warning.
		U_LOG_IFL_I(U_LOGGING_INFO, "Tuning: %s %g -> %g (normal %g)", values[i].name, before, after,
		            values[i].normal);
	}
	if (any) {
		xrt_atomic_s32_inc_return(&generation);
	}
	return restart;
}

void
u_tune_load(const char *dir)
{
	struct set wanted, last_good;
	char word[16], ignored[16];
	bool went_wrong = false;
	request = read_file(dir, "rift-s-tune.conf", "", &wanted, ignored);
	if (request == 0) {
		// Without a number it is from before there was one, and nobody pressed Apply for these values.
		wanted = (struct set){0};
	} else if (read_file(dir, "rift-s-tune-status.txt", "good.", &last_good, word) == request &&
	           strcmp(word, "ready") != 0) {
		// The last run ended before head tracking had settled with them.
		wanted = last_good;
		went_wrong = true;
	}
	use(&wanted);
	good = wanted;
	going_back = false;
	if (went_wrong && !replace_file(dir, "rift-s-tune.conf", write_good_values)) {
		U_LOG_W("Tuning: the last good values could not be written");
	}
	set_state(dir, STATE_READY);
	next_poll_ns = 0;
}

void
u_tune_report(uint32_t restart, enum u_tune_outcome outcome)
{
	xrt_atomic_s32_store(&reported, (int32_t)outcome);
	xrt_atomic_s32_store(&reported_for, (int32_t)restart);
}

static void
start_again(const char *dir)
{
	set_state(dir, STATE_RESTARTING);
	xrt_atomic_s32_inc_return(&restart_generation);
}

//! Head tracking has started again and either settled or not.
static void
finish(const char *dir, bool settled)
{
	if (settled && !going_back) {
		for (int i = 0; i < U_TUNE_COUNT; i++) {
			good.has[i] = xrt_atomic_s32_load(&changed[i]) != 0;
			good.value[i] = from_bits(xrt_atomic_s32_load(&current[i]));
		}
		set_state(dir, STATE_READY);
		return;
	}
	if (!going_back) {
		going_back = true;
		reason = "Head tracking did not find your room with these values, so the last good ones are back.";
		use(&good);
		if (!replace_file(dir, "rift-s-tune.conf", write_good_values)) {
			U_LOG_W("Tuning: the last good values could not be written");
		}
		start_again(dir);
		return;
	}
	if (!settled) {
		reason = "Head tracking did not find your room, not with the last good values either.";
	}
	going_back = false;
	set_state(dir, STATE_FAILED);
}

void
u_tune_poll(const char *dir, int64_t now_ns)
{
	if (now_ns < next_poll_ns) {
		return;
	}
	next_poll_ns = now_ns + POLL_NS;

	if (state == STATE_RESTARTING) {
		if (xrt_atomic_s32_load(&reported_for) == xrt_atomic_s32_load(&restart_generation)) {
			const enum u_tune_outcome outcome = (enum u_tune_outcome)xrt_atomic_s32_load(&reported);
			if (outcome == U_TUNE_INTERRUPTED && !going_back) {
				set_state(dir, STATE_READY); // The good ones stay those that head tracking did settle with.
			} else {
				finish(dir, outcome == U_TUNE_SETTLED);
			}
		}
		// One wish after the other. The next one stays in the file meanwhile.
		return;
	}

	struct set wanted;
	char ignored[16];
	uint32_t number = read_file(dir, "rift-s-tune.conf", "", &wanted, ignored);
	if (number == 0 || number == request) {
		return; // Nothing new, or it is being replaced at this moment.
	}
	request = number;
	if (use(&wanted)) {
		start_again(dir);
	} else {
		good = wanted;
		set_state(dir, STATE_READY);
	}
}

static bool
write_list(FILE *file)
{
	bool ok = true;
	for (int i = 0; i < U_TUNE_COUNT; i++) {
		const struct value *v = &values[i];
		ok &= fprintf(file, "%s\t%g\t%g\t%g\t%g\t%d\t%s\n", v->name, v->normal, v->lowest, v->highest, v->step,
		              v->restart, v->label) > 0;
	}
	return ok;
}

bool
u_tune_write_list(const char *dir)
{
	// What is normal may have changed since the start.
	return replace_file(dir, "rift-s-tune-list.txt", write_list) &&
	       replace_file(dir, "rift-s-tune-status.txt", write_status);
}
