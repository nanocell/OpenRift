// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Records the cameras and motion sensor for three minutes when the user asks for it in the OpenRift menu.
 * @ingroup drv_rift_s
 */
#include "xrt/xrt_config_build.h"

#include "rift_s_recording.h"

#include "rift_s.h"
#include "rift_s_tracker.h"

#include "tracking/t_constellation_tracking.h"
#include "tracking/t_tracking.h"

#include "os/os_file.h"
#include "os/os_threading.h"
#include "util/u_tune.h"

#include <inttypes.h>
#include <stdio.h>
#include <time.h>

#if defined(XRT_OS_WINDOWS) && defined(XRT_FEATURE_SLAM)

//! Also when the menu's program would want more.
#define MAX_NS (240LL * U_TIME_1S_IN_NS)

static struct rift_s_recording_share *
share(void)
{
	// Only the camera thread and the end of the driver come here, never at the same time.
	static struct rift_s_recording_share *s = NULL;
	if (s == NULL) {
		s = rift_s_recording_share_open(NULL);
	}
	return s;
}

static void
put_calibration(struct rift_s_tracker *t)
{
	const struct rift_s_hmd_config *config = t->hmd_config;
	const struct rift_s_imu_config_info_t *info = &config->imu_config_info;
	const struct rift_s_imu_calibration *c = &config->imu_calibration;
	const float scales[4] = {(float)(MATH_GRAVITY_M_S2 / info->accel_scale), (float)(1.0 / info->gyro_scale),
	                         (float)info->temperature_scale, (float)info->temperature_offset};
	uint8_t bytes[256];
	size_t used = 0;
	RIFT_S_RECORDING_PUT(bytes, used, scales);
	RIFT_S_RECORDING_PUT(bytes, used, c->accel.offset_at_0C);
	RIFT_S_RECORDING_PUT(bytes, used, c->accel.temp_coeff);
	RIFT_S_RECORDING_PUT(bytes, used, c->accel.rectification);
	RIFT_S_RECORDING_PUT(bytes, used, c->gyro.offset);
	RIFT_S_RECORDING_PUT(bytes, used, c->gyro.rectification);
	rift_s_recording_add(t, 'Q', bytes, used);
}

static void
put_tuning(struct rift_s_tracker *t, int64_t time)
{
	uint8_t bytes[1024];
	size_t used = 0;
	t->recording_tuning = u_tune_generation(); // First: a change from here on is recorded again.
	RIFT_S_RECORDING_PUT(bytes, used, time);
	for (int i = 0; i < U_TUNE_COUNT; i++) {
		const enum u_tune_id id = (enum u_tune_id)i;
		const int length =
		    snprintf((char *)bytes + used, sizeof(bytes) - used, "%s=%g\n", u_tune_name(id), u_tune_get(id));
		if (length < 0 || (size_t)length >= sizeof(bytes) - used) {
			break;
		}
		used += (size_t)length;
	}
	rift_s_recording_add(t, 'T', bytes, used);
}

static enum rift_s_recording_state
start(struct rift_s_tracker *t, struct rift_s_recording_share *s)
{
	const uint64_t max_bytes = s->guided != 0 ? RIFT_S_RECORDING_GUIDED_BYTES : RIFT_S_RECORDING_FREE_BYTES;
	char root[512], folder[700], path[800];
	if (!os_file_config_home(root, sizeof(root))) {
		return RIFT_S_RECORDING_FAILED;
	}
	snprintf(folder, sizeof(folder), "%s/monado", root);
	os_file_make_dir(folder);
	ULARGE_INTEGER available = {0};
	const bool known = GetDiskFreeSpaceExA(folder, &available, NULL, NULL);
	s->free_megabytes = (uint32_t)(available.QuadPart / (1024 * 1024));
	if (known && available.QuadPart < max_bytes + RIFT_S_RECORDING_SPARE_BYTES) {
		RIFT_S_WARN("Not enough space on the disk for a recording: %" PRIu64 " bytes free, needs %" PRIu64,
		            (uint64_t)available.QuadPart, (uint64_t)(max_bytes + RIFT_S_RECORDING_SPARE_BYTES));
		return RIFT_S_RECORDING_DISK_FULL;
	}
	time_t now = time(NULL);
	char date[32] = "recording";
	struct tm parts;
	if (localtime_s(&parts, &now) == 0) {
		strftime(date, sizeof(date), "%Y%m%d-%H%M%S", &parts);
	}
	snprintf(folder, sizeof(folder), "%s/monado/recordings", root);
	os_file_make_dir(folder);
	snprintf(folder, sizeof(folder), "%s/monado/recordings/%s", root, date);
	os_file_make_dir(folder);
	snprintf(path, sizeof(path), "%s/head-tracking.bin", folder);
	if (!t_slam_recording_start(t->tracking.slam, path, max_bytes)) {
		RIFT_S_WARN("Unable to write the recording %s", path);
		return RIFT_S_RECORDING_FAILED;
	}
	snprintf(path, sizeof(path), "%s/light-points.bin", folder);
	if (t->controller_tracker == NULL || !t_constellation_tracker_record(t->controller_tracker, path)) {
		RIFT_S_WARN("The recording has no light points of the controllers");
	}
	RIFT_S_INFO("Recording the cameras into %s", folder);
	return RIFT_S_RECORDING_ON;
}

static void
tell_menu(struct rift_s_tracker *t, struct rift_s_recording_share *s)
{
	struct t_slam_recording r;
	if (!t_slam_recording_get(t->tracking.slam, &r)) {
		return;
	}
	s->pictures = (uint32_t)r.pictures;
	s->lost_pictures = (uint32_t)r.lost_pictures;
	s->megabytes = (uint32_t)(r.bytes / 1000000);
}

static void
stop(struct rift_s_tracker *t, struct rift_s_recording_share *s)
{
	struct t_slam_recording r = {0};
	t_slam_recording_get(t->tracking.slam, &r);
	tell_menu(t, s);
	os_mutex_lock(&t->mutex);
	t->recording = false;
	os_mutex_unlock(&t->mutex);
	t_slam_recording_stop(t->tracking.slam);
	if (t->controller_tracker != NULL) {
		t_constellation_tracker_record(t->controller_tracker, NULL);
	}
	RIFT_S_INFO("Recorded %" PRIu64 " pictures of all cameras in %.1f s, %.1f GB; left out %" PRIu64 "%s", r.pictures,
	            (os_monotonic_get_ns() - t->recording_since_ns) / 1e9, r.bytes / 1e9, r.lost_pictures,
	            r.ended ? "; it ended early at the size limit or because of the disk" : "");
}

void
rift_s_recording_update(struct rift_s_tracker *t)
{
	if (!t->tracking.slam_enabled) {
		return;
	}
	struct rift_s_recording_share *s = share();
	if (s == NULL) {
		return;
	}
	const uint32_t run = s->run;
	const bool wanted = rift_s_recording_wanted(s, rift_s_recording_now_ms());
	const timepoint_ns now_ns = os_monotonic_get_ns();
	if (!t->recording) {
		if (!wanted || run == t->recording_run) {
			return;
		}
		t->recording_run = run;
		t->recording_step = 0;
		s->pictures = s->lost_pictures = s->megabytes = 0;
		const enum rift_s_recording_state state = start(t, s);
		s->state = state;
		s->about_run = run;
		if (state != RIFT_S_RECORDING_ON) {
			return;
		}
		t->recording_since_ns = now_ns;
		os_mutex_lock(&t->mutex);
		t->recording = true;
		os_mutex_unlock(&t->mutex);
		put_calibration(t);
		put_tuning(t, now_ns);
	}
	struct t_slam_recording r = {0};
	const bool going_on = t_slam_recording_get(t->tracking.slam, &r) && !r.ended;
	if (!wanted || run != t->recording_run || !going_on || now_ns - t->recording_since_ns > MAX_NS) {
		stop(t, s);
		s->state = wanted && !going_on ? RIFT_S_RECORDING_FAILED : RIFT_S_RECORDING_IDLE;
		return;
	}
	if (t->recording_tuning != u_tune_generation()) {
		put_tuning(t, now_ns);
	}
	const uint8_t step = (uint8_t)s->step;
	if (step != t->recording_step) {
		t->recording_step = step;
		uint8_t bytes[16];
		size_t used = 0;
		int64_t time = now_ns;
		RIFT_S_RECORDING_PUT(bytes, used, time);
		RIFT_S_RECORDING_PUT(bytes, used, step);
		rift_s_recording_add(t, 'S', bytes, used);
		RIFT_S_INFO("Recording step %u", step);
	}
	tell_menu(t, s);
}

void
rift_s_recording_finish(struct rift_s_tracker *t)
{
	struct rift_s_recording_share *s = share();
	if (t->recording && s != NULL) {
		stop(t, s);
		s->state = RIFT_S_RECORDING_IDLE;
	}
}

void
rift_s_recording_add(struct rift_s_tracker *t, char type, const void *contents, size_t size)
{
	if (t->recording) {
		t_slam_recording_add(t->tracking.slam, type, contents, size);
	}
}

#else

void
rift_s_recording_update(struct rift_s_tracker *t)
{
	(void)t;
}

void
rift_s_recording_finish(struct rift_s_tracker *t)
{
	(void)t;
}

void
rift_s_recording_add(struct rift_s_tracker *t, char type, const void *contents, size_t size)
{
	(void)t;
	(void)type;
	(void)contents;
	(void)size;
}

#endif
