// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Records what the controller cameras saw as points, for replaying the search offline.
 * @ingroup constellation
 */
#include "recorder.h"

#include "camera_model.h"
#include "sample.h"

#include "os/os_threading.h"
#include "util/u_logging.h"
#include "util/u_misc.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Holds some seconds, for a disk that is busy.
#define WAITING_SIZE (512 * 1024)
#define WRITE_SIZE (32 * 1024)

/*
 * The callers track the controllers and may hold locks that the driver needs, so they never wait for the disk. They
 * only add to what waits, and a thread of its own writes it. When the disk is too slow, records are left out.
 */
struct constellation_recorder
{
	struct os_thread_helper writer; //!< Its lock guards everything but file, path and writing.
	FILE *file;
	char path[640];
	uint64_t accepted, max_bytes;
	uint8_t *waiting, *writing;
	size_t waiting_size;
	uint64_t left_out;
	bool ended; //!< At the size limit, or the disk refused.

	uint8_t buffer[32 * 1024];
	size_t used;
	bool overflow;

	//! The cameras and models, for a second file that starts later.
	uint8_t start[32 * 1024];
	size_t start_size;
	struct constellation_recorder *second;
};

static void *
write_waiting(void *ptr)
{
	struct constellation_recorder *r = (struct constellation_recorder *)ptr;
	os_thread_helper_lock(&r->writer);
	while (true) {
		const bool running = os_thread_helper_is_running_locked(&r->writer);
		if (running && r->waiting_size < WRITE_SIZE) {
			os_thread_helper_wait_locked(&r->writer);
			continue;
		}
		const size_t size = r->waiting_size;
		uint8_t *full = r->waiting;
		r->waiting = r->writing;
		r->writing = full;
		r->waiting_size = 0;
		os_thread_helper_unlock(&r->writer);

		const bool written = fwrite(full, 1, size, r->file) == size;

		os_thread_helper_lock(&r->writer);
		if (!written) {
			r->ended = true;
			r->waiting_size = 0;
		}
		if (!written || !running) {
			os_thread_helper_unlock(&r->writer);
			fclose(r->file);
			if (!written) {
				remove(r->path); // The disk is probably full, and others need the space more.
			}
			return NULL;
		}
	}
}

static void
put(struct constellation_recorder *r, const void *data, size_t size)
{
	if (size > sizeof(r->buffer) - r->used) {
		r->overflow = true;
		return;
	}
	memcpy(r->buffer + r->used, data, size);
	r->used += size;
}

static void
put_u8(struct constellation_recorder *r, unsigned value)
{
	uint8_t byte = value > UINT8_MAX ? UINT8_MAX : (uint8_t)value;
	put(r, &byte, 1);
}

static void
put_f32(struct constellation_recorder *r, double value)
{
	float f = (float)value;
	put(r, &f, sizeof(f));
}

static void
put_i32(struct constellation_recorder *r, int32_t value)
{
	put(r, &value, sizeof(value));
}

static void
put_time(struct constellation_recorder *r, uint64_t capture_ns)
{
	int64_t t = (int64_t)capture_ns;
	put(r, &t, sizeof(t));
}

static void
put_vec3(struct constellation_recorder *r, const struct xrt_vec3 *v)
{
	put_f32(r, v->x);
	put_f32(r, v->y);
	put_f32(r, v->z);
}

static void
put_pose(struct constellation_recorder *r, const struct xrt_pose *p)
{
	put_f32(r, p->orientation.x);
	put_f32(r, p->orientation.y);
	put_f32(r, p->orientation.z);
	put_f32(r, p->orientation.w);
	put_vec3(r, &p->position);
}

static bool
begin(struct constellation_recorder *r)
{
	if (r == NULL) {
		return false;
	}
	os_thread_helper_lock(&r->writer);
	if (r->ended && r->second == NULL) {
		os_thread_helper_unlock(&r->writer);
		return false;
	}
	r->used = 0;
	r->overflow = false;
	return true;
}

//! Adds a whole record to what waits. Called with the lock held.
static void
add_locked(struct constellation_recorder *r, char type, const uint8_t *contents, size_t contents_size)
{
	const uint32_t size = (uint32_t)contents_size;
	const size_t whole = 1 + sizeof(size) + size;
	if (r->ended) {
		return;
	}
	if (r->accepted + whole > r->max_bytes) {
		r->ended = true;
	} else if (whole > WAITING_SIZE - r->waiting_size) {
		r->left_out++;
	} else {
		uint8_t *to = r->waiting + r->waiting_size;
		to[0] = (uint8_t)type;
		memcpy(to + 1, &size, sizeof(size));
		memcpy(to + 1 + sizeof(size), contents, size);
		r->waiting_size += whole;
		r->accepted += whole;
		if (r->waiting_size >= WRITE_SIZE) {
			os_thread_helper_signal_locked(&r->writer);
		}
	}
}

static void
end(struct constellation_recorder *r, char type)
{
	const uint32_t size = (uint32_t)r->used;
	const size_t whole = 1 + sizeof(size) + size;
	if (r->overflow) {
		r->left_out++;
	} else {
		if ((type == 'C' || type == 'M') && whole <= sizeof(r->start) - r->start_size) {
			uint8_t *to = r->start + r->start_size;
			to[0] = (uint8_t)type;
			memcpy(to + 1, &size, sizeof(size));
			memcpy(to + 1 + sizeof(size), r->buffer, size);
			r->start_size += whole;
		}
		add_locked(r, type, r->buffer, r->used);
		if (r->second != NULL) {
			os_thread_helper_lock(&r->second->writer);
			add_locked(r->second, type, r->buffer, r->used);
			os_thread_helper_unlock(&r->second->writer);
		}
	}
	os_thread_helper_unlock(&r->writer);
}

static void
free_recorder(struct constellation_recorder *r)
{
	free(r->waiting);
	free(r->writing);
	free(r);
}

struct constellation_recorder *
constellation_recorder_open(const char *path, uint64_t max_bytes)
{
	struct constellation_recorder *r = U_TYPED_CALLOC(struct constellation_recorder);
	if (r == NULL) {
		return NULL;
	}
	r->max_bytes = max_bytes;
	r->waiting = (uint8_t *)malloc(WAITING_SIZE);
	r->writing = (uint8_t *)malloc(WAITING_SIZE);
	const int length = snprintf(r->path, sizeof(r->path), "%s", path);
	if (r->waiting == NULL || r->writing == NULL || length < 0 || (size_t)length >= sizeof(r->path) ||
	    os_thread_helper_init(&r->writer) != 0) {
		free_recorder(r);
		return NULL;
	}
	r->file = fopen(path, "wb");
	if (r->file != NULL) {
		setvbuf(r->file, NULL, _IONBF, 0); // What waits is a buffer already.
		if (os_thread_helper_start(&r->writer, write_waiting, r) == 0) {
			return r;
		}
		fclose(r->file);
	}
	os_thread_helper_destroy(&r->writer);
	free_recorder(r);
	return NULL;
}

void
constellation_recorder_close(struct constellation_recorder *r)
{
	if (r == NULL) {
		return;
	}
	constellation_recorder_second(r, NULL, 0);
	// Writes what still waits and closes the file.
	os_thread_helper_destroy(&r->writer);
	if (r->left_out > 0) {
		U_LOG_W("The disk was too slow for %" PRIu64 " records of the light points", r->left_out);
	}
	free_recorder(r);
}

bool
constellation_recorder_second(struct constellation_recorder *r, const char *path, uint64_t max_bytes)
{
	if (r == NULL) {
		return false;
	}
	struct constellation_recorder *next = path != NULL ? constellation_recorder_open(path, max_bytes) : NULL;
	os_thread_helper_lock(&r->writer);
	struct constellation_recorder *last = r->second;
	if (next != NULL) {
		// Nobody else knows it yet, but its writer runs.
		os_thread_helper_lock(&next->writer);
		memcpy(next->waiting, r->start, r->start_size);
		next->waiting_size = next->accepted = r->start_size;
		os_thread_helper_unlock(&next->writer);
	}
	r->second = next;
	os_thread_helper_unlock(&r->writer);
	constellation_recorder_close(last);
	return next != NULL;
}

void
constellation_recorder_camera(struct constellation_recorder *r, unsigned index, const struct camera_model *camera)
{
	if (!begin(r)) {
		return;
	}
	put_u8(r, index);
	put_i32(r, camera->width);
	put_i32(r, camera->height);
	put_i32(r, (int32_t)camera->calib.model);
	put_f32(r, camera->calib.fx);
	put_f32(r, camera->calib.fy);
	put_f32(r, camera->calib.cx);
	put_f32(r, camera->calib.cy);
	put_f32(r, camera->calib.fisheye.k1);
	put_f32(r, camera->calib.fisheye.k2);
	put_f32(r, camera->calib.fisheye.k3);
	put_f32(r, camera->calib.fisheye.k4);
	put_u8(r, camera->fisheye62_valid);
	for (unsigned i = 0; i < 6; i++) {
		put_f32(r, camera->fisheye62_radial[i]);
	}
	put_f32(r, camera->fisheye62_p1);
	put_f32(r, camera->fisheye62_p2);
	end(r, 'C');
}

void
constellation_recorder_model(struct constellation_recorder *r,
                             unsigned device,
                             const char *name,
                             const struct t_constellation_led_model *model)
{
	if (!begin(r)) {
		return;
	}
	char text[8] = {0};
	for (size_t i = 0; name != NULL && i + 1 < sizeof(text) && name[i] != '\0'; i++) {
		text[i] = name[i];
	}
	put_u8(r, device);
	put(r, text, sizeof(text));
	put_u8(r, model->num_leds);
	for (unsigned i = 0; i < model->num_leds; i++) {
		const struct t_constellation_led *led = &model->leds[i];
		put_u8(r, led->id);
		put_vec3(r, &led->pos);
		put_vec3(r, &led->dir);
		put_f32(r, led->radius_mm);
	}
	end(r, 'M');
}

void
constellation_recorder_exposure(struct constellation_recorder *r,
                                const struct constellation_tracking_sample *sample,
                                const struct constellation_recorder_device *devices)
{
	if (!begin(r)) {
		return;
	}
	put_time(r, sample->timestamp);
	put_u8(r, sample->n_views);
	for (unsigned v = 0; v < sample->n_views; v++) {
		const struct tracking_sample_frame *view = &sample->views[v];
		const unsigned count = view->bwobs != NULL ? (unsigned)view->bwobs->num_blobs : 0;
		put_pose(r, &view->P_world_cam);
		put_u8(r, count);
		for (unsigned b = 0; b < count; b++) {
			const struct blob *blob = &view->bwobs->blobs[b];
			const uint16_t area = blob->area > UINT16_MAX ? UINT16_MAX : (uint16_t)blob->area;
			put_f32(r, blob->x);
			put_f32(r, blob->y);
			put_u8(r, blob->width);
			put_u8(r, blob->height);
			put_u8(r, blob->brightness);
			put(r, &area, sizeof(area));
		}
	}
	put_u8(r, sample->n_devices);
	for (unsigned d = 0; d < sample->n_devices; d++) {
		const struct tracking_sample_device_state *state = &sample->devices[d];
		put_u8(r, (unsigned)state->dev_index);
		put_u8(r, (state->trusted_position ? 1 : 0) | (state->reliable_heading ? 2 : 0) |
		              (devices[d].have_inertial_position ? 4 : 0));
		put_u8(r, devices[d].track_state);
		put_pose(r, &state->P_world_obj_prior);
		put_vec3(r, &devices[d].angular_velocity);
		put_vec3(r, &devices[d].inertial_position);
	}
	end(r, 'E');
}

void
constellation_recorder_attempt(struct constellation_recorder *r,
                               uint64_t capture_ns,
                               unsigned device,
                               unsigned stage,
                               bool accepted,
                               unsigned rejection,
                               const struct constellation_constrained_result *result)
{
	if (!begin(r)) {
		return;
	}
	put_time(r, capture_ns);
	put_u8(r, device);
	put_u8(r, stage);
	put_u8(r, accepted);
	put_u8(r, rejection);
	put_u8(r, result->inliers);
	put_u8(r, result->distinct_leds);
	put_u8(r, result->unexplained_blobs);
	put_f32(r, result->fit_chi_square);
	put_f32(r, result->fit_chi_square_limit);
	put_f32(r, result->tilt_correction_rad);
	put_pose(r, &result->P_world_model);
	end(r, 'A');
}

void
constellation_recorder_verdict(struct constellation_recorder *r,
                               uint64_t capture_ns,
                               unsigned device,
                               enum constellation_recorder_verdict verdict,
                               const struct xrt_pose *P_world_model)
{
	if (!begin(r)) {
		return;
	}
	put_time(r, capture_ns);
	put_u8(r, device);
	put_u8(r, verdict);
	put_pose(r, P_world_model);
	end(r, 'V');
}

void
constellation_recorder_motion(struct constellation_recorder *r,
                              uint64_t capture_ns,
                              const struct xrt_vec3 *acceleration,
                              const struct xrt_vec3 *angular_velocity)
{
	if (!begin(r)) {
		return;
	}
	put_time(r, capture_ns);
	put_vec3(r, acceleration);
	put_vec3(r, angular_velocity);
	end(r, 'I');
}

void
constellation_recorder_position(struct constellation_recorder *r,
                                uint64_t capture_ns,
                                uint64_t arrival_ns,
                                const struct xrt_vec3 *position,
                                const float covariance[9],
                                unsigned result)
{
	if (!begin(r)) {
		return;
	}
	put_time(r, capture_ns);
	put_time(r, arrival_ns);
	put_vec3(r, position);
	for (unsigned i = 0; i < 9; i++) {
		put_f32(r, covariance[i]);
	}
	put_u8(r, result);
	end(r, 'P');
}
