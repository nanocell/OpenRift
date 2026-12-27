// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
#pragma once

#include <stdint.h>

#ifndef RIFTS_PASSTHROUGH_SHM_PATH
#define RIFTS_PASSTHROUGH_SHM_PATH "/dev/shm/rifts_passthrough"
#endif
#define RIFTS_PASSTHROUGH_MAPPING_NAME L"Local\\rifts_passthrough"
#define RIFTS_PASSTHROUGH_MAGIC 0x54535052 /* "RPST" */
#define RIFTS_PASSTHROUGH_VERSION 2
#define RIFTS_PASSTHROUGH_WIDTH 640
#define RIFTS_PASSTHROUGH_HEIGHT 320
#define RIFTS_SENSOR_MAGIC 0x31535352 /* "RSS1" */
#define RIFTS_SENSOR_WIDTH 640
#define RIFTS_SENSOR_HEIGHT 480

#ifdef __cplusplus
extern "C" {
#endif

struct rifts_passthrough_shm
{
	uint32_t magic;         /* RIFTS_PASSTHROUGH_MAGIC */
	uint32_t version;       /* RIFTS_PASSTHROUGH_VERSION */
	uint32_t width;         /* 640 */
	uint32_t height;        /* 320 */
	uint32_t stride;        /* 640 * 4 = 2560 */
	uint32_t format;        /* 0 = RGBA32 */
	uint32_t client_active; /* Consumer monotonic-ms heartbeat; 0 = idle */
	uint32_t toggle_count;  /* Incremented on controller button toggle */
	uint64_t sequence;      /* Seqlock: odd during write, even when complete */
	uint64_t timestamp_ns;  /* Monotonic capture timestamp */
	uint8_t pixels[RIFTS_PASSTHROUGH_WIDTH * RIFTS_PASSTHROUGH_HEIGHT * 4];

	/* The same cameras without any resampling, for a consumer that knows what they look at. It has its
	 * own heartbeat, so that nobody has to prepare the other picture for it. */
	uint32_t sensor_magic; /* RIFTS_SENSOR_MAGIC when the driver offers this */
	uint32_t sensor_client_active;
	uint32_t sensor_width, sensor_height;
	uint64_t sensor_sequence; /* As above */
	uint64_t sensor_timestamp_ns;
	float sensors[2][24]; /* struct xrt_camera_fisheye, left and right */
	uint8_t sensor_pixels[2][RIFTS_SENSOR_WIDTH * RIFTS_SENSOR_HEIGHT]; /* L8, rows without gaps */
};

#ifdef __cplusplus
}
#endif
