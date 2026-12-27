// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "xrt/xrt_defines.h"
#include "xrt/xrt_frame.h"

/* A sensor as the factory measured it: a fisheye lens with six radial and two tangential terms. */
struct xrt_camera_fisheye
{
	float fx, fy, cx, cy; /* Pixel centres are at whole numbers. */
	float k[6], p1, p2;
	/* Three rows of four. From the sensor's x right, y down, z forward to the head's x right, y up, z backward. */
	float head_from_sensor[12];
};

/* Optional local-device camera provider. Frames are rectified RGB8, left/right
 * side by side, with monotonic capture timestamps. Owned by the device; callers
 * release returned frame references. No IPC transport is implied. */
struct xrt_camera
{
	uint32_t view_width, view_height;
	struct xrt_vec2 focal_length, center;
	struct xrt_pose head_from_camera[2];
	void (*set_active)(struct xrt_camera *camera, bool active);
	bool (*get_frame)(struct xrt_camera *camera, struct xrt_frame **out_frame);
	/* Optional: the same capture as the sensors delivered it, L8, left and right. */
	struct xrt_camera_fisheye sensors[2];
	bool (*get_raw)(struct xrt_camera *camera, struct xrt_frame *out_frames[2]);
};
