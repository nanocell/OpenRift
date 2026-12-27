// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tells the menu how head tracking is doing, in `rift-s-tracking-status.txt`.
 * @ingroup drv_rift_s
 *
 * The file is written whole every few seconds, a line `key=value` each. A value that isn't known is `-`:
 *
 * `updated` (Unix time), `angles` (`factory`, `learning` or `learned`), for each camera from 0
 * `camera.<n>.turn_deg`, `.sure_deg`, `.views`, `.error_before_px` and `.error_after_px`, `missing` (the direction in which
 * the cameras haven't looked enough: `down`, `up`, `left`, `right` or `none`), `picture_ms` and `picture_ms_worst`
 * (exposure to pose), `left_out_per_min`, `corrections_per_min` (over 2 mm, while the head is nearly still),
 * `points=a/b/c/d/e` for each camera, `light` (0 to 100, 0: as dark as the cameras can take) and `room` (`found`, `looking`
 * or `none`).
 */
#pragma once

#include "xrt/xrt_compiler.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RIFT_S_TRACKING_STATUS_CAMERAS 5

struct rift_s_tracking_status_camera
{
	float turn_deg, sure_deg, views, error_before_px, error_after_px;
};

//! NAN or NULL for what isn't known.
struct rift_s_tracking_status
{
	int64_t updated_s;
	const char *angles, *missing, *room;
	struct rift_s_tracking_status_camera cameras[RIFT_S_TRACKING_STATUS_CAMERAS];
	float picture_ms, picture_ms_worst, left_out_per_min, corrections_per_min, light;
	float points[RIFT_S_TRACKING_STATUS_CAMERAS];
};

//! Nothing is known.
void
rift_s_tracking_status_init(struct rift_s_tracking_status *s);

//! How much light there is for this exposure and gain, 0 to 100. A step is as many times more light everywhere.
float
rift_s_tracking_status_light(float exposure, float gain, float min_product, float max_product);

/*!
 * @param dir Where the file goes, or NULL for the usual place
 */
bool
rift_s_tracking_status_write(const struct rift_s_tracking_status *s, const char *dir);

#ifdef __cplusplus
}
#endif
