// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Learns how the side cameras really sit relative to the two front cameras.
 *
 * On a used headset the side cameras can be half a degree off their factory pose. A controller that they see together
 * with the front cameras then fits its LEDs badly everywhere, and good matches are rejected. The front pair alone
 * gives an accurate controller pose; where a side camera sees the same LEDs shows its error. The correction is small
 * and constant, so it is learned within seconds of use. It can be saved, but the tracker starts anew each time.
 *
 * Not thread safe: use it from one thread.
 * @ingroup constellation
 */
#pragma once

#include "constrained_pose.h"

#ifdef __cplusplus
extern "C" {
#endif

struct constellation_camera_alignment;

//! Reads an earlier result from @p path, which may be NULL. A missing or invalid file starts without corrections.
struct constellation_camera_alignment *
constellation_camera_alignment_create(const char *path);

//! Saves what has been learned.
void
constellation_camera_alignment_destroy(struct constellation_camera_alignment *a);

//! Change the pose of camera @p index, in any frame, to the learned one. Does nothing when @p a is NULL.
void
constellation_camera_alignment_apply(const struct constellation_camera_alignment *a,
                                     unsigned index,
                                     struct xrt_pose *P_frame_cam);

/*!
 * Learn from an accepted controller pose. The poses in @p views must have the corrections in them.
 * Returns the bit mask of the cameras whose correction changed.
 */
unsigned
constellation_camera_alignment_observe(struct constellation_camera_alignment *a,
                                       const struct t_constellation_led_model *model,
                                       const struct constellation_constrained_view *views,
                                       unsigned count,
                                       const struct constellation_constrained_result *result);

//! The learned rotation vector in degrees and translation in millimetres, both in the frame of the camera.
bool
constellation_camera_alignment_get(const struct constellation_camera_alignment *a,
                                   unsigned index,
                                   struct xrt_vec3 *out_rotation_deg,
                                   struct xrt_vec3 *out_translation_mm);

#ifdef __cplusplus
}
#endif
