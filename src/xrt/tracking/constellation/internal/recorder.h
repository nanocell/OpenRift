// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Records what the controller cameras saw as points, for replaying the search offline.
 *
 * The file has the light points of each exposure, the camera and expected controller poses, and what became of them.
 * It has no pictures. All values are little endian and written one by one, without padding.
 *
 * A record is: u8 type, u32 size of what follows, then the contents.
 *   'C' camera: u8 index, i32 width, i32 height, i32 distortion model, 4 f32 fx fy cx cy, 4 f32 KB4 radial, u8 has
 *       the eight native coefficients, 6 f32 radial, 2 f32 tangential
 *   'M' LED model: u8 device, char[8] name, u8 LEDs, for each: u8 id, 3 f32 position, 3 f32 direction, f32 radius
 *   'E' exposure: i64 time, u8 views, for each: 7 f32 P_world_cam, u8 points, for each: 2 f32 pixel, u8 width,
 *       u8 height, u8 brightness, u16 area; then u8 devices, for each: u8 device, u8 flags (1 trusted position,
 *       2 reliable heading, 4 inertial position), u8 track state, 7 f32 expected pose of the LED model, 3 f32
 *       angular velocity in the world, 3 f32 inertial position of the LED model
 *   'A' attempt: i64 time, u8 device, u8 stage, u8 accepted, u8 rejection, u8 inliers, u8 distinct LEDs, u8
 *       unexplained points, f32 fit chi square, f32 its limit, f32 tilt correction in radians, 7 f32 pose
 *   'V' verdict: i64 time, u8 device, u8 (0 published, 1 held back, 2 declined by the fusion), 7 f32 pose
 * A controller's own file, rift-s-motion-<hand>.bin, has
 *   'I' motion sample: i64 time, 3 f32 acceleration in the world without gravity, 3 f32 angular velocity
 *   'P' position fix: i64 capture time, i64 time it arrived, 3 f32 position, 9 f32 its covariance, u8 result
 * and these are in the OpenXR world. Replaying them shows what other settings of the position filter would do.
 * Poses are x y z w of the orientation and then the position, in the OpenCV world.
 * A thread of its own writes the file. Records are left out when the disk cannot keep up, so do not count on each one.
 * @ingroup constellation
 */
#pragma once

#include "xrt/xrt_defines.h"

#ifdef __cplusplus
extern "C" {
#endif

struct camera_model;
struct t_constellation_led_model;
struct constellation_tracking_sample;
struct constellation_constrained_result;
struct constellation_recorder;

//! What the sample does not have about a device.
struct constellation_recorder_device
{
	uint8_t track_state;
	struct xrt_vec3 angular_velocity;
	bool have_inertial_position;
	struct xrt_vec3 inertial_position;
};

enum constellation_recorder_verdict
{
	CONSTELLATION_RECORDER_PUBLISHED,
	CONSTELLATION_RECORDER_HELD,
	CONSTELLATION_RECORDER_DECLINED,
};

//! Returns NULL when the file cannot be written. All other functions accept NULL.
struct constellation_recorder *
constellation_recorder_open(const char *path, uint64_t max_bytes);

void
constellation_recorder_close(struct constellation_recorder *r);

//! Everything from now on also goes into a second file, which starts with the cameras and models like the first one.
//! It replaces an earlier second file. NULL as the path only ends that.
bool
constellation_recorder_second(struct constellation_recorder *r, const char *path, uint64_t max_bytes);

void
constellation_recorder_camera(struct constellation_recorder *r, unsigned index, const struct camera_model *camera);

void
constellation_recorder_model(struct constellation_recorder *r,
                             unsigned device,
                             const char *name,
                             const struct t_constellation_led_model *model);

//! @p devices is indexed like sample->devices.
void
constellation_recorder_exposure(struct constellation_recorder *r,
                                const struct constellation_tracking_sample *sample,
                                const struct constellation_recorder_device *devices);

void
constellation_recorder_attempt(struct constellation_recorder *r,
                               uint64_t capture_ns,
                               unsigned device,
                               unsigned stage,
                               bool accepted,
                               unsigned rejection,
                               const struct constellation_constrained_result *result);

void
constellation_recorder_verdict(struct constellation_recorder *r,
                               uint64_t capture_ns,
                               unsigned device,
                               enum constellation_recorder_verdict verdict,
                               const struct xrt_pose *P_world_model);

void
constellation_recorder_motion(struct constellation_recorder *r,
                              uint64_t capture_ns,
                              const struct xrt_vec3 *acceleration,
                              const struct xrt_vec3 *angular_velocity);

void
constellation_recorder_position(struct constellation_recorder *r,
                                uint64_t capture_ns,
                                uint64_t arrival_ns,
                                const struct xrt_vec3 *position,
                                const float covariance[9],
                                unsigned result);

#ifdef __cplusplus
}
#endif
