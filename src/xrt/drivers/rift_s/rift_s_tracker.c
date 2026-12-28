/*
 * Copyright 2013, Fredrik Hultin.
 * Copyright 2013, Jakob Bornecrantz.
 * Copyright 2016 Philipp Zabel
 * Copyright 2019-2022 Jan Schmidt
 * Copyright 2023, Collabora, Ltd.
 * SPDX-License-Identifier: BSL-1.0
 *
 */
/*!
 * @file
 * @brief  Driver code for Oculus Rift S headsets
 *
 * Implementation for the HMD 3dof and 6dof tracking
 *
 * @author Jan Schmidt <jan@centricular.com>
 * @ingroup drv_rift_s
 */
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include <math.h>
#include <assert.h>

#include "math/m_api.h"
#include "math/m_predict.h"
#include "math/m_space.h"
#include "math/m_vec3.h"

#include "os/os_time.h"

#include "util/u_debug.h"
#include "util/u_device.h"
#include "util/u_sink.h"
#include "util/u_trace_marker.h"
#include "util/u_tune.h"
#include "util/u_var.h"
#include "util/u_file.h"
#include "rift_s_world_control.h"
#include "rift_s_recording.h"
#include "os/os_file.h"

#include "xrt/xrt_config_build.h"
#include "xrt/xrt_config_drivers.h"
#include "xrt/xrt_device.h"

#ifdef XRT_BUILD_DRIVER_HANDTRACKING
#include "../drivers/ht/ht_interface.h"
#include "../multi_wrapper/multi.h"
#endif

#include "rift_s.h"
#include "rift_s_interface.h"
#include "rift_s_util.h"
#include "rift_s_tracker.h"
#include "rift_s_passthrough.h"

//! What was learned about the gyroscope, for the next session.
#define GYRO_SIZE_FILE "rift-s-gyro-size.txt"

static void
pause_slam_locked(struct rift_s_tracker *t);
static void
wait_for_first_room(struct rift_s_tracker *t);

//! Mark a SLAM restart pending and remember why, for the restart warning. Called with t->mutex held.
static void
request_slam_restart_locked(struct rift_s_tracker *t, const char *cause, enum rift_s_slam_guard_reason guard_reason)
{
	if (!t->tracking.slam_enabled) {
		return;
	}
	if (!t->slam_restart_pending) {
		t->slam_restart_cause = cause;
		t->slam_restart_guard_reason = guard_reason;
	}
	t->slam_restart_pending = true;
}

#define RIFT_S_SLAM_HEALTH_PERIOD_NS (30LL * U_TIME_1S_IN_NS)

//! Start a new health window, dropping the time off-head or without cameras. Called with t->mutex held.
static void
slam_health_reset_locked(struct rift_s_tracker *t, timepoint_ns now_ns)
{
	t->health = (struct rift_s_slam_health){0};
	t->health.start_ns = now_ns;
	t->health.min_features = -1;
	rift_s_picture_times_reset(&t->picture_times);
}

static void
frame_age_add(struct rift_s_frame_age *age, timepoint_ns now_ns, timepoint_ns capture_ns)
{
	double ms = (double)(now_ns - capture_ns) / U_TIME_1MS_IN_NS;
	age->min_ms = age->count == 0 ? ms : fmin(age->min_ms, ms);
	age->max_ms = age->count == 0 ? ms : fmax(age->max_ms, ms);
	age->sum_ms += ms;
	age->count++;
}

//! The window's statistics for the menu. Called with t->mutex held.
static void
slam_health_status_locked(struct rift_s_tracker *t, timepoint_ns now_ns)
{
	const struct rift_s_slam_health *h = &t->health;
	const float minutes = (float)((now_ns - h->start_ns) / 60e9);
	struct rift_s_tracking_status *s = &t->health_status;
	if (h->pose_age.count > 0) {
		s->picture_ms = (float)(h->pose_age.sum_ms / h->pose_age.count);
		s->picture_ms_worst = (float)h->pose_age.max_ms;
	} else {
		s->picture_ms = s->picture_ms_worst = NAN;
	}
	s->left_out_per_min = (h->left_out + t->picture_times.left_out) / minutes;
	for (uint32_t i = 0; i < RIFT_S_TRACKING_STATUS_CAMERAS; i++) {
		s->points[i] = h->feature_samples > 0 && i < h->feature_cameras
		                   ? (float)h->feature_sum[i] / h->feature_samples
		                   : NAN;
	}
}

//! Log the window's head tracking statistics while worn, then start the next one. Called with t->mutex held.
static void
slam_health_log_locked(struct rift_s_tracker *t, timepoint_ns now_ns)
{
	struct rift_s_slam_health *h = &t->health;
	double seconds = (now_ns - h->start_ns) / 1e9;
	char features[96] = "unknown";
	if (h->feature_samples > 0) {
		int at = snprintf(features, sizeof(features), "min=%d avg=", h->min_features);
		for (uint32_t i = 0; i < h->feature_cameras && at > 0 && (size_t)at < sizeof(features); i++) {
			at += snprintf(features + at, sizeof(features) - at, "%s%.0f", i ? "/" : "",
			               (double)h->feature_sum[i] / h->feature_samples);
		}
	}
	RIFT_S_WARN("Head tracking health over %.0f s: camera_hz=%.1f max_camera_gap_ms=%.1f slam_hz=%.1f "
	            "max_sample_age_ms=%.1f features %s held_s=%.1f feature_losses=%u slam_restarts=%u "
	            "max_head_speed_dps=%.0f pose_snaps=%u max_snap_deg=%.2f max_snap_mm=%.1f guard=%d left_out=%u",
	            seconds, h->frames / seconds, h->max_frame_gap_ns / 1e6, h->poses / seconds,
	            h->max_sample_age_ms, features, h->held_ns / 1e9, h->feature_losses, h->restarts,
	            h->max_head_speed_dps, h->snaps, h->max_snap_deg, h->max_snap_mm, t->slam_guard.state, h->left_out);
	const struct rift_s_frame_age *slam = &h->slam_frame_age, *hand = &h->controller_frame_age;
	RIFT_S_INFO("Camera frame age over %.0f s, exposure to arrival: slam min=%.1f avg=%.1f max=%.1f ms frames=%u, "
	            "controller min=%.1f avg=%.1f max=%.1f ms frames=%u",
	            seconds, slam->min_ms, slam->count ? slam->sum_ms / slam->count : 0.0, slam->max_ms, slam->count,
	            hand->min_ms, hand->count ? hand->sum_ms / hand->count : 0.0, hand->max_ms, hand->count);
	RIFT_S_INFO("Motion sensor samples waiting for head tracking over %.0f s: most at a time=%u lost=%u", seconds,
	            t->imu_queue.longest, t->imu_queue.lost);
	t->imu_queue.longest = t->imu_queue.lost = 0;
	const struct rift_s_gyro_size *g = &t->gyro_size;
	RIFT_S_INFO("Gyroscope: the cameras see %+.2f %% more turning, +-%.2f, used %+.2f. Pictures %+.1f ms later. "
	            "Comparisons=%u refused=%u misfit=%.1f",
	            g->learned * 100, g->sure * 100, u_tune_on(U_TUNE_GYRO_LEARNED) ? g->now * 100 : 0.0, g->later_s * 1e3,
	            g->used, g->refused, sqrt(g->misfit));
	const struct rift_s_picture_times *pictures = &t->picture_times;
	RIFT_S_INFO("Head tracking time for each picture over %.0f s: median=%.0f p95=%.0f max=%.1f ms pictures=%u, "
	            "left out for a newer one=%u, not given because it was behind=%u",
	            seconds, rift_s_picture_times_ms(pictures, 0.5), rift_s_picture_times_ms(pictures, 0.95),
	            pictures->max_ms, pictures->count, pictures->left_out, h->left_out);
	slam_health_status_locked(t, now_ns);
	slam_health_reset_locked(t, now_ns);
}

void
rift_s_slam_health_track_snap(struct rift_s_slam_health *h, const struct xrt_space_relation *rel, timepoint_ns at_ns)
{
	const enum xrt_space_relation_flags tracked =
	    XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT;
	if ((rel->relation_flags & tracked) != tracked) {
		h->last_pose_ns = 0;
		return;
	}
	if (h->last_pose_ns != 0 && at_ns < h->last_pose_ns) {
		return;
	}
	timepoint_ns dt_ns = at_ns - h->last_pose_ns;
	if (h->last_pose_ns != 0 && dt_ns <= 20 * U_TIME_1MS_IN_NS) {
		struct xrt_space_relation predicted;
		m_predict_relation(&h->last_pose, dt_ns / 1e9, &predicted);
		struct xrt_quat inverse, delta;
		math_quat_invert(&predicted.pose.orientation, &inverse);
		math_quat_rotate(&rel->pose.orientation, &inverse, &delta);
		float axis = sqrtf(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
		float deg = (float)RAD_TO_DEG(2 * atan2f(axis, fabsf(delta.w)));
		float mm = m_vec3_len(m_vec3_sub(rel->pose.position, predicted.pose.position)) * 1000;
		h->max_snap_deg = fmaxf(h->max_snap_deg, deg);
		h->max_snap_mm = fmaxf(h->max_snap_mm, mm);
		h->snaps += deg > 0.5f || mm > 5.0f;
	}
	h->last_pose = *rel;
	h->last_pose_ns = at_ns;
}

#ifdef XRT_FEATURE_SLAM
static const bool slam_supported = true;
#else
static const bool slam_supported = false;
#endif

#ifdef XRT_BUILD_DRIVER_HANDTRACKING
static const bool hand_supported = true;
#else
static const bool hand_supported = false;
#endif

//! Specifies whether the user wants to use a SLAM tracker.
DEBUG_GET_ONCE_BOOL_OPTION(rift_s_slam, "RIFT_S_SLAM", true)

//! Specifies whether the user wants to use the hand tracker.
DEBUG_GET_ONCE_BOOL_OPTION(rift_s_handtracking, "RIFT_S_HANDTRACKING", true)

#ifdef XRT_FEATURE_SLAM
DEBUG_GET_ONCE_OPTION(slam_submit_from_start, "SLAM_SUBMIT_FROM_START", NULL)

/*!
 * Reference pictures of head tracking: how many it keeps, and how many pictures at least lie between two. 0 leaves it to
 * Basalt, which has 7 and 5. More need more time for each picture.
 * Basalt reads its settings from the environment for each new tracker. What was there at the start comes last and wins.
 */
static void
set_basalt_options(struct rift_s_tracker *t)
{
	// Kept, because on Linux the variable read here is the one set below.
	static char *before = NULL;
	if (before == NULL) {
		const char *set = getenv("BASALT_OPTIONS");
		before = strdup(set != NULL ? set : "");
	}
	char options[2048] = "";
	if (before == NULL || !rift_s_tracker_basalt_options(lroundf(u_tune_get(U_TUNE_KEYFRAMES)),
	                                                     lroundf(u_tune_get(U_TUNE_KEYFRAME_GAP)),
	                                                     u_tune_on(U_TUNE_IGNORE_MISFITS), before, options,
	                                                     sizeof(options))) {
		RIFT_S_WARN("The settings for the reference pictures of head tracking do not fit and are left out");
	} else {
#ifdef XRT_OS_WINDOWS
		// basalt.dll has a runtime library of its own, which copies the environment of the process.
		SetEnvironmentVariableA("BASALT_OPTIONS", options);
#else
		setenv("BASALT_OPTIONS", options, 1);
#endif
	}
	RIFT_S_INFO("Settings of head tracking: %s", options[0] != '\0' ? options : "Basalt's own");
}
#endif

bool
rift_s_tracker_basalt_options(long keyframes, long gap, bool ignore_misfits, const char *before, char *out, size_t size)
{
	char own[96] = "";
	size_t used = 0;
	out[0] = '\0';
	if (keyframes > 0) {
		// Fewer than 3 cannot be told apart from the newest two, which always stay.
		keyframes = keyframes < 3 ? 3 : keyframes > 20 ? 20 : keyframes;
		used += snprintf(own, sizeof(own), "vio_max_kfs=%ld", keyframes);
	}
	if (gap > 0) {
		gap = gap > 60 ? 60 : gap;
		used += snprintf(own + used, sizeof(own) - used, "%svio_min_frames_after_kf=%ld", used > 0 ? "," : "", gap);
	}
	if (!ignore_misfits) { // Basalt does it unless told not to
		snprintf(own + used, sizeof(own) - used, "%svio_moving_landmark_error=0", used > 0 ? "," : "");
	}
	const char *between = own[0] != '\0' && before[0] != '\0' ? "," : "";
	const int length = snprintf(out, size, "%s%s%s", own, between, before);
	if (length < 0 || (size_t)length >= size) {
		out[0] = '\0';
		return false;
	}
	return true;
}

static void *
rift_s_world_thread(void *ptr);

static xrt_result_t
rift_s_tracker_get_tracked_pose_imu(struct xrt_device *xdev,
                                    enum xrt_input_name name,
                                    int64_t at_timestamp_ns,
                                    struct xrt_space_relation *out_relation);

static void
rift_s_tracker_switch_method_cb(void *t_ptr)
{
	DRV_TRACE_MARKER();

	struct rift_s_tracker *t = t_ptr;
	t->slam_over_3dof = !t->slam_over_3dof;
	struct u_var_button *btn = &t->gui.switch_tracker_btn;

	if (t->slam_over_3dof) { // Use SLAM
		snprintf(btn->label, sizeof(btn->label), "Switch to 3DoF Tracking");
	} else { // Use 3DoF
		snprintf(btn->label, sizeof(btn->label), "Switch to SLAM Tracking");

		os_mutex_lock(&t->mutex);
		m_imu_3dof_reset(&t->fusion.i3dof);
		t->fusion.i3dof.rot = t->pose.orientation;
		rift_s_slam_guard_suspend(&t->slam_guard);
		os_mutex_unlock(&t->mutex);
	}
}

XRT_MAYBE_UNUSED void
rift_s_fill_slam_imu_calibration(struct rift_s_tracker *t, struct rift_s_hmd_config *hmd_config)
{
	/* FIXME: Validate these hard coded standard deviations against
	 * some actual at-rest IMU measurements */
	const double a_bias_std = 0.001;
	const double a_noise_std = 0.016;

	const double g_bias_std = 0.0001;
	const double g_noise_std = 0.000282;

	/* we pass already corrected accel and gyro
	 * readings to Basalt, so the transforms and
	 * offsets are just identity / zero matrices */
	struct t_imu_calibration imu_calib = {
	    .accel =
	        {
	            .transform =
	                {
	                    {1.0, 0.0, 0.0},
	                    {0.0, 1.0, 0.0},
	                    {0.0, 0.0, 1.0},
	                },
	            .offset =
	                {
	                    0,
	                },
	            .bias_std = {a_bias_std, a_bias_std, a_bias_std},
	            .noise_std = {a_noise_std, a_noise_std, a_noise_std},
	        },
	    .gyro =
	        {
	            .transform =
	                {
	                    {1.0, 0.0, 0.0},
	                    {0.0, 1.0, 0.0},
	                    {0.0, 0.0, 1.0},
	                },
	            .offset =
	                {
	                    0,
	                },
	            .bias_std = {g_bias_std, g_bias_std, g_bias_std},
	            .noise_std = {g_noise_std, g_noise_std, g_noise_std},
	        },
	};

	struct t_slam_imu_calibration calib = {
	    .base = imu_calib,
	    .frequency = hmd_config->imu_config_info.imu_hz,
	};

	t->slam_calib.imu = calib;
}

//! Extended camera calibration for SLAM
static void
rift_s_fill_slam_cameras_calibration(struct rift_s_tracker *t, struct rift_s_hmd_config *hmd_config)
{
	/* SLAM frames are every 2nd frame of 60Hz camera feed */
	const int CAMERA_FREQUENCY = 30;

	struct rift_s_camera_calibration_block *camera_calibration = &hmd_config->camera_calibration;

	/* Compute the IMU from cam transform for each cam */
	struct xrt_pose device_from_imu, imu_from_device;
	math_pose_from_isometry(&hmd_config->imu_calibration.device_from_imu, &device_from_imu);
	math_pose_invert(&device_from_imu, &imu_from_device);

	t->slam_calib.cam_count = RIFT_S_CAMERA_COUNT;
	for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
		enum rift_s_camera_id cam_id = CAM_IDX_TO_ID[i];
		struct rift_s_camera_calibration *cam = &camera_calibration->cameras[cam_id];

		RIFT_S_DEBUG("DIAG FW cam%d id%d %ux%u fx=%.9g fy=%.9g cx=%.9g cy=%.9g", i, cam_id,
		             cam->roi.extent.w, cam->roi.extent.h, cam->projection.fx, cam->projection.fy,
		             cam->projection.cx, cam->projection.cy);
		for (int j = 0; j < 16; j++) RIFT_S_DEBUG("DIAG FW cam%d device_from_cam[%d]=%.9g", i, j, cam->device_from_camera.v[j]);
		for (int j = 0; j < 6; j++) RIFT_S_DEBUG("DIAG FW cam%d k[%d]=%.9g", i, j, cam->distortion.k[j]);
		RIFT_S_DEBUG("DIAG FW cam%d p1=%.9g p2=%.9g", i, cam->distortion.p1, cam->distortion.p2);
		struct xrt_pose device_from_cam;
		math_pose_from_isometry(&cam->device_from_camera, &device_from_cam);

		struct xrt_pose P_imu_cam;
		math_pose_transform(&imu_from_device, &device_from_cam, &P_imu_cam);

		struct xrt_matrix_4x4 T_imu_cam;
		math_matrix_4x4_isometry_from_pose(&P_imu_cam, &T_imu_cam);

		if (i == 0) {
			RIFT_S_INFO("Motion sensor at (%.1f %.1f %.1f) mm in the headset's frame", 1000 * device_from_imu.position.x,
			            1000 * device_from_imu.position.y, 1000 * device_from_imu.position.z);
		}
		RIFT_S_INFO("Camera %d at (%.1f %.1f %.1f) mm in the headset's frame", i, 1000 * device_from_cam.position.x,
		            1000 * device_from_cam.position.y, 1000 * device_from_cam.position.z);
		RIFT_S_DEBUG("IMU cam%d cam pose %f %f %f orient %f %f %f %f", i, P_imu_cam.position.x,
		             P_imu_cam.position.y, P_imu_cam.position.z, P_imu_cam.orientation.x,
		             P_imu_cam.orientation.y, P_imu_cam.orientation.z, P_imu_cam.orientation.w);

		struct t_slam_camera_calibration calib = {
		    .base = rift_s_get_cam_calib(&hmd_config->camera_calibration, cam_id),
		    .frequency = CAMERA_FREQUENCY,
		    .T_imu_cam = T_imu_cam,
		    .has_fisheye62 = true,
		    .fisheye62 = {cam->distortion.k[0], cam->distortion.k[1], cam->distortion.k[2], cam->distortion.k[3],
		                  cam->distortion.k[4], cam->distortion.k[5], cam->distortion.p1, cam->distortion.p2},
		};
		t->slam_calib.cams[i] = calib;
	}
}

static void
rift_s_fill_slam_calibration(struct rift_s_tracker *t, struct rift_s_hmd_config *hmd_config)
{
	const struct rift_s_imu_calibration *c = &hmd_config->imu_calibration;
	RIFT_S_DEBUG("DIAG FW accel offset %.9g %.9g %.9g tempcoeff %.9g %.9g %.9g gyro offset %.9g %.9g %.9g",
	             c->accel.offset_at_0C.x, c->accel.offset_at_0C.y, c->accel.offset_at_0C.z,
	             c->accel.temp_coeff.x, c->accel.temp_coeff.y, c->accel.temp_coeff.z,
	             c->gyro.offset.x, c->gyro.offset.y, c->gyro.offset.z);
	for (int i = 0; i < 9; i++) RIFT_S_DEBUG("DIAG FW rect[%d] accel=%.9g gyro=%.9g", i, c->accel.rectification.v[i], c->gyro.rectification.v[i]);
	for (int i = 0; i < 16; i++) RIFT_S_DEBUG("DIAG FW device_from_imu[%d]=%.9g", i, c->device_from_imu.v[i]);
	rift_s_fill_slam_imu_calibration(t, hmd_config);
	rift_s_fill_slam_cameras_calibration(t, hmd_config);
}

//! Where the origin of the headset's calibration lies seen from the accelerometer, in the sensor's axes, metres.
static struct xrt_vec3
sensor_offset(void)
{
	const struct xrt_vec3 shift = {-5, 20, -25};
	const float on = u_tune_on(U_TUNE_SENSOR_SHIFT) ? 1.0f : 0.0f;
	return (struct xrt_vec3){(u_tune_get(U_TUNE_SENSOR_X_MM) + on * shift.x) / 1000.0f,
	                         (u_tune_get(U_TUNE_SENSOR_Y_MM) + on * shift.y) / 1000.0f,
	                         (u_tune_get(U_TUNE_SENSOR_Z_MM) + on * shift.z) / 1000.0f};
}

static struct xrt_slam_sinks *
rift_s_create_slam_tracker(struct rift_s_tracker *t, struct xrt_frame_context *xfctx)
{
	DRV_TRACE_MARKER();

	struct xrt_slam_sinks *sinks = NULL;

#ifdef XRT_FEATURE_SLAM
	struct t_slam_tracker_config config = {0};
	t_slam_fill_default_config(&config);

	/* No need to refcount these parameters */
	config.cam_count = RIFT_S_CAMERA_COUNT;
	config.slam_calib = &t->slam_calib;
	config.sensor_offset = sensor_offset();
	if (debug_get_option_slam_submit_from_start() == NULL) {
		config.submit_from_start = true;
	}

	set_basalt_options(t);
	int create_status = t_slam_create(xfctx, &config, &t->tracking.slam, &sinks);
	if (create_status != 0) {
		return NULL;
	}

	int start_status = t_slam_start(t->tracking.slam);
	if (start_status != 0) {
		return NULL;
	}

	RIFT_S_DEBUG("Rift S SLAM tracker successfully started");
#endif

	return sinks;
}

static int
rift_s_create_hand_tracker(struct rift_s_tracker *t,
                           struct xrt_frame_context *xfctx,
                           struct xrt_device_masks_sink *masks_sink,
                           struct xrt_slam_sinks **out_sinks,
                           struct xrt_device **out_device)
{
	DRV_TRACE_MARKER();

	struct xrt_slam_sinks *sinks = NULL;
	struct xrt_device *device = NULL;

#ifdef XRT_BUILD_DRIVER_HANDTRACKING

	//!@todo What's a sensible boundary for Rift S?
	struct t_camera_extra_info extra_camera_info = {
	    0,
	};
	extra_camera_info.views[0].boundary_type = HT_IMAGE_BOUNDARY_NONE;
	extra_camera_info.views[1].boundary_type = HT_IMAGE_BOUNDARY_NONE;

	extra_camera_info.views[0].camera_orientation = CAMERA_ORIENTATION_90;
	extra_camera_info.views[1].camera_orientation = CAMERA_ORIENTATION_90;

	struct t_hand_tracking_create_info create_info = {.cams_info = extra_camera_info, .masks_sink = masks_sink};

	int create_status = ht_device_create(xfctx,           //
	                                     t->stereo_calib, //
	                                     create_info,     //
	                                     &sinks,          //
	                                     &device);
	if (create_status != 0) {
		return create_status;
	}

	if (device != NULL) {
		// Attach tracking override that links hand pose to the SLAM tracked position
		// The hand poses need to be rotated 90° because of the way we passed
		// the stereo camera configuration to the hand tracker.
		struct xrt_pose left_cam_rotated_from_imu;
		struct xrt_pose cam_rotate = {.orientation = {.x = 1.0, .y = 0.0, .z = 0.0, .w = 0.0},
		                              .position = {0, 0, 0}};
		math_pose_transform(&cam_rotate, &t->left_cam_from_imu, &left_cam_rotated_from_imu);

		device = multi_create_tracking_override(XRT_TRACKING_OVERRIDE_ATTACHED, device, &t->base,
		                                        XRT_INPUT_GENERIC_TRACKER_POSE, &left_cam_rotated_from_imu);
	}

	RIFT_S_DEBUG("Rift S HMD hand tracker successfully created");
#endif

	*out_sinks = sinks;
	*out_device = device;

	return 0;
}

static void
rift_s_fill_constellation_calibration(struct rift_s_tracker *t, struct rift_s_hmd_config *hmd_config)
{
/* Rift S thresholds for min brightness and min-blob-required magnitude. Quite high thresholds,
 * due to bright LED pulses and a lot of light bleed */
#define BLOB_PIXEL_THRESHOLD 0x60
#define BLOB_THRESHOLD_MIN 0x80

	struct rift_s_camera_calibration_block *camera_calibration = &hmd_config->camera_calibration;
	struct t_constellation_camera_group *out = &t->constellation_calib;

	struct xrt_pose device_from_imu, imu_from_device;
	math_pose_from_isometry(&hmd_config->imu_calibration.device_from_imu, &device_from_imu);
	math_pose_invert(&device_from_imu, &imu_from_device);

	out->cam_count = RIFT_S_CAMERA_COUNT;
	for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
		enum rift_s_camera_id cam_id = CAM_IDX_TO_ID[i];
		struct rift_s_camera_calibration *cam = &camera_calibration->cameras[cam_id];

		/* Compute the cam from IMU transform for each cam */
		RIFT_S_DEBUG("DIAG FW cam%d id%d %ux%u fx=%.9g fy=%.9g cx=%.9g cy=%.9g", i, cam_id,
		             cam->roi.extent.w, cam->roi.extent.h, cam->projection.fx, cam->projection.fy,
		             cam->projection.cx, cam->projection.cy);
		for (int j = 0; j < 16; j++) RIFT_S_DEBUG("DIAG FW cam%d device_from_cam[%d]=%.9g", i, j, cam->device_from_camera.v[j]);
		for (int j = 0; j < 6; j++) RIFT_S_DEBUG("DIAG FW cam%d k[%d]=%.9g", i, j, cam->distortion.k[j]);
		RIFT_S_DEBUG("DIAG FW cam%d p1=%.9g p2=%.9g", i, cam->distortion.p1, cam->distortion.p2);
		struct xrt_pose device_from_cam;
		math_pose_from_isometry(&cam->device_from_camera, &device_from_cam);

		struct xrt_pose P_imu_cam;
		math_pose_transform(&imu_from_device, &device_from_cam, &P_imu_cam);

		const struct xrt_pose P_YZ_flip = {
		    {1.0, 0.0, 0.0, 0.0},
		    {0.0, 0.0, 0.0},
		};

		struct xrt_pose P_imu_camcv;
		math_pose_transform(&P_YZ_flip, &P_imu_cam, &P_imu_camcv);

		struct xrt_rect roi = (struct xrt_rect){
		    .offset = {.w = cam_id * 640, .h = 0},
		    .extent = {.w = 640, .h = 480},
		};
		out->cams[i] = (struct t_constellation_camera){
		    .P_imu_cam = P_imu_camcv,
		    .slam_tracking_index = i,
		    .roi = roi,
		    .calibration = rift_s_get_cam_calib(&hmd_config->camera_calibration, cam_id),
		    .fisheye62_valid = true,
		    .fisheye62_radial = {cam->distortion.k[0], cam->distortion.k[1], cam->distortion.k[2],
		                         cam->distortion.k[3], cam->distortion.k[4], cam->distortion.k[5]},
		    .fisheye62_p1 = cam->distortion.p1,
		    .fisheye62_p2 = cam->distortion.p2,
		    .blob_min_threshold = BLOB_PIXEL_THRESHOLD,
		    .blob_detect_threshold = BLOB_THRESHOLD_MIN};

		RIFT_S_DEBUG("Constellation IMU cam%d cam pose %f %f %f orient %f %f %f %f", cam_id,
		             P_imu_cam.position.x, P_imu_cam.position.y, P_imu_cam.position.z, P_imu_cam.orientation.x,
		             P_imu_cam.orientation.y, P_imu_cam.orientation.z, P_imu_cam.orientation.w);
	}
}

static int
rift_s_create_constellation_tracker(struct rift_s_tracker *t,
                                    struct xrt_frame_context *xfctx,
                                    struct xrt_device_masks_sink *controller_masks)
{
	struct xrt_frame_sink *controller_sink = NULL;

	if (t_constellation_tracker_create(xfctx, &t->base, &t->constellation_calib, &t->controller_tracker,
	                                   &controller_sink, controller_masks) != 0) {
		RIFT_S_WARN("Failed to create Controller Tracker. Controllers will not be 6dof");
		return -1;
	}
	t->controller_sink = controller_sink;
	return 0;
}

void
rift_s_tracker_add_debug_ui(struct rift_s_tracker *t, void *root)
{
	u_var_add_gui_header(root, NULL, "Tracking");

	if (t->tracking.slam_enabled) {
		t->gui.switch_tracker_btn.cb = rift_s_tracker_switch_method_cb;
		t->gui.switch_tracker_btn.ptr = t;
		u_var_add_button(root, &t->gui.switch_tracker_btn, "Switch to 3DoF Tracking");
	}

	u_var_add_pose(root, &t->pose, "Tracked Pose");

	u_var_add_gui_header(root, NULL, "3DoF Tracking");
	m_imu_3dof_add_vars(&t->fusion.i3dof, root, "");

	u_var_add_gui_header(root, NULL, "SLAM Tracking");
	u_var_add_ro_text(root, t->gui.slam_status, "Tracker status");

	u_var_add_gui_header(root, NULL, "Hand Tracking");
	u_var_add_ro_text(root, t->gui.hand_status, "Tracker status");
}

/*!
 * Procedure to setup trackers: 3dof, SLAM and hand tracking.
 *
 * Determines which trackers to initialize
 *
 * @param xfctx the frame server that will own processing nodes
 * @param hmd_config HMD configuration and firmware info
 *
 * @return initialised tracker on success, NULL if creation fails
 */
struct rift_s_tracker *
rift_s_tracker_create(struct xrt_tracking_origin *origin,
                      struct xrt_frame_context *xfctx,
                      struct rift_s_hmd_config *hmd_config)
{
	struct rift_s_tracker *t = U_DEVICE_ALLOCATE(struct rift_s_tracker, U_DEVICE_ALLOC_TRACKING_NONE, 1, 0);
	if (t == NULL) {
		return NULL;
	}

	t->hmd_config = hmd_config;
	t->base.tracking_origin = origin;
	t->base.get_tracked_pose = rift_s_tracker_get_tracked_pose_imu;
	t->tune_generation = u_tune_restart_generation();
	t->picture_time_ns = (time_duration_ns)(u_tune_get(U_TUNE_PICTURE_TIME_MS) * (float)U_TIME_1MS_IN_NS);

	// Pose / state lock
	int ret = os_mutex_init(&t->mutex);
	if (ret != 0) {
		RIFT_S_ERROR("Failed to init mutex!");
		free(t);
		return NULL;
	}

	ret = os_mutex_init(&t->slam_mutex);
	if (ret != 0) {
		os_mutex_destroy(&t->mutex);
		free(t);
		return NULL;
	}
	rift_s_slam_guard_init(&t->slam_guard);
	t->slam_guard.require_relocalization = false; // Set from the saved map below; no map means a fresh world.
	t->world_command_id = os_monotonic_get_ns();
	// Nothing that was sent before this tracker existed is meant for it.
	char stale_command[1024];
	rift_s_world_control_path("command", stale_command, sizeof(stale_command));
	unlink(stale_command);

	// Compute IMU and camera device poses for get_tracked_pose relations
	math_pose_from_isometry(&hmd_config->imu_calibration.device_from_imu, &t->device_from_imu);

	struct xrt_pose device_from_left_cam;
	struct rift_s_camera_calibration *left_cam = &hmd_config->camera_calibration.cameras[RIFT_S_CAMERA_FRONT_LEFT];
	math_pose_from_isometry(&left_cam->device_from_camera, &device_from_left_cam);

	struct xrt_pose left_cam_from_device;
	math_pose_invert(&device_from_left_cam, &left_cam_from_device);
	math_pose_transform(&left_cam_from_device, &t->device_from_imu, &t->left_cam_from_imu);

	// Decide whether to initialize the SLAM tracker
	bool slam_wanted = debug_get_bool_option_rift_s_slam();
	bool slam_enabled = slam_supported && slam_wanted;

	// Decide whether to initialize the hand tracker
	bool hand_wanted = debug_get_bool_option_rift_s_handtracking();
	bool hand_enabled = hand_supported && hand_wanted;

	t->tracking.slam_enabled = slam_enabled;
	t->tracking.hand_enabled = hand_enabled;

	t->slam_over_3dof = slam_enabled; // We prefer SLAM over 3dof tracking if possible

	const char *slam_status = t->tracking.slam_enabled ? "Enabled"
	                          : !slam_wanted           ? "Disabled by the user (envvar set to false)"
	                          : !slam_supported        ? "Unavailable (not built)"
	                                                   : NULL;

	const char *hand_status = t->tracking.hand_enabled ? "Enabled"
	                          : !hand_wanted           ? "Disabled by the user (envvar set to false)"
	                          : !hand_supported        ? "Unavailable (not built)"
	                                                   : NULL;

	assert(slam_status != NULL && hand_status != NULL);

	(void)snprintf(t->gui.slam_status, sizeof(t->gui.slam_status), "%s", slam_status);
	(void)snprintf(t->gui.hand_status, sizeof(t->gui.hand_status), "%s", hand_status);

	// Initialize 3DoF tracker
	m_imu_3dof_init(&t->fusion.i3dof, M_IMU_3DOF_USE_GRAVITY_DUR_20MS | M_IMU_3DOF_ALIGN_FIRST_GRAVITY);
	m_relation_history_create(&t->fusion.history);

	t->pose.orientation.w = 1.0f; // All other values set to zero by U_DEVICE_ALLOCATE (which calls U_CALLOC)

	// Construct the stereo camera calibration for the front cameras
	t->stereo_calib = rift_s_create_stereo_camera_calib_rotated(&hmd_config->camera_calibration);
	rift_s_fill_slam_calibration(t, hmd_config);

	// Initialize the input sinks for the camera to send to

	// Initialize SLAM tracker
	struct xrt_slam_sinks *slam_sinks = NULL;
	if (t->tracking.slam_enabled) {
		slam_sinks = rift_s_create_slam_tracker(t, xfctx);
		if (slam_sinks == NULL) {
			RIFT_S_WARN("Unable to setup the SLAM tracker");
			rift_s_tracker_destroy(t);
			return NULL;
		}
	}

	// Initialize hand tracker
	struct xrt_slam_sinks *hand_sinks = NULL;
	struct xrt_device *hand_device = NULL;
	struct xrt_device_masks_sink *masks_sink = slam_sinks ? slam_sinks->hand_masks : NULL;
	if (t->tracking.hand_enabled) {
		int hand_status = rift_s_create_hand_tracker(t, xfctx, masks_sink, &hand_sinks, &hand_device);
		if (hand_status != 0 || hand_sinks == NULL || hand_device == NULL) {
			RIFT_S_WARN("Unable to setup the hand tracker");
			rift_s_tracker_destroy(t);
			return NULL;
		}
	}

	// Initialize controller constellation tracking
	rift_s_fill_constellation_calibration(t, hmd_config);

	// Head tracking must not follow points on the controllers and the hands that hold them: looking down, they
	// can be most of what the cameras see, and the view then moves with the hands.
	int constellation_status =
	    rift_s_create_constellation_tracker(t, xfctx, slam_sinks ? slam_sinks->controller_masks : NULL);
	if (constellation_status != 0) {
		RIFT_S_WARN("Unable to setup the controller constellation tracker");
		rift_s_tracker_destroy(t);
		return NULL;
	}

	// Setup sinks depending on tracking configuration
	struct xrt_slam_sinks entry_sinks = {0};
	if (slam_enabled && hand_enabled) {
		struct xrt_frame_sink *entry_cam0_sink = NULL;
		struct xrt_frame_sink *entry_cam1_sink = NULL;

		u_sink_split_create(xfctx, slam_sinks->cams[0], hand_sinks->cams[0], &entry_cam0_sink);
		u_sink_split_create(xfctx, slam_sinks->cams[1], hand_sinks->cams[1], &entry_cam1_sink);

		entry_sinks = *slam_sinks;
		entry_sinks.cams[0] = entry_cam0_sink;
		entry_sinks.cams[1] = entry_cam1_sink;
	} else if (slam_enabled) {
		entry_sinks = *slam_sinks;
	} else if (hand_enabled) {
		entry_sinks = *hand_sinks;
	} else {
		entry_sinks = (struct xrt_slam_sinks){0};
	}

	t->base.camera = rift_s_passthrough_create(&hmd_config->camera_calibration);
	t->slam_sinks = entry_sinks;
	t->handtracker = hand_device;
	struct rift_s_world_anchor_config world_config = {.camera_count = RIFT_S_CAMERA_COUNT,
	                                                  .require_boundary = true};
	struct xrt_pose imu_from_device;
	math_pose_invert(&t->device_from_imu, &imu_from_device);
	for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++) {
		world_config.camera[eye] = hmd_config->camera_calibration.cameras[CAM_IDX_TO_ID[eye]];
		struct xrt_pose device_from_camera;
		math_pose_from_isometry(&world_config.camera[eye].device_from_camera, &device_from_camera);
		math_pose_transform(&imu_from_device, &device_from_camera, &world_config.imu_from_camera[eye]);
	}
	char map_path[1024];
	const char *bench = getenv("MONADO_STEAMVR_BENCH");
	const char *bench_map = getenv("RIFT_S_WORLD_BENCH_MAP");
	if (bench && strcmp(bench, "1") == 0 && bench_map && bench_map[0] == '/') {
		// Offline test maps use their capture's SLAM gauge, independent of the live boundary.
		world_config.require_boundary = false;
		t->world_anchor = rift_s_world_anchor_create(&world_config, bench_map);
		RIFT_S_INFO("World bench map override active");
	} else if (u_file_get_path_in_config_dir("rift-s-world.bin", map_path, sizeof(map_path)) > 0) {
		t->world_anchor = rift_s_world_anchor_create(&world_config, map_path);
	}
	t->world_map_available = rift_s_world_anchor_has_map(t->world_anchor);
	t->slam_guard.require_relocalization =
	    t->world_map_available || rift_s_world_anchor_has_boundary(t->world_anchor);
	wait_for_first_room(t);
#ifdef XRT_OS_WINDOWS
	t->room_share = rift_s_room_share_open();
#endif
	rift_s_tracking_status_init(&t->health_status);
	float gyro_size = 0, gyro_size_sure = 0.01f;
	char gyro_size_path[1024];
	if (u_file_get_path_in_config_dir(GYRO_SIZE_FILE, gyro_size_path, sizeof(gyro_size_path)) > 0 &&
	    rift_s_gyro_size_load(gyro_size_path, &gyro_size, &gyro_size_sure)) {
		RIFT_S_INFO("Gyroscope: the last session learned %+.2f %% more turning, +-%.2f", gyro_size * 100,
		            gyro_size_sure * 100);
	}
	rift_s_gyro_size_init(&t->gyro_size, gyro_size, gyro_size_sure);
	t->gyro_size_saved = gyro_size;
	xrt_atomic_s32_store(&t->light, -1);
	if (t->world_anchor && os_thread_helper_init(&t->world_thread) == 0) {
		t->world_thread_initialized = true;
		if (os_thread_helper_start(&t->world_thread, rift_s_world_thread, t) != 0) {
			os_thread_helper_destroy(&t->world_thread);
			t->world_thread_initialized = false;
		}
	}
	RIFT_S_INFO("World worker started=%d map_available=%d require_relocalization=%d", t->world_thread_initialized,
	            t->world_map_available, t->slam_guard.require_relocalization);
	if (t->slam_guard.require_relocalization && !t->world_map_available)
		RIFT_S_WARN("Saved boundary has no compatible visual map; room setup is required to replace its frame");

	return t;
}

void
rift_s_tracker_stop(struct rift_s_tracker *t)
{
	// Drain an in-flight camera submission and prevent subsequent callbacks from queuing work.
	os_mutex_lock(&t->slam_mutex);
	os_mutex_lock(&t->mutex);
	t->ready_for_data = false;
	os_mutex_unlock(&t->mutex);
	os_mutex_unlock(&t->slam_mutex);

	rift_s_recording_finish(t);
	if (t->world_thread_initialized)
		os_thread_helper_stop_and_wait(&t->world_thread);
	for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++)
		xrt_frame_reference(&t->world_frames[eye], NULL);
}

void
rift_s_tracker_device_lost(struct rift_s_tracker *t)
{
	if (t == NULL) {
		return;
	}

	// Drain an in-flight camera submission and prevent subsequent callbacks from queuing work.
	// pause_slam_locked() is the existing standby/timeout restart path: it holds the last pose and
	// marks a SLAM restart pending. Force the pending flag so a loss without a prior camera arrival
	// still recreates the session on the first fresh frame after reconnect.
	os_mutex_lock(&t->slam_mutex);
	os_mutex_lock(&t->mutex);
	t->ready_for_data = false;
	t->slam_guard.room_continuous = false;
	t->room_wait = t->room_first = false;
	if (t->tune_wait) {
		// The menu gets its answer.
		t->tune_wait = t->tune_unsettled = false;
		u_tune_report(t->tune_generation, U_TUNE_INTERRUPTED);
	}
	pause_slam_locked(t);
	request_slam_restart_locked(t, "usb_reconnect", RIFT_S_SLAM_GUARD_OK);
	// The reconnected device restarts its counters: drop the clock map and all device-epoch state so
	// the first post-reconnect IMU/frame is not rejected as backward or misaligned.
	t->have_hw2mono = false;
	t->valid_clock_observations = 0;
	t->hw2mono = 0;
	rift_s_clock_reset(&t->clock);
	t->camera_ts_offset = 0;
	t->last_frame_time = 0;
	t->last_camera_arrival_ns = 0;
	t->fusion.last_imu_timestamp_ns = 0;
	t->fusion.last_imu_local_timestamp_ns = 0;
	t->fusion.last_angular_velocity = (struct xrt_vec3){0, 0, 0};
	m_imu_3dof_reset(&t->fusion.i3dof);
	if (t->fusion.history != NULL) {
		m_relation_history_clear(t->fusion.history);
	}
	// New device session: stale SLAM samples and in-flight worker results must not publish.
	// The bump makes a worker that captured the old generation fail its generation match below.
	t->slam_generation++;
	t->slam_min_sample_ns = os_monotonic_get_ns();
	t->slam_guard.world_valid = false;
	t->slam_guard.boundary_confirmed = false;
	t->slam_guard.world_transition = false;
	// Invalidate the world candidate; the saved map/anchor and setup flags are preserved for
	// relocalization after the pending restart recreates the SLAM session.
	t->world_confirmations = 0;
	t->world_candidate_generation = t->slam_generation;
	t->world_candidate_ns = 0;
	t->world_last_verify_ns = 0;
	os_mutex_unlock(&t->mutex);
	// Release backend-owned camera buffers immediately even while off-head. The
	// next fresh frame uses the existing restart path if recreation is unavailable.
#ifdef XRT_FEATURE_SLAM
	if (t->tracking.slam != NULL && t->tracking.slam->restart != NULL &&
	    t->tracking.slam->restart(t->tracking.slam) == 0) {
		os_mutex_lock(&t->mutex);
		t->slam_restart_pending = false;
		t->feature_gate = (struct rift_s_slam_feature_gate){0};
		rift_s_slam_guard_backend_started(&t->slam_guard, os_monotonic_get_ns());
		os_mutex_unlock(&t->mutex);
		RIFT_S_INFO("SLAM session recreated after USB loss");
	}
#endif
	os_mutex_unlock(&t->slam_mutex);

	// Join without holding tracker locks: the worker blocks on mutex while draining, so holding it
	// across the join would deadlock. stop_and_wait is idempotent, so a repeated loss is safe.
	if (t->world_thread_initialized) {
		os_thread_helper_stop_and_wait(&t->world_thread);
	}

	// Drop queued frames so reconnect starts from fresh captures. No new queues can appear: the
	// ready_for_data=false above was set under slam_mutex, draining the in-flight camera submission,
	// and every ingestion path (SLAM, IMU, controller) drops while !ready_for_data. The passthrough
	// pointer stays stable and the SLAM/constellation xfctx nodes stay retained for the parent.
	for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++) {
		xrt_frame_reference(&t->world_frames[eye], NULL);
	}
	os_mutex_lock(&t->mutex);
	t->world_last_queued_ns = 0;
	t->world_confirmations = 0;
	t->world_candidate_ns = 0;
	os_mutex_unlock(&t->mutex);

	RIFT_S_INFO("Tracking device lost; world worker joined, SLAM restart pending");
}

void
rift_s_tracker_destroy(struct rift_s_tracker *t)
{
	rift_s_tracker_stop(t);
	if (t->world_thread_initialized)
		os_thread_helper_destroy(&t->world_thread);
	rift_s_world_anchor_destroy(t->world_anchor);
	rift_s_passthrough_destroy(t->base.camera);
	t_stereo_camera_calibration_reference(&t->stereo_calib, NULL);

	m_imu_3dof_close(&t->fusion.i3dof);
	m_relation_history_destroy(&t->fusion.history);
	os_mutex_destroy(&t->slam_mutex);
	os_mutex_destroy(&t->mutex);
}

struct xrt_slam_sinks *
rift_s_tracker_get_slam_sinks(struct rift_s_tracker *t)
{
	return &t->in_slam_sinks;
}

struct xrt_device *
rift_s_tracker_get_hand_tracking_device(struct rift_s_tracker *t)
{
	return t->handtracker;
}

void
rift_s_tracker_clock_update(struct rift_s_tracker *t, uint64_t device_timestamp_ns, timepoint_ns local_timestamp_ns)
{
	os_mutex_lock(&t->mutex);
	time_duration_ns jump_ns = rift_s_clock_push(&t->clock, device_timestamp_ns, local_timestamp_ns);
	t->hw2mono = u_tune_on(U_TUNE_STEADY_CLOCK) ? t->clock.offset_ns : t->clock.average_ns;

	if (!t->have_hw2mono) {
		/* At startup, Rift S can send old data that throws off
		 * our clock estimation and confuses the SLAM tracker into
		 * not consuming data correctly. This code tries to
		 * ensure the clock has stabilised before uncorking
		 * the SLAM + IMU processing */
		t->valid_clock_observations = jump_ns == 0 ? t->valid_clock_observations + 1 : 0;
		if (t->valid_clock_observations > 500) {
			RIFT_S_INFO("HMD device to local clock map stabilised");
			t->have_hw2mono = true;
		}
	} else if (jump_ns != 0) {
		RIFT_S_WARN("HMD device to local clock map jumped by %.1f ms", (double)jump_ns / U_TIME_1MS_IN_NS);
	}
	os_mutex_unlock(&t->mutex);
}

//! Camera specific logic for clock conversion
static void
clock_hw2mono_get(struct rift_s_tracker *t, uint64_t device_ts, timepoint_ns *out)
{
	*out = t->hw2mono + device_ts;
}

/* Three missing 30 Hz SLAM frames are enough to stop submitting IMU before
 * Basalt's bounded IMU queue fills. Caller holds mutex. */
#define RIFT_S_CAMERA_TIMEOUT_NS (100 * U_TIME_1MS_IN_NS)

static void
pause_slam_locked(struct rift_s_tracker *t)
{
	if (t->slam_paused) {
		return;
	}
	t->slam_paused = true;
	if (t->last_camera_arrival_ns != 0) {
		request_slam_restart_locked(t, t->standby ? "standby" : "camera_timeout", RIFT_S_SLAM_GUARD_OK);
	}
	// SLAM is realigned onto the held pose once it is consistent again.
	rift_s_slam_guard_suspend(&t->slam_guard);
	t->world_confirmations = 0;
	t->world_last_verify_ns = 0;
	RIFT_S_INFO("Head tracking paused (%s); holding last pose", t->standby ? "standby" : "camera timeout");
}

static void
check_camera_timeout_locked(struct rift_s_tracker *t, timepoint_ns now_ns)
{
	if (t->standby ||
	    (t->last_camera_arrival_ns != 0 && now_ns - t->last_camera_arrival_ns > RIFT_S_CAMERA_TIMEOUT_NS)) {
		pause_slam_locked(t);
	}
}

/* Up to this age the motion sensor carries a SLAM sample on to now, which is off by a few centimetres at most. Freezing
 * the place of a moving head is worse. */
#define RIFT_S_SLAM_SAMPLE_MAX_AGE_NS (600 * U_TIME_1MS_IN_NS)

/* A backend that lacks processor time works through its queue, and every sample stays half a second late for as long as
 * new frames keep the queue full. When the newest sample is this far behind the newest frame that SLAM got, frames are left
 * out until it has caught up. Compared with the newest frame of all, SLAM would still get none after its queue is empty.
 * In a simulation on too slow a processor that made the gaps about twice as long and the poses later. */
#define RIFT_S_SLAM_BACKLOG_NS (100 * U_TIME_1MS_IN_NS)

//! Whether SLAM is so far behind that it should not get this frame. Caller holds mutex.
static bool
slam_is_behind_locked(const struct rift_s_tracker *t, timepoint_ns now_ns)
{
	// Only for a session that delivers. One that starts, or has stopped, needs the frames.
	return t->slam_newest_sample_ns >= t->slam_min_sample_ns && t->slam_newest_sample_ns != 0 &&
	       now_ns - t->slam_sample_arrived_ns < 200 * U_TIME_1MS_IN_NS &&
	       t->slam_given_ns - t->slam_newest_sample_ns > RIFT_S_SLAM_BACKLOG_NS;
}

//! How long head tracking goes on when the headset is off-head, if it knows where it is.
DEBUG_GET_ONCE_NUM_OPTION(rift_s_off_head_tracking_s, "RIFT_S_OFF_HEAD_TRACKING_S", 300)

//! Off-head, tracking that has not recognised the room for this long may have drifted, and nobody would notice.
#define RIFT_S_OFF_HEAD_UNSEEN_NS (60LL * U_TIME_1S_IN_NS)

//! Two votes instead of three recognise the room only this close to the last known place of the head.
#define RIFT_S_ROOM_WAIT_NEAR_M 1.5f

//! How long the room may take to be recognised after waking before the head is shown at a guessed place.
#define RIFT_S_ROOM_WAIT_NS (10LL * U_TIME_1S_IN_NS)

//! The same after the start, once the headset is worn. A game is covered meanwhile, see ovrd_cover.hpp.
DEBUG_GET_ONCE_NUM_OPTION(rift_s_start_wait_s, "RIFT_S_START_WAIT_S", 20)

//! The same after new values were applied in the menu. Then the last good ones come back and get the same time. Both
//! together have to be shorter than the 30 s after which the cover over the view gives up.
#define RIFT_S_TUNE_WAIT_NS (13LL * U_TIME_1S_IN_NS)

//! How long the head must have had its place without a break before new values count as settled.
#define RIFT_S_TUNE_SETTLED_NS (1500LL * U_TIME_1MS_IN_NS)

static time_duration_ns
room_wait_ns(const struct rift_s_tracker *t)
{
	if (t->tune_wait || t->tune_unsettled) {
		return RIFT_S_TUNE_WAIT_NS;
	}
	return t->room_first ? (int64_t)debug_get_num_option_rift_s_start_wait_s() * U_TIME_1S_IN_NS
	                     : RIFT_S_ROOM_WAIT_NS;
}

//! Off-head, how long tracking may take to find its place again. Taking the headset off often covers the cameras.
#define RIFT_S_OFF_HEAD_LOST_NS (20LL * U_TIME_1S_IN_NS)

//! The guard keeps the confirmation of the room until the first camera frame after a restart.
static bool
place_confirmed_locked(const struct rift_s_tracker *t)
{
	return !t->slam_paused && !t->slam_restart_pending && !t->feature_gate.lost &&
	       t->slam_guard.state == RIFT_S_SLAM_GUARD_TRACKING && t->slam_guard.boundary_confirmed;
}

//! Tracking has a place in the recognised room now, so nothing is lost by going on off-head.
static bool
knows_its_place_locked(const struct rift_s_tracker *t)
{
	return t->tracking.slam_enabled && t->slam_over_3dof && !t->world_setup && place_confirmed_locked(t);
}

//! Tell other programs about new corrections of the published frame. Caller holds mutex, so no pose is ahead of it.
void
rift_s_tracker_tell_room_moves(struct rift_s_tracker *t)
{
	const struct rift_s_room_shift *now = &t->slam_guard.room_shift;
	if (now->count == t->room_shift_seen.count) {
		return;
	}
	struct xrt_pose before = t->room_shift_seen.count == 0 ? (struct xrt_pose)XRT_POSE_IDENTITY : t->room_shift_seen.pose;
	t->room_shift_seen = *now;
	if (now->slow) {
		return;
	}
	struct xrt_pose inverse, step, sum;
	math_pose_invert(&before, &inverse);
	math_pose_transform(&now->pose, &inverse, &step);
	if (t->room_told.orientation.w == 0 && t->room_told.orientation.y == 0) {
		t->room_told = (struct xrt_pose)XRT_POSE_IDENTITY;
	}
	math_pose_transform(&step, &t->room_told, &sum);
	rift_s_slam_guard_yaw_of(&sum.orientation, &sum.orientation);
	t->room_told = sum;
#ifdef XRT_OS_WINDOWS
	if (t->room_share != NULL) {
		const struct rift_s_room_moves moves = {
		    .count = t->room_share->moves.count + 1,
		    .turn_y = sum.orientation.y,
		    .turn_w = sum.orientation.w,
		    .x = sum.position.x,
		    .y = sum.position.y,
		    .z = sum.position.z,
		};
		rift_s_room_share_write(t->room_share, &moves);
	}
#endif
}

//! Hold the last place of the head in the known room until the room is recognised again. Caller holds mutex.
static void
wait_for_room_locked(struct rift_s_tracker *t)
{
	if (!t->room_wait && t->slam_guard.room_continuous && !t->world_alignment_changed &&
	    t->have_published_imu_pose) {
		t->room_wait = true;
		t->room_wait_position = t->published_imu_pose.position;
		t->room_wait_until_ns = 0;
	}
}

//! Before the threads start: with a saved room, the head has no place before head tracking runs.
static void
wait_for_first_room(struct rift_s_tracker *t)
{
	if (!t->world_map_available || !t->tracking.slam_enabled || debug_get_num_option_rift_s_start_wait_s() <= 0) {
		return;
	}
	t->room_wait = t->room_first = t->room_unseen = true;
	t->room_wait_until_ns = 0; // Begins when the headset is worn.
	t->room_wait_position = rift_s_slam_guard_no_pose_position(
	    t->base.tracking_origin != NULL ? t->base.tracking_origin->initial_offset.position.y : 0.0f);
}

//! Off-head: rest when tracking lost its place or the time is over. Caller holds mutex.
static void
check_off_head_locked(struct rift_s_tracker *t, timepoint_ns now_ns)
{
	// A recording has steps in which the headset lies on the table and must go on tracking.
	if (t->standby || t->off_head_since_ns == 0 || t->recording) {
		return;
	}
	timepoint_ns seen_ns = t->world_agreed_ns > t->off_head_since_ns ? t->world_agreed_ns : t->off_head_since_ns;
	bool knows = knows_its_place_locked(t);
	bool unseen = knows && now_ns - seen_ns >= RIFT_S_OFF_HEAD_UNSEEN_NS;
	bool over = now_ns - t->off_head_since_ns >=
	            (int64_t)debug_get_num_option_rift_s_off_head_tracking_s() * U_TIME_1S_IN_NS;
	if (knows) {
		t->off_head_lost_ns = 0;
	} else if (t->off_head_lost_ns == 0) {
		t->off_head_lost_ns = now_ns;
	}
	if (!over && !unseen) {
		if (knows) {
			return;
		}
		if (t->tracking.slam_enabled && t->slam_over_3dof && !t->world_setup) {
			wait_for_room_locked(t);
			if (t->room_wait && now_ns - t->off_head_lost_ns < RIFT_S_OFF_HEAD_LOST_NS) {
				return;
			}
		}
	}
	t->standby = true;
	t->world_last_verify_ns = 0;
	t->world_confirmations = 0;
	// The head was in the known room until now, so its last place there is the best guess when it wakes.
	wait_for_room_locked(t);
	t->slam_guard.room_continuous = false;
	RIFT_S_INFO("Off-head for %.0f s, %s; room was %sknown", (now_ns - t->off_head_since_ns) / 1e9,
	            over     ? "head tracking rests now"
	            : unseen ? "the room was not recognised for a while, so head tracking rests"
	                     : "head tracking lost its place and rests",
	            t->room_wait && !t->room_first ? "" : "not ");
	pause_slam_locked(t);
}

//! After new values were applied: wait until head tracking has settled with them. Caller holds mutex.
static bool
waits_for_tuning_locked(struct rift_s_tracker *t, timepoint_ns now_ns)
{
	bool placed = t->world_map_available && !t->world_setup
	                  ? place_confirmed_locked(t)
	                  : !t->slam_paused && !t->slam_restart_pending && !t->feature_gate.lost &&
	                        t->slam_guard.state == RIFT_S_SLAM_GUARD_TRACKING;
	if (t->off_head_since_ns != 0) {
		// Nobody waits, and the cameras may see little.
		t->room_wait_until_ns = now_ns + RIFT_S_TUNE_WAIT_NS;
	}
	if (!placed) {
		t->tune_placed_ns = 0;
	} else if (t->tune_placed_ns == 0) {
		t->tune_placed_ns = now_ns;
	}
	if (placed && now_ns - t->tune_placed_ns >= RIFT_S_TUNE_SETTLED_NS) {
		RIFT_S_INFO("Head tracking settled with the new values after %.1f s", (now_ns - t->tune_since_ns) / 1e9);
		t->tune_wait = t->tune_unsettled = false;
		t->room_wait = t->room_first = false;
		u_tune_report(t->tune_generation, U_TUNE_SETTLED);
		return false;
	}
	if (t->room_wait_until_ns == 0 || now_ns < t->room_wait_until_ns + (placed ? RIFT_S_TUNE_SETTLED_NS : 0)) {
		return true;
	}
	RIFT_S_WARN("Head tracking did not settle with the new values within %.0f s", RIFT_S_TUNE_WAIT_NS / 1e9);
	t->tune_wait = false;
	u_tune_report(t->tune_generation, U_TUNE_NOT_SETTLED);
	// The first time the last good values follow within a second, and the head keeps its place until then. If they
	// don't settle either, it is shown at a guessed place, as after waking.
	t->tune_unsettled = !t->tune_unsettled;
	t->room_wait_until_ns = t->tune_unsettled ? now_ns + RIFT_S_TUNE_WAIT_NS : now_ns;
	return true;
}

//! After waking: show the head at its last place until the room is recognised, but not for long. Holds mutex.
static bool
waits_for_room_locked(struct rift_s_tracker *t, timepoint_ns now_ns)
{
	if (!t->room_wait || t->standby) {
		return false;
	}
	if (t->tune_wait) {
		return waits_for_tuning_locked(t, now_ns);
	}
	if (place_confirmed_locked(t) || t->world_setup || !t->world_map_available) {
		if (t->room_first) {
			RIFT_S_INFO("The place of the head in the room is known, first time since the start");
		}
		t->room_wait = t->room_first = false;
	} else if (t->room_wait_until_ns != 0 && now_ns >= t->room_wait_until_ns) {
		RIFT_S_WARN("Room not recognised within %.0f s after %s; the place of the head is a guess until then",
		            room_wait_ns(t) / 1e9, t->room_first ? "the start" : "waking");
		t->room_wait = t->room_first = t->tune_unsettled = false;
		// The saved bounds do not belong to the guessed place that is shown from here on.
		t->world_alignment_changed = true;
	}
	return t->room_wait;
}

void
rift_s_tracker_set_worn(struct rift_s_tracker *t, bool worn)
{
	timepoint_ns now_ns = os_monotonic_get_ns();
	os_mutex_lock(&t->mutex);
	if (!worn) {
		if (t->off_head_since_ns == 0) {
			t->off_head_since_ns = now_ns;
			t->off_head_lost_ns = 0;
			if (knows_its_place_locked(t)) {
				RIFT_S_INFO("Headset taken off; head tracking goes on");
			}
		}
		check_off_head_locked(t, now_ns);
	} else if (t->off_head_since_ns != 0) {
		double off_s = (now_ns - t->off_head_since_ns) / 1e9;
		t->off_head_since_ns = 0;
		// It may have been carried around, so look at the room at once.
		t->world_last_verify_ns = 0;
		t->world_confirmations = 0;
		t->room_wait_until_ns = now_ns + room_wait_ns(t);
		if (t->standby) {
			t->standby = false;
			RIFT_S_INFO("Headset awake; waiting for fresh camera frames");
		} else {
			RIFT_S_INFO("Headset worn again after %.1f s; head tracking went on%s", off_s,
			            t->room_wait ? " and looks for the room" : "");
		}
	} else if (t->room_wait && t->room_wait_until_ns == 0) {
		// Worn since before the start.
		t->room_wait_until_ns = now_ns + room_wait_ns(t);
	}
	os_mutex_unlock(&t->mutex);
}

//! Caller holds mutex.
static void
queue_imu_locked(struct rift_s_tracker *t, const struct xrt_imu_sample *sample, uint64_t generation)
{
	if (t->imu_queue.count == RIFT_S_IMU_QUEUE_SIZE) {
		t->imu_queue.first = (t->imu_queue.first + 1) % RIFT_S_IMU_QUEUE_SIZE;
		t->imu_queue.count--;
		t->imu_queue.lost++;
	}
	uint32_t i = (t->imu_queue.first + t->imu_queue.count) % RIFT_S_IMU_QUEUE_SIZE;
	t->imu_queue.samples[i] = *sample;
	t->imu_queue.generations[i] = generation;
	t->imu_queue.count++;
	t->imu_queue.longest = MAX(t->imu_queue.longest, t->imu_queue.count);
}

//! Hand every waiting motion sensor sample to SLAM, in order. Caller holds slam_mutex, not mutex.
static void
send_queued_imu(struct rift_s_tracker *t)
{
	while (true) {
		struct xrt_imu_sample sample;
		os_mutex_lock(&t->mutex);
		if (t->imu_queue.count == 0) {
			os_mutex_unlock(&t->mutex);
			return;
		}
		uint32_t i = t->imu_queue.first;
		sample = t->imu_queue.samples[i];
		// A delayed old-generation IMU must never enter the replacement backend.
		bool submit = !t->standby && !t->slam_paused && t->imu_queue.generations[i] == t->slam_generation;
		t->imu_queue.first = (i + 1) % RIFT_S_IMU_QUEUE_SIZE;
		t->imu_queue.count--;
		os_mutex_unlock(&t->mutex);

		if (submit && t->slam_sinks.imu) {
			xrt_sink_push_imu(t->slam_sinks.imu, &sample);
		}
	}
}

void
rift_s_tracker_imu_update(struct rift_s_tracker *t,
                          uint64_t device_timestamp_ns,
                          const struct xrt_vec3 *accel,
                          const struct xrt_vec3 *factory_gyro)
{
	os_mutex_lock(&t->mutex);

	check_camera_timeout_locked(t, os_monotonic_get_ns());
	check_off_head_locked(t, os_monotonic_get_ns());

	/* Ignore packets before we're ready and clock is stable */
	if (!t->ready_for_data || !t->have_hw2mono || t->last_frame_time == 0) {
		os_mutex_unlock(&t->mutex);
		return;
	}

	/* Get the smoothed monotonic time estimate for this IMU sample */
	timepoint_ns local_timestamp_ns;

	clock_hw2mono_get(t, device_timestamp_ns, &local_timestamp_ns);

	rift_s_gyro_size_imu(&t->gyro_size, local_timestamp_ns, factory_gyro);
	struct xrt_vec3 right_size = *factory_gyro;
	if (u_tune_on(U_TUNE_GYRO_LEARNED)) {
		math_vec3_scalar_mul(1.0f + t->gyro_size.now, &right_size);
	}
	const struct xrt_vec3 *gyro = &right_size;

	if (t->fusion.last_imu_local_timestamp_ns != 0 && local_timestamp_ns < t->fusion.last_imu_local_timestamp_ns) {
		RIFT_S_WARN("IMU time went backward by %" PRId64 " ns",
		            local_timestamp_ns - t->fusion.last_imu_local_timestamp_ns);
	} else {
		m_imu_3dof_update(&t->fusion.i3dof, local_timestamp_ns, accel, gyro);
	}

	RIFT_S_TRACE("IMU timestamp %" PRIu64 " (dt %f) hw2mono local ts %" PRIu64 " (dt %f) offset %" PRId64,
	             device_timestamp_ns,
	             (double)(device_timestamp_ns - t->fusion.last_imu_timestamp_ns) / 1000000000.0, local_timestamp_ns,
	             (double)(local_timestamp_ns - t->fusion.last_imu_local_timestamp_ns) / 1000000000.0, t->hw2mono);

	if (local_timestamp_ns / U_TIME_1S_IN_NS != t->fusion.last_imu_local_timestamp_ns / U_TIME_1S_IN_NS) {
		RIFT_S_TRACE("HMD IMU accel=%f,%f,%f fusion=%f,%f,%f,%f", accel->x, accel->y, accel->z,
		             t->fusion.i3dof.rot.x, t->fusion.i3dof.rot.y, t->fusion.i3dof.rot.z,
		             t->fusion.i3dof.rot.w);
	}

	uint64_t sample_generation = t->slam_generation;
	t->fusion.last_angular_velocity = *gyro;
	t->fusion.last_imu_timestamp_ns = device_timestamp_ns;
	t->fusion.last_imu_local_timestamp_ns = local_timestamp_ns;

	t->pose.orientation = t->fusion.i3dof.rot;
	struct xrt_space_relation fusion_relation = XRT_SPACE_RELATION_ZERO;
	fusion_relation.pose.orientation = t->pose.orientation;
	math_quat_rotate_derivative(&t->pose.orientation, gyro, &fusion_relation.angular_velocity);
	fusion_relation.relation_flags = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
	                                 XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
	                                 XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT;
	if (t->fusion.history) m_relation_history_push(t->fusion.history, &fusion_relation, local_timestamp_ns);

	if (!t->standby && !t->slam_paused) {
		struct xrt_imu_sample sample = {
		    .timestamp_ns = local_timestamp_ns,
		    .accel_m_s2 = {accel->x, accel->y, accel->z},
		    .gyro_rad_secs = {gyro->x, gyro->y, gyro->z},
		};
		queue_imu_locked(t, &sample, sample_generation);
	}
	os_mutex_unlock(&t->mutex);

	// While the camera thread hands over pictures or replaces the session the samples wait: it sends them on when it
	// is done. Do not stall HID ingestion for it.
	if (os_mutex_trylock(&t->slam_mutex) != 0) {
		if (!u_tune_on(U_TUNE_ALL_SAMPLES)) {
			// As it was once, to compare.
			os_mutex_lock(&t->mutex);
			t->imu_queue.count = 0;
			os_mutex_unlock(&t->mutex);
		}
		return;
	}
	send_queued_imu(t);
	os_mutex_unlock(&t->slam_mutex);
}

#define UPPER_32BITS(x) ((x) & 0xffffffff00000000ULL)

// Called with tracker mutex held
static timepoint_ns
raw_frame_ts_to_mono_ts(struct rift_s_tracker *t, uint64_t frame_ts_ns)
{
	timepoint_ns frame_time;

	/* Ensure the input timestamp is within 32-bits of the IMU
	 * time, because the timestamps are reported and extended to 64-bits
	 * separately and can end up in different epochs */
	uint64_t adj_frame_ts_ns = frame_ts_ns + t->camera_ts_offset;
	int64_t frame_to_imu_uS = (adj_frame_ts_ns / 1000 - t->fusion.last_imu_timestamp_ns / 1000);

	if (frame_to_imu_uS < -(int64_t)(1ULL << 31) || frame_to_imu_uS > (int64_t)(1ULL << 31)) {
		t->camera_ts_offset =
		    (UPPER_32BITS(t->fusion.last_imu_timestamp_ns / 1000) - UPPER_32BITS(frame_ts_ns / 1000)) * 1000;
		RIFT_S_DEBUG("Applying epoch offset to frame times of %" PRId64 " (frame->imu was %" PRId64 " µS)",
		             t->camera_ts_offset, frame_to_imu_uS);
	}
	frame_ts_ns += t->camera_ts_offset;

	clock_hw2mono_get(t, frame_ts_ns, &frame_time);
	return frame_time;
}

//! Take over changed settings that head tracking starts again for. Caller holds mutex.
static void
apply_tuning_locked(struct rift_s_tracker *t)
{
	uint32_t generation = u_tune_restart_generation();
	if (t->tune_generation == generation) {
		return;
	}
	t->tune_generation = generation;
	t->picture_time_ns = (time_duration_ns)(u_tune_get(U_TUNE_PICTURE_TIME_MS) * (float)U_TIME_1MS_IN_NS);
#ifdef XRT_FEATURE_SLAM
	if (t->tracking.slam != NULL) {
		const struct xrt_vec3 offset = sensor_offset();
		t_slam_set_sensor_offset(t->tracking.slam, &offset);
		set_basalt_options(t);
	}
#endif
	timepoint_ns now_ns = os_monotonic_get_ns();
	request_slam_restart_locked(t, "tuning", RIFT_S_SLAM_GUARD_OK);
	if (!t->tracking.slam_enabled || !t->slam_over_3dof) {
		u_tune_report(generation, U_TUNE_SETTLED);
		return;
	}
	rift_s_slam_guard_suspend(&t->slam_guard);
	t->world_confirmations = 0;
	t->world_last_verify_ns = 0;
	// The view is covered and the head keeps its place until the new session knows where it is, so nothing jumps.
	if (!t->room_wait && t->have_published_imu_pose) {
		t->room_wait_position = t->published_imu_pose.position;
	} else if (!t->room_wait) {
		t->room_wait_position = rift_s_slam_guard_no_pose_position(
		    t->base.tracking_origin != NULL ? t->base.tracking_origin->initial_offset.position.y : 0.0f);
	}
	t->room_wait = true;
	t->tune_wait = true;
	t->tune_since_ns = now_ns;
	t->tune_placed_ns = 0;
	t->room_wait_until_ns = t->off_head_since_ns == 0 ? now_ns + RIFT_S_TUNE_WAIT_NS : 0;
}

void
rift_s_tracker_push_slam_frames(struct rift_s_tracker *t,
                                uint64_t frame_ts_ns,
                                struct xrt_frame *frames[RIFT_S_CAMERA_COUNT])
{
	os_mutex_lock(&t->slam_mutex);
	os_mutex_lock(&t->mutex);

	/* Ignore packets before we're ready, and drop any frames before we have IMU */
	if (!t->ready_for_data || !t->have_hw2mono) {
		os_mutex_unlock(&t->mutex);
		os_mutex_unlock(&t->slam_mutex);
		return;
	}

	apply_tuning_locked(t);
	timepoint_ns now_ns = os_monotonic_get_ns();
	timepoint_ns frame_mono_ns = raw_frame_ts_to_mono_ts(t, frame_ts_ns) + t->picture_time_ns;
	if (t->last_frame_time - frame_mono_ns > (timepoint_ns)U_TIME_1S_IN_NS) {
		/* A clock discontinuity, not jitter. At startup IMU samples are ignored until the
		 * first frame is accepted, so the first frame's epoch offset is computed without
		 * IMU time; when the IMU clock is a 2^32 us epoch ahead that frame maps far into
		 * the past (or before 0). Rejecting it would keep last_frame_time at 0, keep IMU
		 * ignored and the epoch uncorrected, so every later frame would be rejected too. */
		RIFT_S_WARN("Camera clock discontinuity of %" PRId64 " ns; resyncing frame time",
		            frame_mono_ns - t->last_frame_time);
	} else if (frame_mono_ns < t->last_frame_time) {
		RIFT_S_WARN("Camera frame time went backward by %" PRId64 " ns", frame_mono_ns - t->last_frame_time);
		os_mutex_unlock(&t->mutex);
		os_mutex_unlock(&t->slam_mutex);
		return;
	}
	RIFT_S_TRACE("SLAM frame timestamp %" PRIu64 " local %" PRIu64, frame_ts_ns, frame_mono_ns);
	t->last_frame_time = frame_mono_ns;

	/* Queued pre-standby frames must not wake tracking. */
	bool fresh =
	    now_ns - frame_mono_ns <= RIFT_S_CAMERA_TIMEOUT_NS && frame_mono_ns - now_ns <= RIFT_S_CAMERA_TIMEOUT_NS;
	bool submit = fresh && !t->standby;
	bool restart = submit && t->tracking.slam_enabled && t->slam_restart_pending;
	if (restart) {
		t->slam_generation++;
		t->world_confirmations = 0;
		t->world_last_verify_ns = 0;
		t->slam_min_sample_ns = frame_mono_ns;
		t->slam_guard.world_valid = false;
		t->slam_guard.boundary_confirmed = false;
		t->slam_guard.world_transition = false;
	}
	os_mutex_unlock(&t->mutex);

	for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
		frames[i]->timestamp = frame_mono_ns;
	}
	rift_s_passthrough_push(t->base.camera, frames[0], frames[1]);
	if (fresh && t->world_thread_initialized && frame_mono_ns - t->world_last_queued_ns >= 200 * U_TIME_1MS_IN_NS) {
		os_thread_helper_lock(&t->world_thread);
		for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++)
			xrt_frame_reference(&t->world_frames[eye], frames[eye]);
		t->world_last_queued_ns = frame_mono_ns;
		os_thread_helper_unlock(&t->world_thread);
	}

	if (restart) {
		/* Safety-patched Basalt advertises recreation support. Replacement clears flow,
		 * estimator and queues; unknown backends keep the estimator-reset fallback. */
		int ret = -1;
		const char *how = "none";
		timepoint_ns restart_begin_ns = os_monotonic_get_ns();
#ifdef XRT_FEATURE_SLAM
		if (t->tracking.slam->restart != NULL && t->tracking.slam->restart(t->tracking.slam) == 0) {
			ret = 0;
			how = "recreate";
		} else if (t_slam_reset(t->tracking.slam) == 0) {
			ret = 0;
			how = "reset";
		}
#endif
		os_mutex_lock(&t->mutex);
		const char *cause = t->slam_restart_cause ? t->slam_restart_cause : "unknown";
		enum rift_s_slam_guard_reason guard_reason = t->slam_restart_guard_reason;
		uint32_t restarts = ++t->slam_restarts;
		t->health.restarts++;
		t->slam_restart_pending = false;
		t->picture_times.waiting_count = 0;
		t->slam_restart_cause = NULL;
		t->features_lost_ns = 0;
		/* Samples from before the restart belong to the old session. */
		t->slam_guard.stable_samples = 0;
		if (ret == 0)
			rift_s_slam_guard_backend_started(&t->slam_guard, os_monotonic_get_ns());
		t->feature_gate = (struct rift_s_slam_feature_gate){0};
		os_mutex_unlock(&t->mutex);
		if (ret == 0) {
			// Standby and camera timeouts restart on every resume; the rest mean tracking failed.
			bool routine = strcmp(cause, "standby") == 0 || strcmp(cause, "camera_timeout") == 0 ||
			               strcmp(cause, "tuning") == 0;
			enum u_logging_level level = routine ? U_LOGGING_INFO : U_LOGGING_WARN;
			U_LOG_IFL(level, rift_s_log_level,
			          "SLAM session restarted cause=%s guard_reason=%s method=%s elapsed_ms=%.1f restarts=%u",
			          cause, rift_s_slam_guard_reason_str(guard_reason), how,
			          (os_monotonic_get_ns() - restart_begin_ns) / 1e6, restarts);
		} else {
			RIFT_S_WARN("Unable to restart SLAM; the guard keeps holding until its poses are consistent");
		}
	}

	if (submit) {
		os_mutex_lock(&t->mutex);
		/* Proximity may change while the backend is restarting. */
		submit = !t->standby;
		if (submit) {
			timepoint_ns arrival_ns = os_monotonic_get_ns();
			struct rift_s_slam_health *h = &t->health;
			if (h->last_frame_ns != 0 && arrival_ns - h->last_frame_ns > h->max_frame_gap_ns)
				h->max_frame_gap_ns = arrival_ns - h->last_frame_ns;
			h->last_frame_ns = arrival_ns;
			frame_age_add(&h->slam_frame_age, now_ns, frame_mono_ns);
			h->frames++;
			t->last_camera_arrival_ns = arrival_ns;
			t->slam_paused = false;
			if (slam_is_behind_locked(t, arrival_ns)) {
				h->left_out++;
				submit = false;
			} else {
				t->slam_given_ns = frame_mono_ns;
				rift_s_picture_times_given(&t->picture_times, frame_mono_ns, arrival_ns);
			}
		}
		os_mutex_unlock(&t->mutex);
	}

	if (submit) {
		for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
			if (t->slam_sinks.cams[i]) {
				xrt_sink_push_frame(t->slam_sinks.cams[i], frames[i]);
			}
		}
	}
	send_queued_imu(t);
	os_mutex_unlock(&t->slam_mutex);
}

struct t_constellation_tracked_device_connection *
rift_s_tracker_add_controller(struct rift_s_tracker *t,
                              struct xrt_device *xdev,
                              struct t_constellation_tracked_device_callbacks *cb)
{
	if (t->controller_tracker != NULL) {
		return t_constellation_tracker_add_device(t->controller_tracker, xdev, cb);
	}
	return NULL;
}

void
rift_s_tracker_push_controller_frameset(struct rift_s_tracker *t, uint64_t frame_ts_ns, struct xrt_frame *frameset)
{
	os_mutex_lock(&t->mutex);

	/* Ignore packets before we're ready */
	if (!t->ready_for_data) {
		os_mutex_unlock(&t->mutex);
		return;
	}

	if (!t->have_hw2mono) {
		/* Drop any frames before we have IMU */
		os_mutex_unlock(&t->mutex);
		return;
	}

	timepoint_ns frame_mono_ns = raw_frame_ts_to_mono_ts(t, frame_ts_ns);
	timepoint_ns now_ns = os_monotonic_get_ns();
	bool usable = !t->standby && !t->slam_paused && now_ns - frame_mono_ns <= RIFT_S_CAMERA_TIMEOUT_NS;
	if (!t->standby && !t->slam_paused)
		frame_age_add(&t->health.controller_frame_age, now_ns, frame_mono_ns);
	os_mutex_unlock(&t->mutex);
	if (!usable) {
		return;
	}

	if (t->controller_sink) {
		RIFT_S_TRACE("Controller frame seq=%" PRIu64 " hw=%" PRIu64 " mono=%" PRIu64 " age_ms=%.3f",
		             frameset->source_sequence, frame_ts_ns, frame_mono_ns,
		             (double)((int64_t)os_monotonic_get_ns() - frame_mono_ns) / U_TIME_1MS_IN_NS);
		frameset->timestamp = frame_mono_ns;
		xrt_sink_push_frame(t->controller_sink, frameset);
	}
}

//! Specific pose correction for Basalt to OpenXR coordinates
XRT_MAYBE_UNUSED static inline void
rift_s_tracker_correct_pose_from_basalt(struct xrt_pose *pose)
{
	struct xrt_quat q = {0.70710678, 0, 0, -0.70710678};
	math_quat_rotate(&q, &pose->orientation, &pose->orientation);
	math_quat_rotate_vec3(&q, &pose->position, &pose->position);
}

static xrt_result_t
rift_s_tracker_get_tracked_pose_imu(struct xrt_device *xdev,
                                    enum xrt_input_name name,
                                    int64_t at_timestamp_ns,
                                    struct xrt_space_relation *out_relation)
{
	struct rift_s_tracker *tracker = (struct rift_s_tracker *)(xdev);
	if (name != XRT_INPUT_GENERIC_TRACKER_POSE) {
		U_LOG_XDEV_UNSUPPORTED_INPUT(&tracker->base, rift_s_log_level, name);
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	rift_s_tracker_get_tracked_pose(tracker, RIFT_S_TRACKER_POSE_IMU, at_timestamp_ns, out_relation);

	return out_relation->relation_flags != 0 ? XRT_SUCCESS : XRT_ERROR_POSE_NOT_ACTIVE;
}

void
rift_s_tracker_place_unknown(struct rift_s_tracker *t,
                             enum rift_s_tracker_pose pose,
                             const struct xrt_quat *fusion,
                             const struct xrt_vec3 *no_pose_position,
                             struct xrt_space_relation *relation)
{
	if (!waits_for_room_locked(t, os_monotonic_get_ns())) {
		return;
	}
	if (t->room_first && !t->tune_wait && (relation->relation_flags & XRT_SPACE_RELATION_POSITION_TRACKED_BIT) != 0) {
		// After the start there is no place to keep, so what head tracking has is as good as any. If it loses its way
		// or starts again, the head stays here.
		if (pose == RIFT_S_TRACKER_POSE_DEVICE) {
			t->room_wait_position = relation->pose.position;
		}
		return;
	}
	// Head tracking may run again, but from a guessed place, so keep showing the last known one.
	rift_s_slam_guard_fallback_pose(&t->slam_guard, fusion, no_pose_position, &relation->pose);
	relation->pose.position = t->room_wait_position;
	relation->linear_velocity = (struct xrt_vec3){0, 0, 0};
	math_quat_rotate_derivative(&relation->pose.orientation, &t->fusion.last_angular_velocity,
	                            &relation->angular_velocity);
	relation->relation_flags =
	    (enum xrt_space_relation_flags)(XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
	                                    XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT);
	// Controllers seen from the guess would jump away from where they lie, and back once the room is
	// recognised. Their tracking asks for the IMU pose and leaves them alone without a tracked orientation.
	if (pose != RIFT_S_TRACKER_POSE_IMU) {
		relation->relation_flags |= XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT;
		t->published_imu_pose = relation->pose;
	}
}

void
rift_s_tracker_get_tracked_pose(struct rift_s_tracker *t,
                                enum rift_s_tracker_pose pose,
                                uint64_t at_timestamp_ns,
                                struct xrt_space_relation *out_relation)
{
	struct xrt_relation_chain xrc = {0};

	if (pose == RIFT_S_TRACKER_POSE_DEVICE) {
		m_relation_chain_push_inverted_pose_if_not_identity(&xrc, &t->device_from_imu);
	} else if (pose == RIFT_S_TRACKER_POSE_LEFT_CAMERA) {
		m_relation_chain_push_inverted_pose_if_not_identity(&xrc, &t->left_cam_from_imu);
	}

	// Off-head (proximity) or without camera frames, SLAM input is stopped and the head pose is held.
	os_mutex_lock(&t->mutex);
	if (!t->ready_for_data) {
		*out_relation = (struct xrt_space_relation)XRT_SPACE_RELATION_ZERO;
		os_mutex_unlock(&t->mutex);
		return;
	}
	check_camera_timeout_locked(t, os_monotonic_get_ns());
	bool query_slam = t->tracking.slam_enabled && t->slam_over_3dof;
	bool paused = t->tracking.slam_enabled && (t->standby || t->slam_paused || t->slam_restart_pending);
	uint64_t sample_generation = t->slam_generation;
	os_mutex_unlock(&t->mutex);

	// Basalt can diverge (tens of metres to ~1e7 m away within seconds, seen with the headset left idle).
	// The guard publishes SLAM only while it stays near the origin and moves like a head; otherwise it
	// falls back to the 3DoF orientation at the last good position and asks for a SLAM re-initialisation.
	struct xrt_space_relation slam_relation = XRT_SPACE_RELATION_ZERO;
	struct xrt_space_relation query_relation = XRT_SPACE_RELATION_ZERO;
	timepoint_ns sample_ts = 0;
	bool slam_valid = false;
	bool sample_stale = false;
	bool features_known = false;
	struct t_slam_features features = {0};
	if (query_slam && !paused) {
#ifdef XRT_FEATURE_SLAM
		slam_valid = t_slam_get_latest_sample(t->tracking.slam, at_timestamp_ns, &sample_ts,
		                                     &slam_relation, &query_relation) &&
		             (slam_relation.relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) != 0;
		timepoint_ns now_ns = os_monotonic_get_ns();
		sample_stale = slam_valid && (sample_ts > now_ns || now_ns - sample_ts >= RIFT_S_SLAM_SAMPLE_MAX_AGE_NS);
		slam_valid = slam_valid && !sample_stale;
		// !todo Correct pose depending on the VIT system in use, this should be done in the system itself.
		// For now, assume that we are using Basalt.
		rift_s_tracker_correct_pose_from_basalt(&slam_relation.pose);
		rift_s_tracker_correct_pose_from_basalt(&query_relation.pose);
		struct xrt_quat basalt_to_xr = {0.70710678, 0, 0, -0.70710678};
		math_quat_rotate_vec3(&basalt_to_xr, &slam_relation.linear_velocity, &slam_relation.linear_velocity);
		math_quat_rotate_vec3(&basalt_to_xr, &slam_relation.angular_velocity, &slam_relation.angular_velocity);
		math_quat_rotate_vec3(&basalt_to_xr, &query_relation.linear_velocity, &query_relation.linear_velocity);
		math_quat_rotate_vec3(&basalt_to_xr, &query_relation.angular_velocity, &query_relation.angular_velocity);
		features_known = t_slam_get_features(t->tracking.slam, &features);
#endif
	}

	// Without any good SLAM position, put the head at eye height above the floor. The tracking origin
	// may already carry that height as its offset (the Rift S builder sets 1.6 m).
	struct xrt_vec3 no_pose_position = rift_s_slam_guard_no_pose_position(
	    t->base.tracking_origin != NULL ? t->base.tracking_origin->initial_offset.position.y : 0.0f);

	struct xrt_space_relation imu_relation = XRT_SPACE_RELATION_ZERO;
	const enum xrt_space_relation_flags held_flags = (enum xrt_space_relation_flags)(
	    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT);

	os_mutex_lock(&t->mutex);
	math_quat_normalize(&t->pose.orientation);
	paused = paused || t->standby || t->slam_paused || t->slam_restart_pending ||
	         sample_generation != t->slam_generation;
	slam_valid = slam_valid && sample_ts >= t->slam_min_sample_ns;
	// A CPU-bound backend delivers every sample late but keeps delivering. Holding the position for
	// such a sample is not a SLAM loss: restarting a late backend only adds its re-initialisation.
	bool sample_late = false;
	if (sample_ts != 0 && sample_ts >= t->slam_min_sample_ns && !paused) {
		timepoint_ns now_ns = os_monotonic_get_ns();
		if (sample_ts > t->slam_newest_sample_ns) {
			t->slam_newest_sample_ns = sample_ts;
			t->slam_sample_arrived_ns = now_ns;
			frame_age_add(&t->health.pose_age, now_ns, sample_ts);
			if (t->gyro_size_generation != t->slam_generation) {
				t->gyro_size_generation = t->slam_generation;
				rift_s_gyro_size_lost(&t->gyro_size);
			}
			if ((slam_relation.relation_flags & XRT_SPACE_RELATION_ORIENTATION_VALID_BIT) != 0) {
				rift_s_gyro_size_pose(&t->gyro_size, sample_ts, &slam_relation.pose.orientation);
			}
			rift_s_picture_times_arrived(&t->picture_times, sample_ts, now_ns);
		}
		sample_late = sample_stale && sample_ts <= now_ns &&
		              now_ns - t->slam_sample_arrived_ns < RIFT_S_SLAM_GUARD_RESET_INTERVAL_NS;
	}
	struct xrt_quat sample_fusion = t->pose.orientation;
	struct xrt_quat query_fusion = t->pose.orientation;
	if (t->fusion.history) {
		struct xrt_space_relation queried;
		if (m_relation_history_get(t->fusion.history, at_timestamp_ns, &queried) != M_RELATION_HISTORY_RESULT_INVALID)
			query_fusion = queried.pose.orientation;
		if (m_relation_history_get(t->fusion.history, sample_ts, &queried) != M_RELATION_HISTORY_RESULT_INVALID)
			sample_fusion = queried.pose.orientation;
	}
	struct rift_s_slam_guard *g = &t->slam_guard;
	uint32_t divergences = g->divergences;
	uint32_t recoveries = g->recoveries;
	enum rift_s_slam_guard_state previous_state = g->state;
	uint32_t resets = g->resets;
	int64_t previous_good_ns = g->good_ns;
	enum rift_s_slam_guard_reason reason = RIFT_S_SLAM_GUARD_OK;

	enum rift_s_slam_feature_event feature_event = RIFT_S_SLAM_FEATURES_NO_CHANGE;
	bool features_acquired = t->feature_gate.have_features;
	if (query_slam && !paused) {
		feature_event = rift_s_slam_feature_gate_update(&t->feature_gate, features_known, features.total,
		                                                (int64_t)features.timestamp);
		if (feature_event == RIFT_S_SLAM_FEATURES_LOST) {
			rift_s_slam_guard_suspend(g);
		} else if (feature_event == RIFT_S_SLAM_FEATURES_RETURNED) {
			request_slam_restart_locked(t, "features_returned", RIFT_S_SLAM_GUARD_OK);
		}
	}
	bool hold = paused || (query_slam && t->feature_gate.lost);
	if (query_slam && !paused && t->feature_gate.lost) {
		// Keep the health clock running through a feature hold without accepting new world poses.
		if (sample_late || (slam_valid && rift_s_slam_guard_pose_usable(&slam_relation.pose, &sample_fusion))) {
			g->invalid_since_ns = 0;
		} else {
			struct xrt_pose ignored;
			rift_s_slam_guard_update(g, slam_valid, &slam_relation.pose,
			                         slam_valid ? sample_ts : os_monotonic_get_ns(), &sample_fusion,
			                         &no_pose_position, &ignored, &reason);
			if (rift_s_slam_guard_take_reset(g, os_monotonic_get_ns()))
				request_slam_restart_locked(t, "guard", reason);
		}
	}

	if (hold) {
		// Hold the last displayed position. Worn tracking loss still follows the IMU.
		if (!t->have_published_imu_pose) {
			rift_s_slam_guard_fallback_pose(g, &t->pose.orientation, &no_pose_position,
			                                &t->published_imu_pose);
			t->have_published_imu_pose = true;
		}
		imu_relation.pose = t->published_imu_pose;
		imu_relation.relation_flags = held_flags;
		if (!t->standby) {
			struct xrt_pose fallback;
			rift_s_slam_guard_fallback_pose(g, &query_fusion, &no_pose_position, &fallback);
			imu_relation.pose.orientation = fallback.orientation;
			math_quat_rotate_derivative(&imu_relation.pose.orientation, &t->fusion.last_angular_velocity,
			                            &imu_relation.angular_velocity);
			imu_relation.relation_flags |= XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
			                               XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT;
		}
		if (g->have_good) g->good = imu_relation.pose;
	} else {
		bool use_slam = false;
		if (query_slam && sample_late) {
			// Hold below without touching the guard: the next timely sample continues tracking.
		} else if (query_slam) {
			use_slam = rift_s_slam_guard_update(g, slam_valid, &slam_relation.pose,
			                                    slam_valid ? sample_ts : os_monotonic_get_ns(), &sample_fusion,
			                                    &no_pose_position, &imu_relation.pose, &reason);
			if (rift_s_slam_guard_take_reset(g, os_monotonic_get_ns())) {
				request_slam_restart_locked(t, "guard", reason);
			}
		} else {
			// TODO: Estimate pose at timestamp at_timestamp_ns
			rift_s_slam_guard_fallback_pose(g, &t->pose.orientation, &no_pose_position, &imu_relation.pose);
		}

		if (use_slam && rift_s_slam_guard_query(g, &query_relation.pose, at_timestamp_ns, &query_fusion,
		                                     &no_pose_position, &imu_relation.pose)) {
			math_quat_rotate_vec3(&g->align.orientation, &query_relation.linear_velocity,
			                      &imu_relation.linear_velocity);
			math_quat_rotate_vec3(&g->align.orientation, &query_relation.angular_velocity,
			                      &imu_relation.angular_velocity);
			imu_relation.relation_flags =
			    (enum xrt_space_relation_flags)(held_flags | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
			                                    XRT_SPACE_RELATION_POSITION_TRACKED_BIT |
			                                    (query_relation.relation_flags &
			                                     (XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT |
			                                      XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT)));
		} else {
			rift_s_slam_guard_fallback_pose(g, &query_fusion, &no_pose_position, &imu_relation.pose);
			if (t->have_published_imu_pose) {
				imu_relation.pose.position = t->published_imu_pose.position;
				if (g->have_good) g->good.position = imu_relation.pose.position;
			}
			// The gyro is IMU-local; relations carry angular velocity in world space.
			// Keep it valid so the compositor can predict a turning head during a hold.
			math_quat_rotate_derivative(&imu_relation.pose.orientation, &t->fusion.last_angular_velocity,
			                            &imu_relation.angular_velocity);
			imu_relation.relation_flags =
			    (enum xrt_space_relation_flags)(held_flags | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
			                                    XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT);
		}
		if (pose == RIFT_S_TRACKER_POSE_DEVICE || !t->have_published_imu_pose) {
			t->published_imu_pose = imu_relation.pose;
			t->have_published_imu_pose = true;
		}
	}

	rift_s_tracker_place_unknown(t, pose, &query_fusion, &no_pose_position, &imu_relation);

	if (at_timestamp_ns < (uint64_t)t->slam_min_sample_ns)
		imu_relation.relation_flags = held_flags;

	if (feature_event != RIFT_S_SLAM_FEATURES_NO_CHANGE || (features_acquired != t->feature_gate.have_features)) {
		char per_camera[64] = "";
		for (uint32_t i = 0, at = 0; i < features.camera_count && at < sizeof(per_camera); i++) {
			int n = snprintf(per_camera + at, sizeof(per_camera) - at, "%s%d", i ? "/" : "", features.per_camera[i]);
			if (n < 0) break;
			at += (uint32_t)n;
		}
		timepoint_ns now_ns = os_monotonic_get_ns();
		float head_speed_dps = m_vec3_len(t->fusion.last_angular_velocity) * (float)(180.0 / M_PI);
		if (feature_event == RIFT_S_SLAM_FEATURES_LOST && features_acquired) {
			t->features_lost_ns = now_ns;
			t->health.feature_losses++;
			// Feature loss after tracking worked: covered, dark, blank view, fast motion or a stalled backend.
			RIFT_S_WARN("SLAM cameras see %d features (< %d) per_camera=%s head_speed_dps=%.0f sample_age_ms=%.1f "
			            "slam_hz_window=%.1f; holding head pose",
			            features.total, RIFT_S_SLAM_FEATURES_MIN, per_camera, head_speed_dps,
			            sample_ts ? (now_ns - sample_ts) / 1e6 : -1.0,
			            t->health.start_ns ? t->health.poses / ((now_ns - t->health.start_ns) / 1e9) : -1.0);
		} else if (feature_event == RIFT_S_SLAM_FEATURES_LOST) {
			// A fresh SLAM session has no features until VIO initializes. Staying here means it never does.
			t->features_lost_ns = now_ns;
			RIFT_S_WARN("SLAM session has no features yet per_camera=%s head_speed_dps=%.0f restarts=%u",
			            per_camera, head_speed_dps, t->slam_restarts);
		} else {
			enum u_logging_level level = t->features_lost_ns ? U_LOGGING_WARN : U_LOGGING_INFO;
			U_LOG_IFL(level, rift_s_log_level,
			          "SLAM cameras see %d features again per_camera=%s after_s=%.1f%s", features.total, per_camera,
			          t->features_lost_ns ? (now_ns - t->features_lost_ns) / 1e9 : 0.0,
			          feature_event == RIFT_S_SLAM_FEATURES_RETURNED ? "; re-initialising SLAM" : "");
			t->features_lost_ns = 0;
		}
	}
	if (g->divergences != divergences) {
		RIFT_S_WARN(
		    "SLAM diverged reason=%s distance_m=%.2f step_m=%.2f slam=(%.2f,%.2f,%.2f) "
		    "held=(%.2f,%.2f,%.2f) query_ns=%lld previous_ns=%lld delta_ms=%.3f pose_kind=%d divergences=%u: 3DoF until SLAM is consistent again",
		    rift_s_slam_guard_reason_str(reason), g->last_reject_distance_m, g->last_reject_step_m,
		    slam_relation.pose.position.x, slam_relation.pose.position.y, slam_relation.pose.position.z,
		    imu_relation.pose.position.x, imu_relation.pose.position.y, imu_relation.pose.position.z,
		    (long long)at_timestamp_ns, (long long)previous_good_ns,
		    ((int64_t)at_timestamp_ns - previous_good_ns) / 1e6, pose, g->divergences);
	}
	if (g->recoveries != recoveries) {
		RIFT_S_INFO("SLAM recovered position=(%.2f,%.2f,%.2f) recoveries=%u resets=%u",
		            imu_relation.pose.position.x, imu_relation.pose.position.y, imu_relation.pose.position.z,
		            g->recoveries, g->resets);
	}
	if (previous_state != g->state || recoveries != g->recoveries || resets != g->resets) {
		float origin_y = t->base.tracking_origin ? t->base.tracking_origin->initial_offset.position.y : 0;
		RIFT_S_INFO("SLAM alignment state=%d->%d query_ns=%lld origin_y=%.6f nominal_floor_y=%.6f align_p=(%.6f,%.6f,%.6f) align_q=(%.6f,%.6f,%.6f,%.6f) raw_p=(%.6f,%.6f,%.6f) published_p=(%.6f,%.6f,%.6f) recoveries=%u resets=%u",
		            previous_state, g->state, (long long)at_timestamp_ns, origin_y,
		            no_pose_position.y - RIFT_S_SLAM_GUARD_EYE_HEIGHT_M,
		            g->align.position.x, g->align.position.y, g->align.position.z,
		            g->align.orientation.x, g->align.orientation.y, g->align.orientation.z, g->align.orientation.w,
		            slam_relation.pose.position.x, slam_relation.pose.position.y, slam_relation.pose.position.z,
		            imu_relation.pose.position.x, imu_relation.pose.position.y, imu_relation.pose.position.z,
		            g->recoveries, g->resets);
	}
	timepoint_ns pose_log_now = os_monotonic_get_ns();
	if (pose == RIFT_S_TRACKER_POSE_DEVICE) {
		struct rift_s_slam_health *h = &t->health;
		if (t->standby || t->slam_paused || h->start_ns == 0) {
			slam_health_reset_locked(t, pose_log_now);
		} else {
			if (h->last_query_ns != 0 && (imu_relation.relation_flags & XRT_SPACE_RELATION_POSITION_TRACKED_BIT) == 0)
				h->held_ns += pose_log_now - h->last_query_ns < 100 * U_TIME_1MS_IN_NS
				                  ? pose_log_now - h->last_query_ns
				                  : 100 * U_TIME_1MS_IN_NS;
			if (slam_valid && sample_ts != h->last_sample_ts) {
				h->poses++;
				h->last_sample_ts = sample_ts;
				h->max_sample_age_ms = fmax(h->max_sample_age_ms, (pose_log_now - sample_ts) / 1e6);
			}
			if (features_known && features.timestamp != h->last_feature_ts) {
				h->last_feature_ts = features.timestamp;
				h->feature_samples++;
				h->feature_cameras = features.camera_count;
				for (uint32_t i = 0; i < features.camera_count; i++) h->feature_sum[i] += features.per_camera[i];
				if (h->min_features < 0 || features.total < h->min_features) h->min_features = features.total;
			}
			h->max_head_speed_dps = fmaxf(h->max_head_speed_dps, m_vec3_len(t->fusion.last_angular_velocity) *
			                                                         (float)(180.0 / M_PI));
			rift_s_slam_health_track_snap(h, &imu_relation, (timepoint_ns)at_timestamp_ns);
			if (pose_log_now - h->start_ns >= RIFT_S_SLAM_HEALTH_PERIOD_NS) slam_health_log_locked(t, pose_log_now);
		}
		h->last_query_ns = pose_log_now;

		// Log why POSITION_TRACKED was dropped. Rate-limit loss warnings and summarize
		// a continuing on-head hold even before the first SLAM fix.
		bool tracked = (imu_relation.relation_flags & XRT_SPACE_RELATION_POSITION_TRACKED_BIT) != 0;
		if (tracked != t->head_tracked || t->head_change_ns == 0) {
			if (!tracked && t->head_tracked) t->head_losses++;
			if (tracked && t->head_loss_logged) {
				RIFT_S_WARN("Head position tracked again after %.2f s losses=%u recoveries=%u resets=%u",
				            (pose_log_now - t->head_change_ns) / 1e9, t->head_losses, g->recoveries,
				            g->resets);
				t->head_loss_logged = false;
			}
			t->head_tracked = tracked;
			t->head_change_ns = pose_log_now;
		}
		bool new_loss = !tracked && !t->head_loss_logged && pose_log_now - t->head_log_ns >= U_TIME_1S_IN_NS;
		bool still_held = !tracked && !t->standby && pose_log_now - t->head_log_ns >= 10LL * U_TIME_1S_IN_NS;
		if (new_loss || still_held) {
			const char *cause = t->standby                                          ? "standby"
			                    : t->slam_paused                                    ? "camera_timeout"
			                    : t->slam_restart_pending || paused                 ? "slam_restart"
			                    : !query_slam                                       ? "slam_off"
			                    : t->feature_gate.lost                              ? "few_features"
			                    : at_timestamp_ns < (uint64_t)t->slam_min_sample_ns ? "before_restart"
			                    : sample_stale                                      ? "sample_stale"
			                    : g->state == RIFT_S_SLAM_GUARD_ACQUIRING           ? "acquiring"
			                    : g->state == RIFT_S_SLAM_GUARD_DIVERGED            ? "diverged"
			                                                                        : "query_rejected";
			RIFT_S_WARN("Head position held for %.2f s cause=%s reason=%s slam_valid=%d sample_age_ms=%.1f "
			            "features=%d camera_gap_ms=%.1f reject_step_m=%.2f losses=%u restarts=%u",
			            (pose_log_now - t->head_change_ns) / 1e9, cause, rift_s_slam_guard_reason_str(reason),
			            slam_valid, sample_ts ? (pose_log_now - sample_ts) / 1e6 : -1.0,
			            features_known ? features.total : -1,
			            t->last_camera_arrival_ns ? (pose_log_now - t->last_camera_arrival_ns) / 1e6 : -1.0,
			            g->last_reject_step_m, t->head_losses, t->slam_restarts);
			t->head_loss_logged = true;
			t->head_log_ns = pose_log_now;
		}
	}
	if (pose == RIFT_S_TRACKER_POSE_DEVICE &&
	    pose_log_now - t->last_published_pose_log_ns >= 5LL * U_TIME_1S_IN_NS) {
		t->last_published_pose_log_ns = pose_log_now;
		RIFT_S_INFO("HMD pose flags=0x%x paused=%d slam_valid=%d sample_age_ms=%.1f guard=%d "
		            "boundary_confirmed=%d position=(%.3f,%.3f,%.3f)",
		            imu_relation.relation_flags, hold, slam_valid,
		            sample_ts ? (pose_log_now - sample_ts) / 1e6 : -1.0, g->state,
		            g->boundary_confirmed, imu_relation.pose.position.x,
		            imu_relation.pose.position.y, imu_relation.pose.position.z);
	}
	rift_s_tracker_tell_room_moves(t);
	os_mutex_unlock(&t->mutex);

	m_relation_chain_push_relation(&xrc, &imu_relation);
	m_relation_chain_resolve(&xrc, out_relation);
}

void
rift_s_tracker_get_room_shift(struct rift_s_tracker *t, struct rift_s_room_shift *out_shift)
{
	os_mutex_lock(&t->mutex);
	*out_shift = t->slam_guard.room_shift;
	os_mutex_unlock(&t->mutex);
}

// Run feature matching off the camera/pose threads. A single latest-frame pair bounds backlog.
static float
world_rotation_difference(const struct xrt_quat *a, const struct xrt_quat *b)
{
	float dot = fabsf(a->x * b->x + a->y * b->y + a->z * b->z + a->w * b->w);
	return 2 * acosf(fminf(1, dot));
}

static void
world_write_status(struct rift_s_tracker *t)
{
	os_mutex_lock(&t->mutex);
	const char *state = t->world_storage_failed                                                 ? "save_failed"
	                    : t->world_setup                                                        ? "setup"
	                    : rift_s_slam_guard_room_settled(&t->slam_guard) && !t->tune_wait       ? "localized"
	                    : t->world_map_available                                                ? "relocalizing"
	                                                                                            : "unanchored";
	struct rift_s_world_diagnostics diagnostics = t->world_diagnostics;
	bool standby = t->standby, paused = t->slam_paused, restarting = t->slam_restart_pending;
	if (t->slam_guard.boundary_confirmed || t->world_setup || !t->world_map_available) {
		t->room_unseen = false;
	}
	bool room_wait = t->room_wait, room_unseen = t->room_unseen;
	// While new values settle, the head keeps its place and the view is covered, also right after the start.
	bool room_first = t->room_first && !t->tune_wait;
	bool worn = t->off_head_since_ns == 0;
	bool tracking = t->slam_guard.state == RIFT_S_SLAM_GUARD_TRACKING;
	bool world_valid = t->slam_guard.world_valid;
	bool alignment_changed = t->world_alignment_changed;
	bool pose_continuous = t->slam_guard.room_continuous && t->slam_guard.have_good;
	uint64_t generation = t->slam_generation;
	uint32_t confirmations = t->world_confirmations;
	os_mutex_unlock(&t->mutex);
	static timepoint_ns last_write_ns;
	static const char *last_state;
	static bool last_room_wait;
	timepoint_ns now_ns = os_monotonic_get_ns();
	// The cover over the view waits for this.
	if (state == last_state && room_wait == last_room_wait && now_ns - last_write_ns < 500 * U_TIME_1MS_IN_NS) return;
	const struct rift_s_world_anchor_result *result = &diagnostics.result;
	if (strcmp(state, "relocalizing") == 0 && !standby && !paused && !restarting &&
	    now_ns - t->world_last_diagnostic_ns >= 10LL * U_TIME_1S_IN_NS) {
		t->world_last_diagnostic_ns = now_ns;
		RIFT_S_WARN("Room recognition pending attempts=%" PRIu64 " usable=%" PRIu64
		            " capture_ns=%lld sample_ns=%lld valid=%d flags=%u history=%d generation=%" PRIu64
		            " confirmations=%u keyframes=%u features=%u/%u/%u/%u/%u"
		            " matches=%u/%u/%u/%u/%u inliers=%u/%u/%u/%u/%u matched=%d rejection=%s"
		            " fail=%" PRIu64 "/%" PRIu64 "/%" PRIu64 "/%" PRIu64 "/%" PRIu64 "/%" PRIu64,
		            diagnostics.attempts, diagnostics.usable, (long long)diagnostics.capture_ns,
		            (long long)diagnostics.sample_ns, diagnostics.pose_valid, diagnostics.pose_flags,
		            diagnostics.history_result, generation, confirmations, result->keyframes,
		            result->features[0], result->features[1], result->features[2], result->features[3], result->features[4],
		            result->matches[0], result->matches[1], result->matches[2], result->matches[3], result->matches[4],
		            result->inliers[0], result->inliers[1], result->inliers[2], result->inliers[3], result->inliers[4],
		            result->relocalized, result->rejection ? result->rejection : "none",
		            diagnostics.fail_paused, diagnostics.fail_sample, diagnostics.fail_gap,
		            diagnostics.fail_flags, diagnostics.fail_generation, diagnostics.fail_guard);
	}
	if (state != last_state && strcmp(state, "relocalizing") == 0) {
		RIFT_S_WARN("Guardian not found: saved room is not localized; boundary unavailable. "
		            "Uncover headset cameras and look around. If the room stays unavailable, run Room Setup.");
	} else if (state != last_state && strcmp(state, "unanchored") == 0) {
		RIFT_S_WARN("Guardian not found: no usable saved room map. Run Room Setup to anchor the boundary.");
	}
	last_write_ns = now_ns;
	last_state = state;
	last_room_wait = room_wait;
	char path[1024], temp[1050];
	rift_s_world_control_path("status", path, sizeof(path));
	snprintf(temp, sizeof(temp), "%s.tmp", path);
	FILE *file = fopen(temp, "w");
	if (!file) return;
	// The first two fields remain the guard's status protocol. Diagnostics are
	// available without a debug launch or stopping tracking with a debugger.
	fprintf(file, "%lld %s attempts=%" PRIu64 " usable=%" PRIu64
	              " capture_ns=%lld sample_ns=%lld pose_valid=%d flags=%u history=%d standby=%d paused=%d restart=%d"
	              " tracking=%d world_valid=%d alignment_changed=%d pose_continuous=%d room_wait=%d room_first=%d room_unseen=%d worn=%d generation=%" PRIu64 " confirmations=%u keyframes=%u"
	              " features=%u/%u/%u/%u/%u matches=%u/%u/%u/%u/%u inliers=%u/%u/%u/%u/%u"
	              " matched=%d rejection=%s"
	              " fail_paused=%" PRIu64 " fail_sample=%" PRIu64 " fail_gap=%" PRIu64 " fail_flags=%" PRIu64
	              " fail_generation=%" PRIu64 " fail_guard=%" PRIu64 "\n",
	        (long long)os_monotonic_get_ns(), state, diagnostics.attempts, diagnostics.usable,
	        (long long)diagnostics.capture_ns, (long long)diagnostics.sample_ns, diagnostics.pose_valid,
	        diagnostics.pose_flags, diagnostics.history_result, standby, paused, restarting, tracking, world_valid, alignment_changed, pose_continuous, room_wait, room_first, room_unseen, worn, generation, confirmations, result->keyframes,
	        result->features[0], result->features[1], result->features[2], result->features[3], result->features[4],
	        result->matches[0], result->matches[1], result->matches[2], result->matches[3], result->matches[4],
	        result->inliers[0], result->inliers[1], result->inliers[2], result->inliers[3], result->inliers[4],
	        result->relocalized, result->rejection ? result->rejection : "none",
	        diagnostics.fail_paused, diagnostics.fail_sample, diagnostics.fail_gap, diagnostics.fail_flags,
	        diagnostics.fail_generation, diagnostics.fail_guard);
	if (fclose(file) == 0) os_file_replace(temp, path);
}

//! Tell the menu how tracking is doing. Not from the threads that handle pictures and poses: it writes a file.
static void
write_tracking_status(struct rift_s_tracker *t)
{
	const timepoint_ns now_ns = os_monotonic_get_ns();
	if (t->status_written_ns != 0 && now_ns - t->status_written_ns < 5LL * U_TIME_1S_IN_NS) {
		return;
	}
	t->status_written_ns = now_ns;

	os_mutex_lock(&t->mutex);
	// The first window isn't full yet, but says enough.
	if (t->health.start_ns != 0 && now_ns - t->health.start_ns >= 10LL * U_TIME_1S_IN_NS) {
		slam_health_status_locked(t, now_ns);
	}
	struct rift_s_tracking_status status = t->health_status;
	status.room = !t->world_map_available                               ? "none"
	              : rift_s_slam_guard_room_settled(&t->slam_guard)       ? "found"
	                                                                     : "looking";
	const float gyro_size = t->gyro_size.learned, gyro_size_sure = t->gyro_size.sure;
	os_mutex_unlock(&t->mutex);

	// Only what is sure, and not for every little change.
	char gyro_size_path[1024];
	if (gyro_size_sure <= RIFT_S_GYRO_SIZE_SURE_ENOUGH && fabsf(gyro_size - t->gyro_size_saved) > 0.0002f &&
	    u_file_get_path_in_config_dir(GYRO_SIZE_FILE, gyro_size_path, sizeof(gyro_size_path)) > 0 &&
	    rift_s_gyro_size_save(gyro_size_path, gyro_size, gyro_size_sure)) {
		t->gyro_size_saved = gyro_size;
	}

	status.updated_s = (int64_t)time(NULL);
	status.angles = "factory";
	const int32_t light = xrt_atomic_s32_load(&t->light);
	status.light = light >= 0 ? (float)light : NAN;
#ifdef XRT_FEATURE_SLAM
	if (t->tracking.slam_enabled) {
		status.corrections_per_min = t_slam_get_corrections_per_minute(t->tracking.slam);
	}
#endif
	rift_s_tracking_status_write(&status, NULL);
}

void
rift_s_tracker_set_light(struct rift_s_tracker *t, float light)
{
	xrt_atomic_s32_store(&t->light, isfinite(light) ? (int32_t)lroundf(light) : -1);
}

static void
world_read_command(struct rift_s_tracker *t)
{
	char path[1024], command[16] = {0};
	rift_s_world_control_path("command", path, sizeof(path));
	FILE *file = fopen(path, "r");
	if (!file)
		return;
	unsigned long long id = 0;
	int count = fscanf(file, "%llu %15s", &id, command);
	fclose(file);
	if (count != 2 || !rift_s_world_command_is_new(id, t->world_command_id, os_monotonic_get_ns()))
		return;
	t->world_command_id = id;
	if (strcmp(command, "begin") == 0) {
		rift_s_world_anchor_clear(t->world_anchor);
		os_mutex_lock(&t->mutex);
		t->world_setup = true;
		// A failed save reports save_failed, which keeps SteamVR out of the room universe.
		// The next setup needs that universe to draw its boundary in.
		t->world_storage_failed = false;
		t->slam_guard.room_continuous = false;
		t->world_alignment_changed = false;
		t->slam_guard.boundary_confirmed = false;
		// A slow correction to the old room could wait for head movement for long, and nothing is recorded
		// while one is under way.
		t->slam_guard.world_transition = false;
		t->slam_guard.require_relocalization = false;
		t->world_confirmations = 0;
		t->world_last_verify_ns = 0;
		os_mutex_unlock(&t->mutex);
		RIFT_S_INFO("New room setup may establish a world; saved anchors retained until Accept");
	} else if (strcmp(command, "save") == 0) {
		os_mutex_lock(&t->mutex);
		bool setup = t->world_setup;
		os_mutex_unlock(&t->mutex);
		if (!setup) {
			RIFT_S_WARN("Ignoring world save without a room setup begin");
			return;
		}
		bool saved = rift_s_world_anchor_save(t->world_anchor);
		bool requires_relocalization =
		    rift_s_world_anchor_has_map(t->world_anchor) || rift_s_world_anchor_has_boundary(t->world_anchor);
		os_mutex_lock(&t->mutex);
		t->world_storage_failed = !saved;
		// A SLAM restart between the last recorded keyframe and Save leaves the guard without a
		// live world frame. Confirming then would publish saved bounds in a session-derived
		// frame until the verifier revokes them, so stay unconfirmed and relocalize instead.
		t->slam_guard.boundary_confirmed = saved && t->slam_guard.world_valid &&
		                                   rift_s_world_anchor_has_map(t->world_anchor);
		t->world_setup = false;
		t->world_alignment_changed = false;
		t->world_map_available = rift_s_world_anchor_has_map(t->world_anchor);
		t->slam_guard.require_relocalization = requires_relocalization;
		if (!saved || !t->world_map_available)
			t->slam_guard.boundary_confirmed = false;
		t->slam_guard.world_transition = false;
		t->world_confirmations = 0;
		t->world_last_verify_ns = 0;
		os_mutex_unlock(&t->mutex);
		RIFT_S_INFO("Boundary world anchors saved=%d map_available=%d", saved, t->world_map_available);
	} else if (strcmp(command, "cancel") == 0) {
		rift_s_world_anchor_reload(t->world_anchor);
		bool requires_relocalization =
		    rift_s_world_anchor_has_map(t->world_anchor) || rift_s_world_anchor_has_boundary(t->world_anchor);
		os_mutex_lock(&t->mutex);
		if (t->world_setup) {
			t->slam_guard.room_continuous = false;
			t->slam_guard.world_valid = false;
			t->slam_guard.boundary_confirmed = false;
			t->slam_guard.world_transition = false;
			rift_s_slam_guard_suspend(&t->slam_guard);
		}
		t->world_setup = false;
		t->world_alignment_changed = false;
		t->world_map_available = rift_s_world_anchor_has_map(t->world_anchor);
		t->slam_guard.require_relocalization = requires_relocalization;
		t->world_confirmations = 0;
		t->world_last_verify_ns = 0;
		os_mutex_unlock(&t->mutex);
	}
}

//! How long a vote for where the room is waits for the next one that agrees.
#define RIFT_S_WORLD_VOTE_AGE_NS (5LL * U_TIME_1S_IN_NS)

//! A view is only learned after head tracking has agreed with the saved room for this long and this often.
#define RIFT_S_WORLD_LEARN_AFTER_NS (20LL * U_TIME_1S_IN_NS)
#define RIFT_S_WORLD_LEARN_AFTER_LOOKS 10
//! It takes about as long as a few quick looks, so not often.
#define RIFT_S_WORLD_LEARN_EVERY_NS (10LL * U_TIME_1S_IN_NS)
//! Quick looks that find more than this many landmarks don't need help.
#define RIFT_S_WORLD_LEARN_BELOW_INLIERS 80

static void
world_learn(struct rift_s_tracker *t,
            const struct xrt_frame *const frames[],
            const struct xrt_quat *attitude,
            const struct xrt_pose *world_from_imu)
{
	struct rift_s_world_anchor_result r = {0};
	const timepoint_ns start_ns = os_monotonic_get_ns();
	const bool learned =
	    rift_s_world_anchor_learn(t->world_anchor, frames, RIFT_S_CAMERA_COUNT, attitude, world_from_imu, &r);
	const double ms = (double)(os_monotonic_get_ns() - start_ns) / U_TIME_1MS_IN_NS;
	const bool saved = learned && rift_s_world_anchor_save_learned(t->world_anchor);
	RIFT_S_INFO("Room view learned=%d saved=%d views=%u ms=%.1f points=%u inliers=%u/%u/%u/%u/%u reason=%s", learned,
	            saved, r.keyframes, ms, r.triangulated, r.inliers[0], r.inliers[1], r.inliers[2], r.inliers[3],
	            r.inliers[4], r.rejection ? r.rejection : "none");
}

static void *
rift_s_world_thread(void *ptr)
{
	struct rift_s_tracker *t = ptr;
	timepoint_ns last_attempt_log_ns = 0, last_whole_map_log_ns = 0;
	uint64_t attempts = 0, usable = 0;
	uint32_t near_misses = 0;
	timepoint_ns agrees_since_ns = 0, learn_tried_ns = 0;
	uint64_t agrees_generation = 0;
	uint32_t agrees = 0;
	uint64_t fail_paused = 0, fail_sample = 0, fail_gap = 0, fail_flags = 0, fail_generation = 0,
	         fail_guard = 0;
	os_thread_helper_lock(&t->world_thread);
	while (os_thread_helper_is_running_locked(&t->world_thread)) {
		struct xrt_frame *frames[RIFT_S_CAMERA_COUNT] = {0};
		for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++) {
			frames[eye] = t->world_frames[eye];
			t->world_frames[eye] = NULL;
		}
		os_thread_helper_unlock(&t->world_thread);
		world_read_command(t);
		write_tracking_status(t);
		if (frames[0] && frames[1] && t->tracking.slam_enabled) {
			timepoint_ns capture_ns = frames[0]->timestamp;
			struct xrt_space_relation capture = XRT_SPACE_RELATION_ZERO;
			enum m_relation_history_result history_result = M_RELATION_HISTORY_RESULT_INVALID;
			timepoint_ns source_ns = 0;
			os_mutex_lock(&t->mutex);
			uint64_t generation = t->slam_generation;
			bool skip = t->standby ||
			            (!t->world_setup && rift_s_slam_guard_room_settled(&t->slam_guard) &&
			             t->slam_guard.state == RIFT_S_SLAM_GUARD_TRACKING && !t->slam_restart_pending &&
			             !t->feature_gate.lost &&
			             capture_ns - t->world_last_verify_ns < U_TIME_1S_IN_NS);
			if (!skip)
				t->world_last_verify_ns = capture_ns;
			os_mutex_unlock(&t->mutex);
			if (skip) {
				for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++)
					xrt_frame_reference(&frames[eye], NULL);
				world_write_status(t);
				os_nanosleep(20 * U_TIME_1MS_IN_NS);
				os_thread_helper_lock(&t->world_thread);
				continue;
			}
			bool sample_ok = false;
#ifdef XRT_FEATURE_SLAM
			// Wait for this exposure's SLAM sample, rather than triangulate against a prediction. The
			// bound matches the display pose path's 250 ms sample age, so a loaded backend does not make
			// recognition samples unusable while published poses stay valid.
			for (int attempt = 0; attempt < 25; attempt++) {
				history_result = t_slam_get_sample_at(t->tracking.slam, capture_ns, &source_ns, &capture);
				sample_ok = history_result == M_RELATION_HISTORY_RESULT_EXACT ||
				            history_result == M_RELATION_HISTORY_RESULT_INTERPOLATED;
				if (sample_ok && source_ns >= capture_ns)
					break;
				os_nanosleep(10 * U_TIME_1MS_IN_NS);
			}
			rift_s_tracker_correct_pose_from_basalt(&capture.pose);
#endif
			os_mutex_lock(&t->mutex);
			struct xrt_quat fusion = t->pose.orientation;
			struct xrt_space_relation fusion_capture;
			if (m_relation_history_get(t->fusion.history, capture_ns, &fusion_capture) !=
			    M_RELATION_HISTORY_RESULT_INVALID)
				fusion = fusion_capture.pose.orientation;
			// A worn room is recognized from rare usable samples. Count the first failing gate so the
			// next session shows which capture/sample condition dominates instead of only usable=0.
			bool settled = !t->standby && !t->slam_paused && !t->slam_restart_pending &&
			               !t->feature_gate.lost;
			bool gap_ok = source_ns >= capture_ns && source_ns - capture_ns <= 250 * U_TIME_1MS_IN_NS;
			bool flags_ok = (capture.relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) != 0;
			bool session_ok = capture_ns >= t->slam_min_sample_ns && generation == t->slam_generation;
			bool guard_ok = rift_s_slam_guard_pose_usable(&capture.pose, &fusion);
			bool valid = sample_ok && gap_ok && flags_ok && session_ok && settled && guard_ok;
			if (!valid) {
				if (!settled)
					fail_paused++;
				else if (!sample_ok)
					fail_sample++;
				else if (!gap_ok)
					fail_gap++;
				else if (!flags_ok)
					fail_flags++;
				else if (!session_ok)
					fail_generation++;
				else
					fail_guard++;
			}
			bool standby = t->standby;
			struct xrt_pose world_capture;
			struct xrt_vec3 no_pose_position = rift_s_slam_guard_no_pose_position(
			    t->base.tracking_origin ? t->base.tracking_origin->initial_offset.position.y : 0.0f);
			// Recording must pass the same displacement/gravity checks as a displayed pose.
			// Saved landmarks must remain independent of VIO drift. Only explicit room setup
			// changes the map; normal operation verifies against those saved landmarks.
			bool record = valid && t->world_setup &&
			              !t->slam_guard.world_transition &&
			              rift_s_slam_guard_query(&t->slam_guard, &capture.pose, capture_ns, &fusion,
			                                      &no_pose_position, &world_capture);
			bool match_now = !t->standby;
			// Where the head is, unless head tracking slipped: a slip of a few centimetres is what this looks for.
			// Now and then the whole map all the same, in case it is somewhere else.
			struct xrt_pose expected;
			// Tracking in the known room is off by its drift only. After a restart, the head may have moved meanwhile.
			const float expected_error_m = t->slam_guard.boundary_confirmed ? 0.03f : 0.15f;
			const bool at_hint = valid && !t->world_setup && !t->slam_guard.boundary_confirmed &&
			                     t->slam_guard.state == RIFT_S_SLAM_GUARD_TRACKING &&
			                     rift_s_room_hint_wanted(&t->room_hint, generation);
			bool near_only = valid && !t->world_setup && t->slam_guard.world_valid &&
			                 t->slam_guard.state == RIFT_S_SLAM_GUARD_TRACKING &&
			                 (near_misses < 3 || near_misses % 4 != 3);
			if (at_hint) {
				near_only = true;
				math_pose_transform(&t->room_hint.world_from_slam, &capture.pose, &expected);
			} else if (near_only) {
				math_pose_transform(&t->slam_guard.align, &capture.pose, &expected);
			}
			os_mutex_unlock(&t->mutex);
			if (!match_now) {
				// Frozen attempts/diagnostics show the skip; the shared loop tail still releases the
				// frames, refreshes the status file and yields.
				for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++)
					xrt_frame_reference(&frames[eye], NULL);
				world_write_status(t);
				os_nanosleep(20 * U_TIME_1MS_IN_NS);
				os_thread_helper_lock(&t->world_thread);
				continue;
			}
			rift_s_world_anchor_record_rig_frames(t->world_anchor, (const struct xrt_frame *const *)frames,
			                                      RIFT_S_CAMERA_COUNT, valid ? &capture.pose : NULL);
			struct rift_s_world_anchor_result result = {0};
			const timepoint_ns search_ns = os_monotonic_get_ns();
			bool processed = false;
			if (near_only && !record) {
				processed = rift_s_world_anchor_has_map(t->world_anchor) &&
				            rift_s_world_anchor_find_near(t->world_anchor, (const struct xrt_frame *const *)frames,
				                                          RIFT_S_CAMERA_COUNT, &capture.pose.orientation,
				                                          &expected, expected_error_m, &result);
			} else if (record || rift_s_world_anchor_has_map(t->world_anchor)) {
				processed = rift_s_world_anchor_process_rig_gravity(
				    t->world_anchor, (const struct xrt_frame *const *)frames, RIFT_S_CAMERA_COUNT,
				    record ? &world_capture : NULL, valid ? &capture.pose.orientation : NULL, &result);
			}
			const double search_ms = (double)(os_monotonic_get_ns() - search_ns) / U_TIME_1MS_IN_NS;
			// One camera alone can be wrong by a decimetre, and then the next look there says the same.
			const bool hint_missed = at_hint && (!processed || !result.relocalized || result.sure_cameras < 2);
			if (!at_hint) near_misses = processed ? 0 : near_misses + 1;
			attempts++;
			usable += valid;
			os_mutex_lock(&t->mutex);
			if (hint_missed) rift_s_room_hint_missed(&t->room_hint);
			t->world_diagnostics = (struct rift_s_world_diagnostics){
			    .attempts = attempts, .usable = usable, .capture_ns = capture_ns, .sample_ns = source_ns,
			    .fail_paused = fail_paused, .fail_sample = fail_sample, .fail_gap = fail_gap,
			    .fail_flags = fail_flags, .fail_generation = fail_generation, .fail_guard = fail_guard,
			    .pose_valid = valid, .pose_flags = capture.relation_flags, .history_result = history_result, .result = result};
			os_mutex_unlock(&t->mutex);
			// Looks at the whole map have an interval of their own, or the quick ones in between would hide them all.
			const bool whole_map = !near_only || record;
			timepoint_ns *last_log_ns = whole_map ? &last_whole_map_log_ns : &last_attempt_log_ns;
			if (capture_ns - *last_log_ns >= (whole_map ? 5 : 1) * U_TIME_1S_IN_NS) {
				*last_log_ns = capture_ns;
				RIFT_S_INFO("World attempt=%" PRIu64 " usable=%" PRIu64
				            " pose_valid=%d sample_gap_ms=%.1f search=%s search_ms=%.1f"
				            " standby=%d keyframes=%u features=%u/%u/%u/%u/%u matches=%u/%u/%u/%u/%u "
				            "inliers=%u/%u/%u/%u/%u"
				            " points_by_camera=%u/%u/%u/%u/%u support=%u stereo=%u triangulated=%u "
				            "error_px=%.3f held_back_cm=%.1f record=%d matched=%d confirmations=%u rejection=%s "
				            "fail=%" PRIu64 "/%" PRIu64 "/%" PRIu64 "/%" PRIu64 "/%" PRIu64 "/%" PRIu64 " with_learned=%d",
				            attempts, usable, valid,
				            source_ns > 0 ? (double)(source_ns - capture_ns) / U_TIME_1MS_IN_NS : -1.0,
				            at_hint ? "found" : near_only && !record ? "near" : "all", search_ms, standby, result.keyframes, result.features[0], result.features[1],
				            result.features[2], result.features[3], result.features[4],
				            result.matches[0], result.matches[1], result.matches[2], result.matches[3],
				            result.matches[4], result.inliers[0], result.inliers[1], result.inliers[2],
				            result.inliers[3], result.inliers[4], result.camera_points[0],
				            result.camera_points[1], result.camera_points[2], result.camera_points[3],
				            result.camera_points[4], result.supporting_cameras, result.stereo_matches,
				            result.triangulated, result.max_reprojection_px, 100 * result.held_back_m, record,
				            result.relocalized, t->world_confirmations, result.rejection ? result.rejection : "none",
				            fail_paused, fail_sample, fail_gap, fail_flags, fail_generation, fail_guard,
				            result.with_learned);
			}
			if (processed && result.recorded) {
				os_mutex_lock(&t->mutex);
				bool setup = t->world_setup;
				t->world_map_available = true;
				os_mutex_unlock(&t->mutex);
				if (!setup) {
					bool saved = rift_s_world_anchor_save(t->world_anchor);
					os_mutex_lock(&t->mutex);
					t->world_storage_failed = !saved;
					os_mutex_unlock(&t->mutex);
				}
				RIFT_S_INFO("World keyframe recorded count=%u", result.keyframes);
			}
			struct xrt_pose learn_pose;
			bool learn = false;
			if (processed && result.relocalized && valid && !record && !hint_missed) {
				struct xrt_pose inverse, candidate;
				math_pose_invert(&capture.pose, &inverse);
				math_pose_transform(&result.world_from_imu, &inverse, &candidate);
				struct xrt_vec3 up = {0, 1, 0}, world_up;
				math_quat_rotate_vec3(&candidate.orientation, &up, &world_up);
				os_mutex_lock(&t->mutex);
				if (generation == t->slam_generation && !t->standby && !t->slam_paused &&
				    !t->slam_restart_pending && !t->feature_gate.lost &&
				    world_up.y > 0.9961947f) {
					rift_s_slam_guard_yaw_of(&candidate.orientation, &candidate.orientation);
					struct xrt_vec3 rotated;
					math_quat_rotate_vec3(&candidate.orientation, &capture.pose.position, &rotated);
					candidate.position = m_vec3_sub(result.world_from_imu.position, rotated);
					// What a single camera says may agree with the known place, but doesn't correct it.
					const bool only_agrees = t->slam_guard.boundary_confirmed && result.sure_cameras < 2;
					bool consistent =
					    t->world_confirmations > 0 && t->world_candidate_generation == generation &&
					    capture_ns > t->world_candidate_ns &&
					    capture_ns - t->world_candidate_ns <= RIFT_S_WORLD_VOTE_AGE_NS &&
					    m_vec3_len(m_vec3_sub(candidate.position, t->world_candidate.position)) <
					        0.04f &&
					    world_rotation_difference(&candidate.orientation,
					                              &t->world_candidate.orientation) < DEG_TO_RAD(3);
					if (!only_agrees) {
						t->world_confirmations = consistent ? t->world_confirmations + 1 : 1;
						t->world_candidate = candidate;
						t->world_candidate_generation = generation;
						t->world_candidate_ns = capture_ns;
					}
					// The quick looks near the last place expect an answer there, so they don't count.
					bool room_agreed = false;
					if (whole_map && !t->slam_guard.boundary_confirmed) {
						if (t->room_votes_generation != generation) {
							U_ZERO(&t->room_votes);
							t->room_votes_generation = generation;
						}
						uint32_t agree, other;
						room_agreed = rift_s_room_votes_add(&t->room_votes, &candidate, &capture.pose.position,
						                                    capture_ns, &agree, &other);
						RIFT_S_INFO("Room vote: head at (%.2f,%.2f,%.2f) turned %.1f deg, %u agree, %u elsewhere, "
						            "confirmations=%u inliers=%u/%u/%u/%u/%u error_px=%.2f",
						            result.world_from_imu.position.x, result.world_from_imu.position.y,
						            result.world_from_imu.position.z,
						            RAD_TO_DEG(2 * atan2f(candidate.orientation.y, candidate.orientation.w)), agree,
						            other, t->world_confirmations, result.inliers[0], result.inliers[1],
						            result.inliers[2], result.inliers[3], result.inliers[4],
						            result.max_reprojection_px);
						rift_s_room_hint_set(&t->room_hint, &candidate, generation, &capture.pose,
						                     capture_ns);
					} else if (at_hint && !t->slam_guard.boundary_confirmed) {
						RIFT_S_INFO("Room seen there again: head at (%.2f,%.2f,%.2f) turned %.1f deg, "
						            "confirmations=%u inliers=%u/%u/%u/%u/%u",
						            result.world_from_imu.position.x, result.world_from_imu.position.y,
						            result.world_from_imu.position.z,
						            RAD_TO_DEG(2 * atan2f(candidate.orientation.y, candidate.orientation.w)),
						            t->world_confirmations, result.inliers[0], result.inliers[1],
						            result.inliers[2], result.inliers[3], result.inliers[4]);
						rift_s_room_hint_seen(&t->room_hint, &candidate);
					} else if (t->slam_guard.boundary_confirmed) {
						U_ZERO(&t->room_votes);
					}
					// Measured before the candidate is used, which changes what it is compared to.
					float drift_m, drift_rad;
					const bool drift_known =
					    rift_s_slam_guard_correction(&t->slam_guard, &candidate, &drift_m, &drift_rad);
					// Of a room that is known well by now, learn the sides that are hard to recognise in this light.
					if (!t->slam_guard.boundary_confirmed || agrees_generation != generation) {
						agrees = 0;
						agrees_since_ns = capture_ns;
						agrees_generation = generation;
					} else if (!only_agrees && !(drift_known && drift_m < 0.03f && drift_rad < DEG_TO_RAD(1.5))) {
						agrees /= 2; // A single look can be off by that much.
					} else if (!only_agrees) {
						agrees = MIN(agrees + 1, 2 * RIFT_S_WORLD_LEARN_AFTER_LOOKS);
						uint32_t inliers = 0;
						for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++)
							inliers += result.inliers[eye];
						learn = u_tune_on(U_TUNE_LEARN_ROOM) && near_only && !t->world_setup &&
						        !t->slam_guard.world_transition &&
						        t->slam_guard.state == RIFT_S_SLAM_GUARD_TRACKING &&
						        agrees >= RIFT_S_WORLD_LEARN_AFTER_LOOKS &&
						        capture_ns - agrees_since_ns >= RIFT_S_WORLD_LEARN_AFTER_NS &&
						        capture_ns - learn_tried_ns >= RIFT_S_WORLD_LEARN_EVERY_NS &&
						        inliers < RIFT_S_WORLD_LEARN_BELOW_INLIERS;
						math_pose_transform(&t->slam_guard.align, &capture.pose, &learn_pose);
					}
					const bool near_last_place =
					    t->room_wait && !t->room_first && m_vec3_len(m_vec3_sub(result.world_from_imu.position,
					                                          t->room_wait_position)) < RIFT_S_ROOM_WAIT_NEAR_M;
					if (only_agrees) {
						if (drift_known && drift_m + result.held_back_m < 0.05f && drift_rad < DEG_TO_RAD(1.5)) {
							t->world_agreed_ns = os_monotonic_get_ns();
						} else {
							RIFT_S_INFO("One camera alone sees the room elsewhere, not followed: "
							            "correction_at_head_cm=%.1f correction_deg=%.2f inliers=%u/%u/%u/%u/%u",
							            100 * drift_m, RAD_TO_DEG(drift_rad), result.inliers[0], result.inliers[1],
							            result.inliers[2], result.inliers[3], result.inliers[4]);
						}
					// Verification needs the same three agreeing votes as recognition. One
					// displaced solution must not revoke bounds and re-place the dashboard.
					} else if (t->slam_guard.boundary_confirmed) {
						if (drift_known && drift_m < RIFT_S_SLAM_GUARD_WORLD_DRIFT_M &&
						    drift_rad < DEG_TO_RAD(3)) {
							t->world_agreed_ns = os_monotonic_get_ns();
						}
						float slow_m, slow_rad;
						if (rift_s_slam_guard_vote_world(&t->slam_guard, &candidate, capture_ns, &slow_m,
						                                 &slow_rad)) {
							RIFT_S_INFO("Following the saved room slowly, off by %.1f cm %.2f deg",
							            slow_m * 100, RAD_TO_DEG(slow_rad));
						}
						if (rift_s_slam_guard_verify_world(&t->slam_guard, &candidate, t->world_confirmations)) {
							// Still in place, or not enough votes yet.
						} else if (rift_s_slam_guard_follow_world(&t->slam_guard, &candidate)) {
							// These are the votes that recognition asks for, so they can also correct it.
							RIFT_S_WARN("Head tracking drifted, following the saved room: "
							            "correction_at_head_cm=%.1f correction_deg=%.2f",
							            100 * drift_m, RAD_TO_DEG(drift_rad));
						} else {
							t->world_alignment_changed = true;
							t->world_last_verify_ns = 0;
							RIFT_S_WARN("Saved room alignment changed across three votes; boundary unavailable until reconfirmed: "
							            "correction_at_head_cm=%.1f correction_deg=%.2f known=%d",
							            100 * drift_m, RAD_TO_DEG(drift_rad), drift_known);
						}
						if (t->world_confirmations >= 3) t->world_confirmations = 0;
					} else if ((room_agreed || t->world_confirmations >= (near_last_place ? 2u : 3u)) &&
					           (!at_hint || rift_s_room_hint_is_new_picture(&t->room_hint, &capture.pose, capture_ns)) &&
					           t->slam_guard.state == RIFT_S_SLAM_GUARD_TRACKING) {
						if (t->world_alignment_changed) {
							RIFT_S_WARN("Saved room alignment confirmed by a second set of votes: "
							            "correction_at_head_cm=%.1f correction_deg=%.2f known=%d",
							            100 * drift_m, RAD_TO_DEG(drift_rad), drift_known);
						}
						rift_s_slam_guard_set_world(&t->slam_guard, &candidate);
						rift_s_tracker_tell_room_moves(t);
						t->world_alignment_changed = false;
						t->world_agreed_ns = os_monotonic_get_ns();
						RIFT_S_INFO(
						    "World relocalized inliers=%u/%u error_px=%.3f "
						    "transform=(%.4f,%.4f,%.4f)",
						    result.inliers[0], result.inliers[1], result.max_reprojection_px,
						    candidate.position.x, candidate.position.y, candidate.position.z);
					}
				} else {
					t->world_confirmations = 0;
				}
				os_mutex_unlock(&t->mutex);
			} else if (!record) {
				// A picture in which the room isn't found, such as of a plain wall or a fast turn, says nothing
				// against the votes so far. They only count if they agree with each other. A bad pose or a
				// paused/replaced session breaks the run.
				os_mutex_lock(&t->mutex);
				if (!settled || !session_ok || (sample_ok && flags_ok && !guard_ok) ||
				    t->world_candidate_generation != t->slam_generation ||
				    capture_ns - t->world_candidate_ns > RIFT_S_WORLD_VOTE_AGE_NS)
					t->world_confirmations = 0;
				os_mutex_unlock(&t->mutex);
			}
			if (learn) {
				learn_tried_ns = capture_ns;
				world_learn(t, (const struct xrt_frame *const *)frames, &capture.pose.orientation, &learn_pose);
			}
		}
		for (int eye = 0; eye < RIFT_S_CAMERA_COUNT; eye++)
			xrt_frame_reference(&frames[eye], NULL);
		world_write_status(t);
		os_nanosleep(20 * U_TIME_1MS_IN_NS);
		os_thread_helper_lock(&t->world_thread);
	}
	os_thread_helper_unlock(&t->world_thread);
	return NULL;
}

void
rift_s_tracker_start(struct rift_s_tracker *t)
{
	os_mutex_lock(&t->mutex);
	t->ready_for_data = true;
	os_mutex_unlock(&t->mutex);

	// Reconnect path: device_lost joined the worker without destroying its helper, so restart it for
	// fresh captures. start() fails while already running, making normal startup a no-op here.
	if (t->world_thread_initialized && !os_thread_helper_is_running(&t->world_thread)) {
		if (os_thread_helper_start(&t->world_thread, rift_s_world_thread, t) != 0) {
			RIFT_S_WARN("Failed to restart world worker after reconnect");
		} else {
			RIFT_S_INFO("World worker restarted");
		}
	}
}

void
rift_s_tracker_imu_finish(struct rift_s_tracker *t)
{
	os_mutex_lock(&t->mutex);
	/* Clearing the hw2mono clock disabled sending camera frames, preventing deadlocks on shutdown
	 * if the IMU data stops before camera frames do */
	t->have_hw2mono = false;
	t->valid_clock_observations = 0;
	os_mutex_unlock(&t->mutex);
}
