/*
 * Copyright 2013, Fredrik Hultin.
 * Copyright 2013, Jakob Bornecrantz.
 * Copyright 2016 Philipp Zabel
 * Copyright 2019-2022 Jan Schmidt
 * SPDX-License-Identifier: BSL-1.0
 *
 * OpenHMD - Free and Open Source API and drivers for immersive technology.
 */

/*!
 * @file
 * @brief  Oculus Rift S Driver Internal Interface
 * @author Jan Schmidt <jan@centricular.com>
 * @ingroup drv_rift_s
 */

#pragma once

#include "os/os_threading.h"
#include "util/u_logging.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_frame.h"
#include "xrt/xrt_frameserver.h"
#include "xrt/xrt_prober.h"
#include "xrt/xrt_tracking.h"

#include "rift_s_firmware.h"
#include "rift_s_protocol.h"
#include "rift_s_radio.h"
#include "rift_s_haptics.h"
#include "rift_s_tracker.h"
#include "rift_s_motion.h"
#include "rift_s_last_seconds.h"

#ifndef RIFT_S_H
#define RIFT_S_H

#ifdef __cplusplus
extern "C" {
#endif

struct rift_s_hmd;
struct rift_s_controller;
struct rift_s_camera;

extern enum u_logging_level rift_s_log_level;

#define RIFT_S_TRACE(...) U_LOG_IFL_T(rift_s_log_level, __VA_ARGS__)
#define RIFT_S_DEBUG(...) U_LOG_IFL_D(rift_s_log_level, __VA_ARGS__)
#define RIFT_S_INFO(...) U_LOG_IFL_I(rift_s_log_level, __VA_ARGS__)
#define RIFT_S_WARN(...) U_LOG_IFL_W(rift_s_log_level, __VA_ARGS__)
#define RIFT_S_ERROR(...) U_LOG_IFL_E(rift_s_log_level, __VA_ARGS__)

#define MAX_TRACKED_DEVICES 2

#define HMD_HID 0
#define STATUS_HID 1
#define CONTROLLER_HID 2

/* All HMD Configuration / calibration info */
struct rift_s_hmd_config
{
	rift_s_panel_info_t panel_info;
	int proximity_threshold;

	/* Camera calibration block from firmware */
	struct rift_s_camera_calibration_block camera_calibration;

	struct rift_s_imu_config_info_t imu_config_info;
	struct rift_s_imu_calibration imu_calibration;

	/* Lens optical centres from firmware block 0x12, in native panel pixels
	 * (2560x1440, left eye first). Only valid if lens_centers_valid. */
	bool lens_centers_valid;
	struct xrt_vec2 lens_center_px[2];
};

/* Structure to track online devices and type */
struct rift_s_tracked_device
{
	uint64_t device_id;
	rift_s_device_type device_type;
};

//! Hides short flickers of the proximity sensor, which happen while the headset is moved on the head.
#define RIFT_S_OFF_HEAD_DELAY_NS (2LL * U_TIME_1S_IN_NS)

struct rift_s_presence
{
	bool known; //!< A sensor value has arrived since the headset connected.
	bool sensor;
	bool worn;
	timepoint_ns off_since_ns;
};

//! Record a sensor value.
void
rift_s_presence_sensor(struct rift_s_presence *p, bool sensor, timepoint_ns now_ns);

//! Returns true when @ref rift_s_presence::worn is known, updated to @p now_ns.
bool
rift_s_presence_update(struct rift_s_presence *p, timepoint_ns now_ns);

struct rift_s_system
{
	struct xrt_tracking_origin base;
	struct xrt_reference ref;

	/* Packet processing thread */
	struct os_thread_helper oth;
	//! Not needed for anything, NULL if it can't be read.
	struct rift_s_firmware_log *firmware_log;
	struct os_hid_device *handles[3];
	//! Borrowed from the instance, which outlives all registered devices.
	struct xrt_prober *prober;
	char serial[XRT_DEVICE_NAME_LEN];
	//! Atomic so pose callbacks never invert the system/controller lock order.
	xrt_atomic_s32_t transport_online;
	uint32_t read_errors[3];
	timepoint_ns read_retry_ns[3];
	uint64_t last_keep_alive;
	// Raw proximity diagnostics must stay independent of the bench override.
	uint64_t last_proximity_log_ns;
	bool physical_proximity;
	//! What the rest of the driver sees: put on counts at once, taken off after RIFT_S_OFF_HEAD_DELAY_NS.
	struct rift_s_presence presence;

	//! For the log when the headset disappears.
	timepoint_ns last_read_ns, last_keep_alive_ok_ns;
	struct rift_s_last_seconds last_seconds;
	uint32_t keep_alive_errors;
	//! Reconnecting without the USB 3 part: its absence has been logged, the panel has been switched off.
	bool usb3_missing_logged, panel_dark;
	//! Attempts since the last loss that failed after the headset was switched on.
	uint32_t reconnect_failures;

	/* state tracking for tracked devices on our radio link */
	int num_active_tracked_devices;
	struct rift_s_tracked_device tracked_device[MAX_TRACKED_DEVICES];

	/* Radio comms manager */
	rift_s_radio_state radio_state;
	// Requests are protected by dev_mutex; only the USB thread touches the radio queue.
	struct rift_s_haptic_radio haptics[MAX_TRACKED_DEVICES];

	/* Device lock protects device access */
	struct os_mutex dev_mutex;

	/* All configuration data for the HMD, stored
	 * here for sharing to child objects */
	struct rift_s_hmd_config hmd_config;

	/* 3dof/SLAM tracker that provides HMD pose */
	struct rift_s_tracker *tracker;

	/* HMD device */
	struct rift_s_hmd *hmd;

	/* Controller devices */
	struct rift_s_controller *controllers[MAX_TRACKED_DEVICES];
	//! Shared controller motion cache, fed at IMU capture time.
	struct rift_s_motion *motion;

	/* Video feed handling */
	struct xrt_frame_context xfctx;
	//! Camera nodes can be replaced without destroying SLAM/constellation consumers.
	struct xrt_frame_context camera_context;
	struct rift_s_camera *cam;
};

struct rift_s_system *
rift_s_system_create(struct xrt_prober *xp,
                     const unsigned char *hmd_serial_no,
                     struct os_hid_device *hid_hmd,
                     struct os_hid_device *hid_status,
                     struct os_hid_device *hid_controllers);

struct os_hid_device *
rift_s_system_hid_handle(struct rift_s_system *sys);
rift_s_radio_state *
rift_s_system_radio(struct rift_s_system *sys);

struct rift_s_tracker *
rift_s_system_get_tracker(struct rift_s_system *sys);

bool
rift_s_system_is_online(struct rift_s_system *sys);

struct xrt_device *
rift_s_system_get_hmd(struct rift_s_system *sys);
void
rift_s_system_remove_hmd(struct rift_s_system *sys);

struct xrt_device *
rift_s_system_get_controller(struct rift_s_system *sys, int index);
xrt_result_t
rift_s_system_set_haptic(struct rift_s_system *sys, unsigned hand, uint64_t device_id,
                         const struct xrt_output_value_vibration *value);

void
rift_s_system_remove_controller(struct rift_s_system *sys, struct rift_s_controller *ctrl);

struct xrt_device *
rift_s_system_get_hand_tracking_device(struct rift_s_system *sys);

void
rift_s_system_reference(struct rift_s_system **dst, struct rift_s_system *src);

#ifdef __cplusplus
}
#endif

#endif
