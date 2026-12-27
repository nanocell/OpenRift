// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Records the cameras and motion sensor for three minutes when the user asks for it in the OpenRift menu.
 *
 * Each recording is a folder of its own in %LOCALAPPDATA%/monado/recordings, with head-tracking.bin (see
 * t_slam_recorder.hpp) and light-points.bin (see constellation/internal/recorder.h), on the same clock. The pictures
 * show the user and their room: nothing sends them anywhere.
 *
 * Besides those of t_slam_recorder.hpp, head-tracking.bin has these records:
 *   'X' exposure of the 'F' records that follow it: i64 time on the headset's clock, for each of the five cameras
 *       in the headset's own order: u16 exposure, u8 gain in 1/16
 *   'K' motion sensor before any correction, for the 'I' record that follows it: 3 i16 acceleration, 3 i16 rotation,
 *       i16 temperature
 *   'Q' what makes those into the corrected ones: f32 acceleration scale, rotation scale, temperature scale and
 *       offset; 3 f32 acceleration offset, 3 f32 its change per degree, 9 f32 rectification, 3 f32 rotation offset, 9
 *       f32 rectification
 *   'H' head as reported to SteamVR: i64 time that it was asked for, 7 f32 pose, u8 relation flags
 *   'S' a step of the instructions began: i64 time, u8 its number, 0 while the user gets ready for the next
 *   'T' the values of the tuning page (see u_tune.h) at the start, and again at each change: i64 time, then text, a line
 *       name=value for every one. Those that head tracking starts again for only count from the next 'R'. The place of
 *       the motion sensor at the start is already in the 'C' records
 * @ingroup drv_rift_s
 */
#pragma once

#include "xrt/xrt_config_os.h"
#include "xrt/xrt_defines.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef XRT_OS_WINDOWS
#include "os/os_time.h" // windows.h
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum rift_s_recording_state
{
	RIFT_S_RECORDING_IDLE = 0,
	RIFT_S_RECORDING_ON = 1,
	RIFT_S_RECORDING_DISK_FULL = 2, //!< Not enough space for a whole recording.
	RIFT_S_RECORDING_FAILED = 3,
};

//! As Windows shows sizes: what it calls a GB is 1024 MB.
#define RIFT_S_RECORDING_GB (1024ULL * 1024 * 1024)
//! Five cameras of 640x480 at 30 Hz and what goes with them, 46.4 MB a second: for almost four minutes, or for three.
#define RIFT_S_RECORDING_GUIDED_BYTES (41 * RIFT_S_RECORDING_GB / 4)
#define RIFT_S_RECORDING_FREE_BYTES (33 * RIFT_S_RECORDING_GB / 4)
//! What has to be left on the disk after that.
#define RIFT_S_RECORDING_SPARE_BYTES (11 * RIFT_S_RECORDING_GB / 4)

/*!
 * Shared between the menu and the driver. The menu's program renews wanted_ms while it wants a recording, so nothing
 * goes on when that program ends, however it ends. Zeros at first.
 */
struct rift_s_recording_share
{
	volatile uint32_t wanted_ms; //!< 0 to stop.
	volatile uint32_t run;       //!< Another number for each recording.
	volatile uint32_t step;
	volatile uint32_t guided; //!< Longer than a free one.
	// Written by the driver, about the recording with this number.
	volatile uint32_t about_run;
	volatile uint32_t state;
	volatile uint32_t pictures;
	volatile uint32_t lost_pictures;
	volatile uint32_t megabytes;
	volatile uint32_t free_megabytes; //!< On the disk, when it was asked for. Of 1024 * 1024 bytes.
};

#define RIFT_S_RECORDING_SILENCE_MS 2000

static inline bool
rift_s_recording_wanted(const struct rift_s_recording_share *s, uint32_t now_ms)
{
	uint32_t wanted = s->wanted_ms;
	// The menu may have renewed it after now_ms was taken, so the difference can be below zero.
	return wanted != 0 && (int32_t)(now_ms - wanted) < RIFT_S_RECORDING_SILENCE_MS;
}

#ifdef XRT_OS_WINDOWS
static inline uint32_t
rift_s_recording_now_ms(void)
{
	return (uint32_t)(os_monotonic_get_ns() / 1000000) | 1;
}

//! Stays open until the program ends. NULL when Windows refuses.
static inline struct rift_s_recording_share *
rift_s_recording_share_open(const wchar_t *name)
{
	HANDLE handle = CreateFileMappingW(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0,
	                                   sizeof(struct rift_s_recording_share),
	                                   name != NULL ? name : L"Local\\rifts_recording_1");
	if (handle == NULL) {
		return NULL;
	}
	return (struct rift_s_recording_share *)MapViewOfFile(handle, FILE_MAP_ALL_ACCESS, 0, 0,
	                                                      sizeof(struct rift_s_recording_share));
}
#endif

struct rift_s_tracker;
struct rift_s_hmd_config;

//! Starts and stops recordings as wanted. To be called by the camera thread between two exposures.
void
rift_s_recording_update(struct rift_s_tracker *t);

//! Ends a recording that is still going on.
void
rift_s_recording_finish(struct rift_s_tracker *t);

//! Cheap when nothing is being recorded.
void
rift_s_recording_add(struct rift_s_tracker *t, char type, const void *contents, size_t size);

//! Adds a value to the contents of a record.
#define RIFT_S_RECORDING_PUT(BUFFER, USED, VALUE)                                                                      \
	do {                                                                                                           \
		memcpy((BUFFER) + (USED), &(VALUE), sizeof(VALUE));                                                    \
		(USED) += sizeof(VALUE);                                                                               \
	} while (0)

#ifdef __cplusplus
}
#endif
