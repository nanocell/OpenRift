// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What the headset's firmware says about itself, for our log.
 * @ingroup drv_rift_s
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

//! Makes lines of what arrives in pieces.
struct rift_s_firmware_lines
{
	char line[240];
	size_t length;
};

//! Returns true when this byte ends a line, which is then in @ref rift_s_firmware_lines::line until the next call.
bool
rift_s_firmware_lines_add(struct rift_s_firmware_lines *l, char c);

//! How many lines may still be written. All zero at the start.
struct rift_s_firmware_budget
{
	bool started;
	int64_t free_ns;
};

//! Returns whether one more line fits: many at once, but only a few per second in the long run.
bool
rift_s_firmware_budget_take(struct rift_s_firmware_budget *b, int64_t now_ns);

struct rift_s_firmware_log;

/*!
 * Copies the headset's log lines into ours, from a thread of its own, for as long as it exists. They come over a serial
 * port of the headset, which is only read. The headset keeps about 50 lines, so they are read all the time. The port
 * goes and comes back with the headset. Only on Windows, NULL elsewhere. Nothing is opened or read unless the setting in
 * rift_s_firmware_log_switch.h or the tuning value headset_log is on.
 */
struct rift_s_firmware_log *
rift_s_firmware_log_create(void);

//! Takes at most about two seconds, even when the port is stuck.
void
rift_s_firmware_log_destroy(struct rift_s_firmware_log *log);

#ifdef __cplusplus
}
#endif
