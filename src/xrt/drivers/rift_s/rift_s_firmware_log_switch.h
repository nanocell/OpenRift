// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The OpenRift app's setting "Debug: the headset's USB log", which the driver follows while it runs.
 * @ingroup drv_rift_s
 */
#pragma once

#include "os/os_file.h"

#include <stdbool.h>
#include <stdio.h>

//! It is on while this file exists, so off unless somebody switches it on.
static inline bool
rift_s_firmware_log_switch_path(char *out, size_t size)
{
	char home[1024];
	if (!os_file_config_home(home, sizeof(home))) {
		return false;
	}
	const int length = snprintf(out, size, "%s/monado/rifts-debug-headset-log", home);
	return length > 0 && (size_t)length < size;
}

static inline bool
rift_s_firmware_log_is_on(void)
{
	char path[1100];
	FILE *file = rift_s_firmware_log_switch_path(path, sizeof(path)) ? fopen(path, "r") : NULL;
	return file != NULL && fclose(file) == 0;
}

//! Returns whether it is now as wanted.
static inline bool
rift_s_firmware_log_switch(bool on)
{
	char home[1024], path[1100];
	if (!rift_s_firmware_log_switch_path(path, sizeof(path)) || !os_file_config_home(home, sizeof(home))) {
		return false;
	}
	if (on) {
		char folder[1100];
		snprintf(folder, sizeof(folder), "%s/monado", home);
		os_file_make_dir(folder);
		FILE *file = fopen(path, "w");
		return file != NULL && fclose(file) == 0;
	}
	remove(path);
	return !rift_s_firmware_log_is_on();
}
