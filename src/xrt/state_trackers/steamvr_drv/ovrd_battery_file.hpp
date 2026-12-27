// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The last battery level of each controller, for RiftS-Setup.
 *
 * Controllers report their battery only while the driver runs, so the driver leaves the level in a file.
 */
#pragma once

#include "os/os_file.h"

#include <cstdio>
#include <ctime>
#include <string>

struct RiftSBatteryLevel
{
	int percent = -1; //!< Negative when unknown.
	std::time_t measured = 0;
};

inline std::string
rift_s_battery_path(bool left)
{
	char home[1024];
	if (!os_file_config_home(home, sizeof(home)))
		return {};
	return std::string(home) + "/monado/rifts-battery-" + (left ? "left" : "right");
}

inline void
rift_s_battery_write(bool left, int percent)
{
	const std::string path = rift_s_battery_path(left), temporary = path + ".tmp";
	FILE *file = path.empty() ? nullptr : fopen(temporary.c_str(), "w");
	if (!file)
		return;
	const bool written = fprintf(file, "%d %lld\n", percent, (long long)std::time(nullptr)) > 0;
	if (fclose(file) == 0 && written)
		os_file_replace(temporary.c_str(), path.c_str());
}

inline RiftSBatteryLevel
rift_s_battery_read(bool left)
{
	const std::string path = rift_s_battery_path(left);
	FILE *file = path.empty() ? nullptr : fopen(path.c_str(), "r");
	if (!file)
		return {};
	int percent = -1;
	long long measured = 0;
	const int count = fscanf(file, "%d %lld", &percent, &measured);
	fclose(file);
	if (count != 2 || percent < 0 || percent > 100 || measured <= 0)
		return {};
	return {percent, (std::time_t)measured};
}

//! For example "left 85%", or "left 85% at 14:20" once the level is no longer current.
inline std::string
rift_s_battery_text(const RiftSBatteryLevel &level, std::time_t now)
{
	if (level.percent < 0)
		return {};
	std::string text = std::to_string(level.percent) + "%";
	const double age = std::difftime(now, level.measured);
	if (age >= 0 && age < 150) // The driver renews it every minute.
		return text;
	const std::tm *then = std::localtime(&level.measured);
	char when[32] = "";
	if (then)
		std::strftime(when, sizeof(when), age >= 0 && age < 20 * 3600 ? " at %H:%M" : " on %d %b %H:%M", then);
	return text + when;
}
