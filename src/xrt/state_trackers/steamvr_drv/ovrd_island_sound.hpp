// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  How loud the moving island is: a file that RiftS-Setup and the OpenRift menu write and the island reads.
 */
#pragma once

#include "os/os_file.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <string>

constexpr int kRiftSIslandVolume = 60; //!< Of 100, before the user chooses.

inline std::string
rift_s_island_volume_path()
{
	char home[1024];
	if (!os_file_config_home(home, sizeof(home)))
		return {};
	return std::string(home) + "/monado/rifts-island-volume";
}

//! 0 to 100, 0 is off.
inline int
rift_s_island_volume()
{
	const std::string path = rift_s_island_volume_path();
	FILE *file = path.empty() ? nullptr : fopen(path.c_str(), "r");
	if (!file)
		return kRiftSIslandVolume;
	int value = 0;
	const bool good = fscanf(file, "%d", &value) == 1;
	fclose(file);
	return good ? std::clamp(value, 0, 100) : kRiftSIslandVolume;
}

inline bool
rift_s_set_island_volume(int value)
{
	const std::string path = rift_s_island_volume_path(), temporary = path + ".tmp";
	if (path.empty())
		return false;
	std::error_code error;
	std::filesystem::create_directories(std::filesystem::path(path).parent_path(), error);
	FILE *file = fopen(temporary.c_str(), "w");
	if (!file)
		return false;
	const bool written = fprintf(file, "%d\n", std::clamp(value, 0, 100)) > 0;
	return fclose(file) == 0 && written && os_file_replace(temporary.c_str(), path.c_str());
}
