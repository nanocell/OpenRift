// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The checkbox "Start the island before your room is recognized".
 *
 * With it the island comes as soon as head tracking runs, and SteamVR's boundary is hidden until its place is known.
 * Without it "..." stays until the room is recognised, but not for longer than 20 seconds.
 */
#pragma once

#include "os/os_file.h"

#include <cstdio>
#include <filesystem>
#include <string>

//! The box is ticked while this file does not exist.
inline std::string
rift_s_wait_for_room_path()
{
	char home[1024];
	if (!os_file_config_home(home, sizeof(home)))
		return {};
	return std::string(home) + "/monado/rifts-wait-for-room";
}

inline bool
rift_s_starts_early()
{
	const std::string path = rift_s_wait_for_room_path();
	std::error_code error;
	return path.empty() || !std::filesystem::exists(path, error);
}

inline bool
rift_s_start_early(bool on)
{
	const std::string path = rift_s_wait_for_room_path();
	if (path.empty())
		return false;
	std::error_code error;
	if (on) {
		std::filesystem::remove(path, error);
		return !error;
	}
	std::filesystem::create_directories(std::filesystem::path(path).parent_path(), error);
	FILE *file = fopen(path.c_str(), "w");
	return file && fclose(file) == 0;
}
