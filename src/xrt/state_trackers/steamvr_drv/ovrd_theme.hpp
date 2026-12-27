// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What surrounds the user while no game runs: the choice made in RiftS-Setup, and when to act on it.
 *
 * RiftS-Setup leaves the choice in a file, so that it works whether SteamVR runs or not. The driver looks at it
 * when it starts and monado-surroundings while SteamVR runs. SteamVR's settings remember which choice was carried
 * out, so what the user changes in SteamVR afterwards stays.
 */
#pragma once

#include "os/os_file.h"

#include <cstdio>
#include <ctime>
#include <exception>
#include <filesystem>
#include <optional>
#include <string>

enum class RiftSTheme
{
	Island, //!< A low-poly island in the sea, a model with real depth.
	Grid,   //!< A dark floor with a grid, a picture.
	Home,   //!< SteamVR Home.
	Still,  //!< The island without anything that moves, drawn by SteamVR itself.
};

inline const char *
rift_s_theme_name(RiftSTheme theme)
{
	switch (theme) {
	case RiftSTheme::Island: return "island";
	case RiftSTheme::Grid: return "grid";
	case RiftSTheme::Still: return "still";
	default: return "home";
	}
}

inline std::optional<RiftSTheme>
rift_s_theme_from_name(const std::string &name)
{
	for (auto theme : {RiftSTheme::Island, RiftSTheme::Grid, RiftSTheme::Home, RiftSTheme::Still})
		if (name == rift_s_theme_name(theme))
			return theme;
	return {};
}

//! The user's choice. The moment makes choosing the same theme again a new choice.
struct RiftSThemeChoice
{
	RiftSTheme theme;
	long long moment;

	//! How SteamVR's settings remember it.
	std::string
	mark() const
	{
		return std::string(rift_s_theme_name(theme)) + " " + std::to_string(moment);
	}
};

//! SteamVR takes paths as UTF-8.
inline std::string
rift_s_theme_utf8(const std::filesystem::path &path)
{
	const auto text = path.u8string(); // Of char8_t since C++20.
	return std::string(text.begin(), text.end());
}

//! Text that is not UTF-8 gives a path that exists nowhere, instead of an exception.
inline std::filesystem::path
rift_s_theme_from_utf8(const std::string &text)
{
	try {
		return std::filesystem::u8path(text);
	} catch (const std::exception &) {
		return "unreadable";
	}
}

inline std::string
rift_s_theme_path()
{
	char home[1024];
	if (!os_file_config_home(home, sizeof(home)))
		return {};
	return std::string(home) + "/monado/rifts-theme";
}

inline std::optional<RiftSThemeChoice>
rift_s_theme_read()
{
	const std::string path = rift_s_theme_path();
	FILE *file = path.empty() ? nullptr : fopen(path.c_str(), "r");
	if (!file)
		return {};
	char name[16] = "";
	long long moment = 0;
	const int count = fscanf(file, "%15s %lld", name, &moment);
	fclose(file);
	const auto theme = rift_s_theme_from_name(name);
	if (count != 2 || !theme)
		return {};
	return RiftSThemeChoice{*theme, moment};
}

inline bool
rift_s_theme_write(RiftSTheme theme)
{
	const std::string path = rift_s_theme_path(), temporary = path + ".tmp";
	if (path.empty())
		return false;
	std::error_code error;
	std::filesystem::create_directories(std::filesystem::path(path).parent_path(), error);
	long long moment = (long long)std::time(nullptr);
	if (const auto before = rift_s_theme_read(); before && before->moment >= moment)
		moment = before->moment + 1;
	FILE *file = fopen(temporary.c_str(), "w");
	if (!file)
		return false;
	const bool written = fprintf(file, "%s %lld\n", rift_s_theme_name(theme), moment) > 0;
	return fclose(file) == 0 && written && os_file_replace(temporary.c_str(), path.c_str());
}

//! Is this SteamVR background one of the pictures that come with this driver, in whatever folder?
inline bool
rift_s_theme_is_ours(const std::filesystem::path &background)
{
	return background.parent_path().filename() == "backgrounds" &&
	       (background.filename() == "island.png" || background.filename() == "horizon.png");
}

//! What SteamVR's settings say.
struct RiftSThemeState
{
	std::string mark;                 //!< The choice that was carried out last, empty before the first.
	std::filesystem::path background; //!< SteamVR's background picture, may be empty.
	bool background_exists = false; //!< Only looked up for our own pictures. Others may be on a slow network.
	bool offered = false; //!< An earlier version, with the grid only, has set its picture once.
};

//! The theme to set now, if any.
inline std::optional<RiftSTheme>
rift_s_theme_due(const std::optional<RiftSThemeChoice> &choice, const RiftSThemeState &state)
{
	if (choice && choice->mark() != state.mark)
		return choice->theme;
	const bool ours = rift_s_theme_is_ours(state.background);
	// The driver's folder was moved.
	if (ours && !state.background_exists)
		return choice                                       ? choice->theme
		       : state.background.filename() == "island.png" ? RiftSTheme::Island
		                                                     : RiftSTheme::Grid;
	// Nothing was chosen yet. A picture of the user's own stays, and so does one they have removed.
	if (!choice && state.mark.empty() && (ours || (state.background.empty() && !state.offered)))
		return RiftSTheme::Island;
	return {};
}
