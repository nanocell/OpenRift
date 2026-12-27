// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The checkbox "Force VR View Window open on start": SteamVR's window on the PC with what the headset shows.
 *
 * SteamVR remembers whether the window is open, but often notes that it is closed while SteamVR itself is quitting.
 * With the box ticked, the driver switches SteamVR's setting on at each start. Without it, nothing here touches the
 * setting. Whoever closes the window during a session keeps it closed until the next start.
 *
 * Include openvr.h or openvr_driver.h first. The two cannot be included together, so this needs either.
 */
#pragma once

#include "os/os_file.h"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <string>

//! The box is ticked while this file exists.
inline std::string
rift_s_vr_view_path()
{
	char home[1024];
	if (!os_file_config_home(home, sizeof(home)))
		return {};
	return std::string(home) + "/monado/rifts-force-vr-view";
}

inline bool
rift_s_vr_view_forced()
{
	const std::string path = rift_s_vr_view_path();
	std::error_code error;
	return !path.empty() && std::filesystem::exists(path, error);
}

inline bool
rift_s_vr_view_force(bool on)
{
	const std::string path = rift_s_vr_view_path();
	if (path.empty())
		return false;
	std::error_code error;
	if (!on) {
		std::filesystem::remove(path, error);
		return !error;
	}
	std::filesystem::create_directories(std::filesystem::path(path).parent_path(), error);
	FILE *file = fopen(path.c_str(), "w");
	return file && fclose(file) == 0;
}

//! Switches the window on if the box is ticked. @p log takes a format and arguments, as printf.
template <typename Settings, typename Log>
void
rift_s_vr_view_apply(Settings &settings, const char *when, Log log)
{
	if (!rift_s_vr_view_forced())
		return;
	vr::EVRSettingsError error = vr::VRSettingsError_None, ignored = vr::VRSettingsError_None;
	const bool before = settings.GetBool("steamvr", "showMirrorView", &ignored);
	if (!before)
		settings.SetBool("steamvr", "showMirrorView", true, &error);
	const bool after = settings.GetBool("steamvr", "showMirrorView", &ignored);
	log("VR View, %s: the setting was %s and is %s, error=%d\n", when, before ? "on" : "off", after ? "on" : "off",
	    int(error));
}

/*!
 * Watches during a session whether the window has come. SteamVR may read its setting only once, before the driver
 * has set it, so when the window is missing the setting is switched off and on again, one time.
 */
class RiftSVrView
{
	using Clock = std::chrono::steady_clock;
	using seconds = std::chrono::seconds;

	bool begun = false, forced = false, on = false, open = false, tried = false, off_and_on = false;
	Clock::time_point start{}, next{};

public:
	//! @p window tells whether the window is there. To be called often, it looks about once a second.
	template <typename Settings, typename Window, typename Log>
	void
	update(Settings &settings, Window window, Clock::time_point now, Log log)
	{
		if (!begun) {
			// Only what is ticked at the start counts. Ticking the box does not open a window at once.
			begun = true;
			forced = rift_s_vr_view_forced();
			start = now;
			if (forced)
				rift_s_vr_view_apply(settings, "after the start", log);
			on = forced;
		}
		if (!forced || now < next)
			return;
		next = now + seconds(1);
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		if (off_and_on) {
			off_and_on = false;
			settings.SetBool("steamvr", "showMirrorView", true, &error);
			on = true;
			log("VR View: the setting is on again, error=%d\n", int(error));
			return;
		}
		const bool is_on = settings.GetBool("steamvr", "showMirrorView", &error), is_open = window();
		const double after = std::chrono::duration<double>(now - start).count();
		if (is_on != on)
			log("VR View: the setting went %s after %.0f s\n", is_on ? "on" : "off", after);
		if (is_open != open)
			log("VR View: the window %s after %.0f s\n", is_open ? "is open" : "has closed", after);
		on = is_on;
		// Once it was there, or was switched off, its absence is the user's wish.
		tried = tried || is_open || !is_on;
		open = is_open;
		if (tried || now - start < seconds(10))
			return;
		tried = off_and_on = true;
		log("VR View: no window after %.0f s though the setting is on, switching it off and on\n", after);
		settings.SetBool("steamvr", "showMirrorView", false, &error);
	}
};
