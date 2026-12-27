// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Carries out the choice of ovrd_theme.hpp in SteamVR's settings.
 *
 * Include openvr.h or openvr_driver.h first. The two cannot be included together, so this needs either.
 */
#pragma once

#include "ovrd_theme.hpp"

/*!
 * Sets SteamVR's background to the theme that is due, if one is. @p resources is the driver's resources folder.
 * @p log takes a format and arguments, as printf. Returns false when it has to be tried again.
 */
template <typename Settings, typename Log>
bool
rift_s_theme_apply(Settings &settings, const std::filesystem::path &resources, Log log)
{
	namespace fs = std::filesystem;
	constexpr const char *steamvr = "steamvr", *driver = "driver_monado";
	auto text = [&](const char *section, const char *key) {
		char value[1024] = "";
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		settings.GetString(section, key, value, sizeof(value), &error);
		return std::string(error == vr::VRSettingsError_None ? value : "");
	};
	std::error_code ignored;
	vr::EVRSettingsError error = vr::VRSettingsError_None;
	const auto choice = rift_s_theme_read();
	RiftSThemeState state;
	state.mark = text(driver, "theme");
	state.background = rift_s_theme_from_utf8(text(steamvr, "background"));
	state.background_exists = rift_s_theme_is_ours(state.background) && fs::exists(state.background, ignored);
	state.offered = settings.GetBool(driver, "backgroundOffered", &error) && error == vr::VRSettingsError_None;
	const auto theme = rift_s_theme_due(choice, state);
	if (!theme)
		return true;

	error = vr::VRSettingsError_None;
	auto failed = [&] { return error != vr::VRSettingsError_None; };
	if (*theme != RiftSTheme::Home) {
		const fs::path picture =
		    resources / "backgrounds" / (*theme == RiftSTheme::Grid ? "horizon.png" : "island.png");
		if (!fs::exists(picture, ignored)) {
			log("Theme: the picture is missing\n");
			return false;
		}
		// The pictures are drawn for an eye 1.7 m above the floor. The dome puts their floor on the real one.
		settings.SetFloat(steamvr, "backgroundCameraHeight", 1.7f, &error);
		settings.SetFloat(steamvr, "backgroundDomeRadius", 50.0f, &error);
		settings.SetBool(steamvr, "backgroundUseDomeProjection", true, &error);
		settings.SetString(steamvr, "background", rift_s_theme_utf8(picture).c_str(), &error);
	}
	// SteamVR Home covers any background and removes the island's model. This happens once for each choice, so
	// switching it on again in SteamVR lasts.
	if (!failed())
		settings.SetBool(steamvr, "enableHomeApp", *theme == RiftSTheme::Home, &error);
	if (!failed())
		settings.SetString(driver, "theme", choice ? choice->mark().c_str() : "island 0", &error);
	log("Theme: %s set%s, error=%d\n", rift_s_theme_name(*theme), choice ? "" : " as the default", int(error));
	return !failed();
}
