// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Hides SteamVR's boundary while the island is shown in a guessed frame.
 *
 * Until the room is recognised, the boundary would stand in a wrong place. Using another room of SteamVR's meanwhile
 * would start the island again, so this makes the boundary invisible with SteamVR's own settings. What they were is
 * kept in the driver's section of the same file: should SteamVR end in between, the next start puts them back, also
 * when it finds no headset.
 *
 * Include openvr.h or openvr_driver.h first.
 */
#pragma once

#include <cstdint>
#include <optional>

template <typename Settings> class RiftSBoundary
{
	static constexpr const char *kSection = "driver_monado", *kKey = "hiddenBoundary";

	Settings &settings;
	bool begun = false, hidden = false;

	static int32_t
	strength(Settings &settings)
	{
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		const int32_t value =
		    settings.GetInt32(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_ColorGammaA_Int32, &error);
		return error == vr::VRSettingsError_None && value >= 0 && value <= 255 ? value : 255;
	}
	static bool
	line(Settings &settings)
	{
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		const bool on =
		    settings.GetBool(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_GroundPerimeterOn_Bool, &error);
		return error == vr::VRSettingsError_None && on;
	}

	template <typename Log>
	void
	put_back(Log log)
	{
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		const int32_t before = kept(settings);
		// Whoever changed them meanwhile wants them like that.
		if (before >= 0 && strength(settings) == 0)
			settings.SetInt32(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_ColorGammaA_Int32,
			                  before & 255, &error);
		if (error == vr::VRSettingsError_None && before >= 256)
			settings.SetBool(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_GroundPerimeterOn_Bool, true,
			                 &error);
		if (error != vr::VRSettingsError_None)
			return; // Tried again.
		settings.RemoveKeyInSection(kSection, kKey, &error);
		hidden = false;
		log("Boundary: as before, strength %d, error=%d\n", int(before & 255), int(error));
	}

public:
	explicit RiftSBoundary(Settings &s) : settings(s) {}

	//! What the settings were before they were changed here: the strength, 256 more with the line on the floor.
	//! Below zero while they are the user's own.
	static int32_t
	kept(Settings &settings)
	{
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		const int32_t value = settings.GetInt32(kSection, kKey, &error);
		return error == vr::VRSettingsError_None && value > 0 && value <= 512 ? value - 1 : -1;
	}

	/*!
	 * The user chooses a strength, 0 to 255, or whether there is a line on the floor. While the boundary is hidden this
	 * goes into the note, so it stays hidden and comes back as chosen.
	 */
	static vr::EVRSettingsError
	choose(Settings &settings, std::optional<int32_t> new_strength, std::optional<bool> new_line)
	{
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		int32_t note = kept(settings);
		if (note >= 0) {
			if (new_strength && strength(settings) == 0) {
				note = (note & 256) | *new_strength;
				new_strength.reset();
			}
			if (new_line)
				note = (note & 255) | (*new_line ? 256 : 0);
			new_line.reset();
			settings.SetInt32(kSection, kKey, 1 + note, &error);
		}
		if (error == vr::VRSettingsError_None && new_strength)
			settings.SetInt32(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_ColorGammaA_Int32,
			                  *new_strength, &error);
		if (error == vr::VRSettingsError_None && new_line)
			settings.SetBool(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_GroundPerimeterOn_Bool,
			                 *new_line, &error);
		return error;
	}

	bool
	is_hidden() const
	{
		return hidden;
	}

	//! Changes something only when @p hide does. @p log takes a format and arguments, as printf.
	template <typename Log>
	void
	update(bool hide, Log log)
	{
		if (!begun) {
			begun = true;
			hidden = kept(settings) >= 0; // Left by a session that ended in between, perhaps while it changed them.
			if (hidden)
				put_back(log);
		}
		if (hide == hidden)
			return;
		if (!hide) {
			put_back(log);
			return;
		}
		// Without the note nothing would put them back, so it comes first.
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		settings.SetInt32(kSection, kKey, 1 + strength(settings) + (line(settings) ? 256 : 0), &error);
		if (error != vr::VRSettingsError_None || kept(settings) < 0)
			return;
		hidden = true;
		settings.SetInt32(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_ColorGammaA_Int32, 0, &error);
		settings.SetBool(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_GroundPerimeterOn_Bool, false,
		                 &error);
		log("Boundary: hidden until the room is recognised, error=%d\n", int(error));
	}
};
