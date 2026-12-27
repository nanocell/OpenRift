// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What the OpenRift menu shows, and in which words. Knows neither SteamVR nor Windows.
 */
#pragma once

#include "rift_s_menu_tracking.hpp"
#include "rift_s_menu_tune.hpp"
#include "rift_s_room_geometry.hpp"

#include "../../state_trackers/steamvr_drv/ovrd_theme.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace rift_s::menu {

using room::Point;

enum class Page
{
	Status,
	Theme,
	Guardian,
	Room,
	Advanced, //!< Ways around what SteamVR does by itself.
	Record,   //!< Part of Advanced: recordings of the cameras for improving head tracking.
	Tune,     //!< Part of Advanced: values of the driver to try out.
	Tracking, //!< How head tracking is doing.
};

enum class Mood
{
	Good,
	Attention,
	Unknown,
};

struct Line
{
	std::string text;
	Mood mood = Mood::Unknown;

	bool
	operator==(const Line &) const = default;
};

struct Colour
{
	int r = 0, g = 255, b = 255;

	bool
	operator==(const Colour &) const = default;
};

//! The colours to choose from. The first is SteamVR's own.
inline constexpr std::array<Colour, 5> kColours{
    {{0, 255, 255}, {70, 235, 110}, {255, 210, 60}, {255, 95, 120}, {255, 255, 255}}};

//! How SteamVR shows the boundary.
struct Guardian
{
	int distance_cm = 70; //!< From here on the walls appear.
	int strength = 100;   //!< In percent.
	Colour colour;
	bool floor_line = false; //!< The boundary's line on the floor is always there.

	bool
	operator==(const Guardian &) const = default;
};

//! The next value of a setting in steps, also when it starts between two steps.
inline int
stepped(int value, int direction, int step, int lowest, int highest)
{
	const int next = direction > 0 ? (value / step + 1) * step : ((value + step - 1) / step - 1) * step;
	return std::clamp(next, lowest, highest);
}
//! Never so near or so faint that the boundary cannot warn any more.
inline int
stepped_distance(int cm, int direction)
{
	return stepped(cm, direction, 10, 30, 150);
}
inline int
stepped_strength(int percent, int direction)
{
	return stepped(percent, direction, 10, 30, 100);
}

inline int
stepped_volume(int percent, int direction)
{
	return stepped(percent, direction, 20, 0, 100);
}

struct Marker
{
	Point at;
	double yaw = 0;
	bool seen = false;

	bool
	operator==(const Marker &o) const
	{
		return at.x == o.at.x && at.z == o.at.z && yaw == o.yaw && seen == o.seen;
	}
};

struct Boundary
{
	std::vector<Point> outline; //!< On the floor, in metres from the middle of the play area.
	double width = 0, depth = 0;
	//! SteamVR is in the space of the saved room. Before that, the guard gives it a boundary that is far away.
	bool room_known = false;
	bool in_use = false; //!< SteamVR has a calibration that fits where the headset is now.

	bool
	operator==(const Boundary &o) const
	{
		return width == o.width && depth == o.depth && room_known == o.room_known && in_use == o.in_use &&
		       std::equal(outline.begin(), outline.end(), o.outline.begin(), o.outline.end(),
		                  [](Point a, Point b) { return a.x == b.x && a.z == b.z; });
	}
	double
	reach() const
	{
		double far = 0;
		for (const auto &p : outline)
			far = std::max({far, std::abs(p.x), std::abs(p.z)});
		return far;
	}
	//! Room setup puts the boundary far away when the user skips it.
	bool
	skipped() const
	{
		return room_known && reach() > 15;
	}
	bool
	drawable() const
	{
		return room_known && outline.size() >= 3 && !skipped();
	}
};

//! Recordings of the cameras on this PC.
struct Recordings
{
	int count = 0;
	int64_t bytes = 0, free_bytes = 0;

	bool
	operator==(const Recordings &) const = default;
};

//! Free space that a recording needs to start. As the driver has it.
inline constexpr int64_t kGigabyte = 1024 * 1024 * 1024, kGuidedNeeds = 13 * kGigabyte, kFreeNeeds = 11 * kGigabyte;

//! As Windows shows it, so it can be compared.
inline std::string
gigabytes(int64_t bytes)
{
	char text[32];
	snprintf(text, sizeof(text), bytes < 100 * kGigabyte ? "%.1f GB" : "%.0f GB", double(bytes) / double(kGigabyte));
	return text;
}

inline std::string
recordings_line(const Recordings &r)
{
	const std::string free = gigabytes(r.free_bytes) + " free on this disk.";
	if (r.count == 0)
		return "No recordings yet. " + free;
	return (r.count == 1 ? std::string("1 recording takes ") : std::to_string(r.count) + " recordings take ") +
	       gigabytes(r.bytes) + ". " + free;
}

//! One part of a guided recording.
struct Step
{
	const char *title, *text;
	int lead = 5; //!< Seconds with this text before the step counts, to do what it says
};
inline constexpr int kStepSeconds = 20, kCountdownSeconds = 5, kFreeSeconds = 180;
//! Two of them are for a headset on the table, so whoever records follows those by the beeps.
inline constexpr std::array<Step, 9> kSteps{{
    {"Look ahead, keep still", "Lean your head against something. The controllers stay on the table.", 0},
    {"Look down, keep still", "Look at the controllers on the table. Don't touch them."},
    {"Look around slowly", "Left, right, up, down, then back to the controllers."},
    {"Hands together in front", "Hold both controllers close together before your chest. Still first, then move them a little."},
    {"The same, looking down", "Hands together just above the table, head still."},
    {"Aim", "Right hand close to your face as if aiming, then the left."},
    {"Controllers back", "Lay them on the table and look down at them."},
    {"Headset on the table", "Take it off and set it down facing the room. Then don't touch it until the next beep.", 10},
    {"Hands before the headset", "Move both controllers together 40 cm in front of it, until three beeps."},
}};

//! Where a guided recording is after so many seconds.
struct Moment
{
	int step;       //!< From 0
	bool counts;    //!< Not while the user gets ready for it.
	int left;       //!< Seconds until that changes
};
inline Moment
moment(double past)
{
	int left = std::max(0, int(past));
	for (int i = 0; i < int(kSteps.size()); i++) {
		const int lead = kSteps[size_t(i)].lead;
		if (left < lead)
			return {i, false, lead - left};
		left -= lead;
		if (left < kStepSeconds)
			return {i, true, kStepSeconds - left};
		left -= kStepSeconds;
	}
	return {int(kSteps.size()) - 1, true, 0};
}
inline constexpr int kGuidedSeconds = [] {
	int all = 0;
	for (const Step &s : kSteps)
		all += s.lead + kStepSeconds;
	return all;
}();

struct Model
{
	Page page = Page::Status;
	std::string clock;
	Line headset, room, left, right, picture, game;
	RiftSTheme theme = RiftSTheme::Island;
	int island_volume = 60; //!< Of 100, 0 is off.
	Guardian guardian;
	bool preview = false;
	bool force_vr_view = false; //!< SteamVR's window on the PC opens at each start.
	bool close_dashboard = true; //!< When SteamVR's menu opens by itself.
	bool early_start = true;     //!< The island comes before the room is recognised.
	Boundary boundary;
	Marker head, hands[2]; //!< Only filled in while the map is visible.
	Recordings recordings;
	bool confirm_delete = false; //!< Deleting was pressed once.
	Tuning tuning;
	Tracking tracking;     //!< Only read while its page is open.
	std::string problem;   //!< The last change that did not work.

	bool
	operator==(const Model &) const = default;
};

inline Line
headset_line(bool tracked)
{
	return tracked ? Line{"Tracking", Mood::Good} : Line{"Not tracking. Look around slowly.", Mood::Attention};
}

//! @p state is the tracker's word for it, empty when it says nothing.
inline Line
room_line(const std::string &state)
{
	if (state == "localized")
		return {"Recognized", Mood::Good};
	if (state == "relocalizing")
		return {"Looking for it. Look around slowly.", Mood::Attention};
	if (state == "unanchored")
		return {"Not saved yet. Use Room setup.", Mood::Attention};
	if (state == "save_failed")
		return {"Could not be saved. Use Room setup.", Mood::Attention};
	if (state == "setup" || state == "saving")
		return {"Being set up", Mood::Unknown};
	return {"Unknown", Mood::Unknown};
}

inline Line
boundary_line(const Boundary &b)
{
	if (!b.room_known)
		return {"Off until your room is recognized", Mood::Attention};
	if (b.outline.size() < 3)
		return {"None. Use Room setup.", Mood::Attention};
	if (b.skipped())
		return {"Off. You skipped it in Room setup.", Mood::Attention};
	char size[48];
	snprintf(size, sizeof(size), "%.2f x %.2f m", b.width, b.depth);
	if (!b.in_use)
		return {std::string(size) + ", not in use right now", Mood::Attention};
	return {size, Mood::Good};
}

//! @p percent is negative when the level is unknown.
inline Line
controller_line(bool on, bool seen, int percent, const std::string &level)
{
	if (!on)
		return {level.empty() ? "Off" : "Off, " + level, Mood::Unknown};
	const std::string battery = percent < 0 ? "Battery unknown" : "Battery " + level;
	if (!seen)
		return {battery + ", out of sight", Mood::Attention};
	return {battery, percent >= 0 && percent <= 15 ? Mood::Attention : Mood::Good};
}

//! What SteamVR has counted since a game started.
struct Frames
{
	uint32_t process = 0, shown = 0, repeated = 0;
};

//! How smooth the picture was between two counts.
inline Line
picture_line(int hz, const Frames &before, const Frames &now)
{
	const std::string rate = hz > 0 ? std::to_string(hz) + " Hz" : "Unknown";
	if (now.process == 0 || now.process != before.process || now.shown < before.shown + 40 ||
	    now.repeated < before.repeated)
		return {rate, hz > 0 ? Mood::Good : Mood::Unknown};
	const int part = int(std::lround(100.0 * std::min(1.0, double(now.repeated - before.repeated) /
	                                                           double(now.shown - before.shown))));
	if (part == 0)
		return {rate + ", smooth", Mood::Good};
	return {rate + ", SteamVR fills in " + std::to_string(part) + "%", part > 10 ? Mood::Attention : Mood::Good};
}

//! The numbers of head tracking in words. Where they need attention is a guess, from what has been seen so far.
inline std::vector<std::pair<std::string, Line>>
tracking_lines(const Tracking &t)
{
	auto line = [&](const std::optional<double> &v, const std::string &text, bool good) {
		return v ? Line{text, t.old() ? Mood::Unknown : good ? Mood::Good : Mood::Attention}
		         : Line{"Not known yet", Mood::Unknown};
	};
	auto a_minute = [](const std::optional<double> &v) { return shown(v) + " a minute"; };
	Line steady = line(t.corrections, a_minute(t.corrections), t.corrections.value_or(0) < 10);
	if (!t.corrections)
		steady.text = "Keep your head still to measure it";
	Line room = t.room == "found"     ? Line{"Recognized", Mood::Good}
	            : t.room == "looking" ? Line{"Looking for it. Look around slowly.", Mood::Attention}
	            : t.room == "none"    ? Line{"Not saved yet. Use Room setup.", Mood::Attention}
	                                  : Line{"Not known yet", Mood::Unknown};
	if (t.old())
		room.mood = Mood::Unknown;
	const double light = t.light.value_or(0);
	return {
	    {"Delay from camera to view",
	     line(t.delay, shown(t.delay, 0, " ms") + (t.delay_worst ? ", at worst " + shown(t.delay_worst, 0, " ms") : ""),
	          t.delay_worst.value_or(0) < 150)},
	    {"Pictures left out", line(t.left_out, a_minute(t.left_out), t.left_out.value_or(0) < 30)},
	    {"Small jumps with a still head", steady},
	    {"Light in the room",
	     line(t.light, shown(t.light, 0, "%") + (light < 10 ? ", too dark" : light < 25 ? ", rather dark" : ", good"), light >= 25)},
	    {"Room", room},
	};
}

} // namespace rift_s::menu
