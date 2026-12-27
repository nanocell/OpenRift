// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  How head tracking is doing, from rift-s-tracking-status.txt, which the driver writes every five seconds.
 *
 * See rift_s_tracking_status.h in the driver for what is in it. A value that isn't known is a dash there.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <istream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

namespace rift_s::menu {

struct TrackingCamera
{
	std::optional<double> turn, sure, views, before, after, points;

	bool
	operator==(const TrackingCamera &) const = default;
};

struct Tracking
{
	bool there = false;   //!< The driver has written something.
	int64_t age = 0;      //!< Seconds, in steps once it is old, so that the page isn't drawn for nothing.
	std::string angles, missing, room;
	std::optional<double> delay, delay_worst, left_out, corrections, light;
	std::array<TrackingCamera, 5> cameras;

	bool
	operator==(const Tracking &) const = default;

	//! The driver writes every 5 s, and is a little late when the PC is busy.
	bool
	old() const
	{
		return age > 20;
	}
};

inline constexpr std::array<const char *, 5> kCameraNames{"Front left", "Front right", "Left side", "Right side", "Top"};

//! @p now is the Unix time.
inline Tracking
tracking_from(std::istream &in, int64_t now)
{
	std::map<std::string, std::string> all;
	for (std::string line; std::getline(in, line);) {
		while (!line.empty() && (line.back() == '\r' || line.back() == ' '))
			line.pop_back();
		const size_t equals = line.find('=');
		if (equals != line.npos)
			all[line.substr(0, equals)] = line.substr(equals + 1);
	}
	auto as_number = [](const std::string &text) -> std::optional<double> {
		char *end = nullptr;
		const double v = std::strtod(text.c_str(), &end);
		return !text.empty() && *end == 0 && std::isfinite(v) && std::abs(v) < 1e12 ? std::optional(v) : std::nullopt;
	};
	auto word = [&](const std::string &key) {
		const auto at = all.find(key);
		return at == all.end() || at->second == "-" ? std::string() : at->second;
	};
	auto number = [&](const std::string &key) { return as_number(word(key)); };

	Tracking t;
	const auto updated = number("updated");
	if (!updated)
		return t;
	t.there = true;
	t.age = std::max<int64_t>(0, now - int64_t(*updated));
	t.age = t.age < 20 ? 0 : t.age < 60 ? t.age / 10 * 10 + 1 : t.age / 60 * 60;
	t.angles = word("angles"), t.missing = word("missing"), t.room = word("room");
	t.delay = number("picture_ms"), t.delay_worst = number("picture_ms_worst");
	t.left_out = number("left_out_per_min"), t.corrections = number("corrections_per_min");
	t.light = number("light");
	std::istringstream points(word("points"));
	for (size_t i = 0; i < t.cameras.size(); i++) {
		TrackingCamera &c = t.cameras[i];
		const std::string key = "camera." + std::to_string(i) + ".";
		c.turn = number(key + "turn_deg"), c.sure = number(key + "sure_deg"), c.views = number(key + "views");
		c.before = number(key + "error_before_px"), c.after = number(key + "error_after_px");
		if (std::string one; std::getline(points, one, '/'))
			c.points = as_number(one);
	}
	return t;
}

//! A number for the page, or a dash.
inline std::string
shown(const std::optional<double> &v, int decimals = 0, const char *unit = "")
{
	if (!v)
		return "-";
	char text[64];
	snprintf(text, sizeof(text), "%.*f%s", decimals, *v, unit);
	return text;
}

//! What the driver does with the cameras' angles, and what it needs from the user.
inline std::string
angles_words(const Tracking &t)
{
	std::string words = t.angles == "learned"    ? "The camera angles are those that the driver learned on your headset."
	                    : t.angles == "learning" ? "The driver is learning the real camera angles. Until it is sure, it uses the factory's."
	                    : t.angles == "factory"  ? "The camera angles are those that the factory measured."
	                                             : "";
	const std::string to = t.missing == "down" || t.missing == "up" ? t.missing
	                       : t.missing == "left" || t.missing == "right" ? "to the " + t.missing
	                                                                     : "";
	if (!to.empty() && t.angles == "learning")
		words += " Look " + to + " more often to help it.";
	return words;
}

inline std::string
age_words(int64_t seconds)
{
	if (seconds < 60)
		return "less than a minute";
	const bool hours = seconds >= 5400;
	const int64_t n = hours ? (seconds + 1800) / 3600 : seconds / 60;
	if (n >= 48 && hours)
		return std::to_string(n / 24) + " days";
	return std::to_string(n) + (hours ? " hour" : " minute") + (n == 1 ? "" : "s");
}

} // namespace rift_s::menu
