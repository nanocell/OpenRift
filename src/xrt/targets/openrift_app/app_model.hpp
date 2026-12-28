// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What the OpenRift app knows and what it makes of that. Nothing in here touches Windows, so tests can use it.
 */
#pragma once

#include <array>
#include <compare>
#include <cstdint>
#include <istream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace openrift {

//! MAJOR.MINOR.PATCH of semver.org, optionally with a pre-release such as "-beta.1".
struct Version
{
	int major = 0, minor = 0, patch = 0;
	std::string before; //!< The pre-release, without its dash.

	static std::optional<Version>
	parse(std::string text)
	{
		while (!text.empty() && (text.back() == '\n' || text.back() == '\r' || text.back() == ' '))
			text.pop_back();
		if (!text.empty() && text.front() == 'v')
			text.erase(0, 1);
		text.resize(std::min(text.size(), text.find('+'))); // Build metadata does not count.
		Version v;
		const size_t dash = text.find('-');
		if (dash != text.npos) {
			v.before = text.substr(dash + 1);
			text.resize(dash);
			if (v.before.empty() || v.before.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyz"
			                                                   "ABCDEFGHIJKLMNOPQRSTUVWXYZ-.") != v.before.npos)
				return {};
		}
		size_t at = 0;
		for (int *part : {&v.major, &v.minor, &v.patch}) {
			size_t end = at;
			while (end < text.size() && text[end] >= '0' && text[end] <= '9')
				end++;
			if (end == at || end - at > 6 || (end - at > 1 && text[at] == '0'))
				return {};
			*part = std::stoi(text.substr(at, end - at));
			const bool last = part == &v.patch;
			if (last ? end != text.size() : end >= text.size() || text[end] != '.')
				return {};
			at = end + 1;
		}
		return v;
	}

	std::string
	text() const
	{
		return std::to_string(major) + "." + std::to_string(minor) + "." + std::to_string(patch) +
		       (before.empty() ? "" : "-" + before);
	}

	bool
	operator==(const Version &) const = default;
	std::strong_ordering
	operator<=>(const Version &o) const
	{
		if (const auto c = std::array{major, minor, patch} <=> std::array{o.major, o.minor, o.patch}; c != 0)
			return c;
		if (before.empty() || o.before.empty()) // A pre-release comes before its release.
			return before.empty() <=> o.before.empty();
		return compare_before(before, o.before);
	}

private:
	//! Dot by dot: numbers by value and before words, and the longer one is later when all else is the same.
	static std::strong_ordering
	compare_before(std::string a, std::string b)
	{
		auto next = [](std::string &rest) {
			const size_t dot = rest.find('.');
			std::string part = rest.substr(0, dot);
			rest = dot == rest.npos ? "" : rest.substr(dot + 1);
			return part;
		};
		auto number = [](const std::string &s) { return s.find_first_not_of("0123456789") == s.npos; };
		while (!a.empty() && !b.empty()) {
			const std::string x = next(a), y = next(b);
			if (number(x) != number(y))
				return number(x) ? std::strong_ordering::less : std::strong_ordering::greater;
			if (number(x) && x.size() != y.size())
				return x.size() <=> y.size();
			if (x != y)
				return x < y ? std::strong_ordering::less : std::strong_ordering::greater;
		}
		return !a.empty() <=> !b.empty();
	}
};

//! The lines of WHATS-NEW.txt that belong to versions after @p installed: each version, then its points.
inline std::vector<std::string>
news_since(std::istream &in, const std::optional<Version> &installed)
{
	std::vector<std::string> out;
	bool wanted = false;
	for (std::string line; std::getline(in, line);) {
		while (!line.empty() && (line.back() == '\r' || line.back() == ' '))
			line.pop_back();
		if (const auto version = Version::parse(line)) {
			wanted = !installed || *version > *installed;
			if (wanted)
				out.push_back(version->text());
		} else if (wanted && !line.empty()) {
			const size_t start = line.find_first_not_of(' ');
			if (start > 0 && !out.empty())
				out.back() += line.substr(start - 1); // A point that goes on.
			else
				out.push_back(line);
		}
	}
	return out;
}

//! What a release on GitHub brings. The text before its first version is for the download page, so it is left out.
inline std::vector<std::string>
release_news(const std::string &body, const std::optional<Version> &installed)
{
	std::istringstream text(body);
	auto out = news_since(text, installed);
	if (!out.empty())
		return out;
	std::istringstream plain(body); // Not in the form of WHATS-NEW.txt.
	for (std::string line; std::getline(plain, line);) {
		const size_t start = line.find_first_not_of(" \r"), end = line.find_last_not_of(" \r");
		if (start != line.npos)
			out.push_back(line.substr(start, end - start + 1));
	}
	return out;
}

enum class Level
{
	Good,
	Neutral, //!< Not a fault, or not known.
	Busy,    //!< Goes by itself.
	Attention,
};

enum class Fix
{
	None,
	UseOpenDriver,
	TurnPowerSavingOff,
	StartSteamVR,
};

struct Hand
{
	int percent = -1;      //!< Negative when unknown.
	int64_t age = 0;       //!< Seconds since that was measured.
	std::optional<bool> paired; //!< Unknown while something else uses the headset.
};

struct Facts
{
	bool read = false; //!< False until everything was looked up once.

	bool steamvr_found = false, steamvr_running = false;
	bool registered = false, safe_mode = false;
	bool oculus_installed = false, oculus_running = false;

	bool headset = false, main_part = false, usb2_hub = false, usb3 = false, cameras = false, failed_link = false;
	double half_seconds = 0; //!< How long the headset has been there with a part missing.

	//! The cameras do not count, because the driver switches them on.
	bool
	whole() const
	{
		return headset && main_part && usb2_hub && usb3;
	}
	bool
	part_missing() const;

	bool power_known = false, power_saving = false, other_plans_save = false;

	bool tracking_fresh = false; //!< The driver has told about head tracking within the last seconds.
	std::string room;            //!< "found", "looking", "none" or empty.

	Hand left, right;
};

struct Summary
{
	Level level = Level::Neutral;
	std::string title, detail;
	Fix fix = Fix::None;
	bool replug = false; //!< kReplugTip may help.
};

//! After the PC slept, the USB 3 half was seen to come back some 20 seconds later than the rest.
inline constexpr double kUsb3StartSeconds = 30;

//! Not during a normal start or a short reconnect.
inline bool
Facts::part_missing() const
{
	return headset && !whole() && half_seconds >= kUsb3StartSeconds;
}

//! What has brought a missing part back in practice.
inline constexpr char kReplugTip[] = "Try to unplug the USB and plug it back in.";

//! The one thing that matters most right now.
inline Summary
summarize(const Facts &f)
{
	if (!f.read)
		return {Level::Busy, "Looking...", "Reading the state of the headset and Windows."};
	if (!f.steamvr_found)
		return {Level::Attention, "SteamVR was not found", "Install SteamVR in Steam and start it once."};
	if (!f.registered)
		return {Level::Attention, "The open driver is not in use",
		        f.steamvr_running ? "Close SteamVR, then switch to the open driver here."
		                          : "Switch to it here. You can go back to Oculus at any time.",
		        f.steamvr_running ? Fix::None : Fix::UseOpenDriver};
	if (f.oculus_running)
		return {Level::Attention, "Oculus is using the headset",
		        f.steamvr_running ? "The open driver waits until Oculus is off. Close SteamVR, then switch here."
		                          : "The open driver waits until Oculus is off.",
		        f.steamvr_running ? Fix::None : Fix::UseOpenDriver};
	if (f.safe_mode)
		return {Level::Attention, "SteamVR has switched the driver off",
		        "It does that after a crash. Switch it on again in SteamVR: Settings, Startup / Shutdown, Manage "
		        "SteamVR Add-Ons."};
	if (!f.headset)
		return {Level::Attention, "The headset is not connected", "Windows does not see any part of the Rift S."};
	if (!f.whole() && !f.part_missing())
		return {Level::Busy, "The headset is starting",
		        f.usb3 ? "Not every part of it is ready yet."
		               : "Its USB 3 half is not ready yet. That can take 20 seconds."};
	if (!f.usb3)
		return {Level::Attention, "Only half of the headset is there",
		        f.failed_link ? "The USB 3 half with the cameras is missing, and Windows reports a USB 3 connection that "
		                        "did not come about."
		                      : "The USB 3 half with the cameras is missing, so tracking cannot work.",
		        Fix::None, true};
	if (!f.whole())
		return {Level::Attention, "A part of the headset is missing", "The USB page shows which one.",
		        Fix::None, true};
	if (f.steamvr_running)
		return f.tracking_fresh ? Summary{Level::Good, "Up and running",
		                                  f.room == "found"     ? "Head tracking works and your room is recognized."
		                                  : f.room == "looking" ? "Head tracking works. Looking for your room."
		                                                        : "Head tracking works."}
		                        : Summary{Level::Neutral, "SteamVR is running",
		                                  "Head tracking starts when you put the headset on."};
	if (f.power_known && f.power_saving)
		return {Level::Attention, "Ready, but USB power saving is on",
		        "Windows may put the headset's USB connection to sleep, which can make it drop out.",
		        Fix::TurnPowerSavingOff};
	return {Level::Good, "Ready to play", "The headset is connected and the open driver is in use.", Fix::StartSteamVR};
}

//! The driver renews the battery level every minute while it runs.
inline bool
hand_is_live(const Hand &hand, bool steamvr_running)
{
	return steamvr_running && hand.percent >= 0 && hand.age >= 0 && hand.age < 150;
}

} // namespace openrift
