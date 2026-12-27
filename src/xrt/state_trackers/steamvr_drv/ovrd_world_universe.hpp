// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
#pragma once

#include <cstdint>
#include <string_view>
#include <charconv>

// Universe 2 contains the saved room. Universe 3 has only an unbounded session origin.
// A session frame must never use universe 2's floor, heading or collision bounds.
static inline uint64_t
rift_s_world_universe(std::string_view status, int64_t stamp, int64_t now, int64_t started = 0)
{
	bool fresh = stamp > 0 && stamp >= started && stamp <= now && now - stamp <= 2000000000LL;
	return fresh && (status == "localized" || status == "setup") ? 2 : 3;
}

// Keep an admitted room through visual-matching misses in the same tracked frame.
// A native continuous-pose guarantee retains admitted calibration across worn loss/reset.
// Without that guarantee, coordinate-frame replacement is immediate and loss gets five seconds.
class RiftSWorldUniverse
{
	int64_t started = 0;
	int64_t lost_since = 0;
	uint64_t generation = 0;
	bool have_generation = false;

	static int64_t field(std::string_view details, std::string_view key)
	{
		while (!details.empty()) {
			auto end = details.find(' ');
			auto token = details.substr(0, end);
			if (token.substr(0, key.size()) == key && token.size() > key.size() && token[key.size()] == '=') {
				int64_t value = -1;
				auto number = token.substr(key.size() + 1);
				auto result = std::from_chars(number.data(), number.data() + number.size(), value);
				return result.ec == std::errc{} && result.ptr == number.data() + number.size() ? value : -1;
			}
			if (end == std::string_view::npos) break;
			details.remove_prefix(end + 1);
		}
		return -1;
	}

public:
	//! @p follows is whether the program that is shown moves along when the room is recognised.
	uint64_t update(std::string_view status, int64_t stamp, int64_t now,
	                std::string_view details, uint64_t current, bool follows = false)
	{
		if (!started) started = now;
		current = current == 2 ? 2 : 3;
		bool fresh = stamp > 0 && stamp >= started && stamp <= now && now - stamp <= 2000000000LL;
		if (fresh) {
			auto next_generation = field(details, "generation");
			bool replaced = next_generation >= 0 && have_generation &&
			                generation != static_cast<uint64_t>(next_generation);
			if (next_generation >= 0) {
				generation = static_cast<uint64_t>(next_generation);
				have_generation = true;
			}
			// After the start nothing is shown before the saved room is recognised, or not in time. SteamVR gets
			// it from the beginning, because a change of the room later would start the scene again.
			if (field(details, "room_first") == 1 && (status == "relocalizing" || status == "localized")) {
				lost_since = 0;
				return 2;
			}
			// The headset rests or just woke, and the head is shown at its last place in the room until the
			// room is recognised. Two changes of the room in between would only restart the scene twice.
			if (current == 2 && field(details, "room_wait") == 1 &&
			    (status == "relocalizing" || status == "localized")) {
				lost_since = 0;
				return current;
			}
			// The island goes on in its guessed frame until the room is recognised, however long that takes, and
			// is not started again for it. The driver hides the boundary, see ovrd_boundary.hpp. Off-head nothing
			// is shown that could change.
			if (current == 2 && status == "relocalizing" && field(details, "room_unseen") == 1 &&
			    (follows || field(details, "standby") == 1 || field(details, "worn") == 0)) {
				lost_since = 0;
				return current;
			}
			if (field(details, "standby") == 1 || status == "unanchored" || status == "save_failed") {
				lost_since = 0;
				return 3;
			}
			if (current == 2 && field(details, "pose_continuous") == 1) {
				lost_since = 0;
				return current;
			}
			if (replaced || field(details, "restart") == 1 ||
			    field(details, "world_valid") == 0 || field(details, "alignment_changed") == 1) {
				lost_since = 0;
				return 3;
			}
			if ((status == "setup" || status == "localized") && field(details, "tracking") == 1 && field(details, "world_valid") == 1 &&
			    field(details, "paused") == 0) {
				lost_since = 0;
				return 2;
			}
			if (status == "relocalizing" && field(details, "tracking") == 1 && field(details, "world_valid") == 1 &&
			    field(details, "paused") == 0) {
				lost_since = 0;
				return current;
			}
		}
		if (!lost_since) lost_since = now;
		return now - lost_since >= 5000000000LL ? 3 : current;
	}
};
