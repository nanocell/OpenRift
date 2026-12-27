// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Lets the island move along when the driver recognises the room, so nothing jumps.
 *
 * The driver says by how much everything moves, just before the first pose of the new frame goes out. SteamVR hands out
 * that pose one or more pictures later, and for each controller at its own time. The places before and after are far
 * apart then, so each pose tells by itself to which of the two it belongs.
 */
#pragma once

#include "island_math.hpp"

#include <algorithm>
#include <optional>

namespace island {

class Follow
{
public:
	static constexpr int kDevices = 3; //!< The head and two controllers.

private:
	static constexpr double kLongestHead = 1, kLongestHand = 0.5;

	struct Device
	{
		std::optional<Pose> last;
		bool moved = true;
		double waited = 0;
	} devices[kDevices];
	Pose jump; //!< From the old frame to the new one.
	bool pending = false;

	//! Metres, and turns as what they do at an arm's length.
	static float
	apart(const Pose &a, const Pose &b)
	{
		const Vec way = a.place() - b.place();
		float same = 0;
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++)
				same += a.m[i][j] * b.m[i][j];
		return std::sqrt(dot(way, way)) + 0.6f * std::acos(std::clamp((same - 1) / 2, -1.f, 1.f));
	}

public:
	/*!
	 * To be called with each picture. @p announced is a new correction, in the coordinates of @p poses. The poses come
	 * out in one frame, the one the head has now. Returns by how much that frame has just moved.
	 */
	std::optional<Pose>
	update(const std::optional<Pose> &announced, std::optional<Pose> (&poses)[kDevices], double seconds)
	{
		std::optional<Pose> result;
		// A small one is a step of a glide, and which picture it belongs to does not matter.
		if (announced && !pending && apart(*announced, Pose{}) < 0.03f) {
			for (int i = 0; i < kDevices; i++)
				devices[i].last = poses[i];
			return announced;
		}
		if (announced) {
			jump = pending ? *announced * jump : *announced;
			if (!pending)
				for (Device &d : devices)
					d.moved = !d.last, d.waited = 0;
			// A head that nobody has seen yet has no picture that could jump.
			pending = !devices[0].moved;
		}
		for (int i = 0; i < kDevices && pending; i++) {
			Device &d = devices[i];
			if (d.moved || !poses[i])
				continue;
			const float stayed = apart(*poses[i], *d.last), went = apart(*poses[i], jump * *d.last);
			d.waited += seconds;
			if (went < stayed && went < std::max(0.35f, stayed / 2)) {
				d.moved = true;
				if (i == 0)
					result = jump;
			} else if (d.waited > (i == 0 ? kLongestHead : kLongestHand)) {
				d.moved = true; // It was not moved along, or something else has moved it.
				if (i == 0)
					pending = false;
			}
		}
		for (int i = 0; i < kDevices; i++)
			devices[i].last = poses[i] ? poses[i] : devices[i].last;
		if (!pending)
			return result;
		bool all = devices[0].moved;
		for (int i = 1; i < kDevices; i++) {
			all = all && (devices[i].moved || !poses[i]);
			if (poses[i] && devices[i].moved != devices[0].moved)
				poses[i] = (devices[0].moved ? jump : inverse(jump)) * *poses[i];
		}
		pending = !all;
		return result;
	}
};

} // namespace island
