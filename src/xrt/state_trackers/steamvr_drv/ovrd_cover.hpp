// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  "..." in front of everything until the headset knows its place in the room, then a fade into
 *         the scene.
 *
 * When the cameras recognise the room, everything moves by up to a metre and half a turn at once, which nobody should
 * have to see. The island moves along, so it only waits for head tracking. Games can't, so they stay covered until the
 * room is recognised. The cover is fixed to the head, so it stays steady meanwhile. monado-surroundings shows it.
 */
#pragma once

#include <algorithm>
#include <chrono>

class RiftSCover
{
public:
	using Clock = std::chrono::steady_clock;

	struct Picture
	{
		float opacity; //!< 0 is gone.
	};

	//! What there is to know about the driver and SteamVR now.
	struct Now
	{
		bool waiting;     //!< The head has no place yet that can be shown, see RiftSHeldView.
		bool first;       //!< It is the wait after the start.
		bool worn;        //!< Somebody sees it.
		bool scene_ready; //!< A game or the island is there, or none is to come.
		bool in_setup;    //!< The user sets up the room and has to see it.
	};

private:
	static constexpr std::chrono::milliseconds kAppear{150}, kDisappear{900};
	//! The controllers are found a moment after the room.
	static constexpr std::chrono::milliseconds kSettle{700};
	static constexpr std::chrono::seconds kLongestForScene{8};
	//! Longer than the driver ever waits. A cover that stays would be worse than what it hides.
	static constexpr std::chrono::seconds kLongest{30};

	float opacity = 0;
	bool given_up = false, was_waiting = false, first = false, scene_seen = false;
	Clock::time_point last{}, room_since{}, scene_since{};
	Clock::duration worn_time{};

	static float
	part(Clock::duration time, Clock::duration whole)
	{
		return std::chrono::duration<float>(time).count() / std::chrono::duration<float>(whole).count();
	}

public:
	Picture
	update(Now state, Clock::time_point now)
	{
		const auto passed = last == Clock::time_point{} ? Clock::duration::zero() : now - last;
		const auto step = (std::clamp<Clock::duration>)(passed, Clock::duration::zero(), std::chrono::milliseconds(100));
		last = now;
		if (!state.waiting) {
			worn_time = {};
			given_up = false;
		} else if (state.worn && (worn_time += passed) >= kLongest) {
			given_up = true;
		}
		state.waiting &= !given_up && !state.in_setup;
		if (state.waiting) {
			if (!was_waiting)
				first = false;
			first |= state.first;
		} else if (was_waiting) {
			room_since = now;
			scene_seen = false;
		}
		was_waiting = state.waiting;
		if (state.waiting) {
			opacity = (std::min)(1.0f, opacity + part(step, kAppear));
			return {opacity};
		}
		if (state.scene_ready && !scene_seen) {
			scene_seen = true;
			scene_since = now;
		}
		// After the start the island may still be on its way. Without it the fade would end in the background, and
		// the island would come with a jump of its own.
		const bool scene = !first || given_up || (scene_seen && now - scene_since >= kSettle) || now - room_since >= kLongestForScene;
		if (opacity > 0 && (state.in_setup || (now - room_since >= kSettle && scene)))
			opacity = (std::max)(0.0f, opacity - part(step, kDisappear));
		return {opacity};
	}
};
