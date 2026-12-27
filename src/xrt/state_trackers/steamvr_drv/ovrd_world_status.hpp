// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Reads what the tracker says about the room, for the programs beside the driver.
 */
#pragma once

#include "os/os_file.h"
#include "os/os_time.h"
#include "../../drivers/rift_s/rift_s_world_control.h"

#include <cstdint>
#include <fstream>
#include <string>

//! What the tracker says about the room.
struct World
{
	std::string state; //!< Empty when it has not said anything for a while.
	bool standby = false;
	bool room_wait = false;  //!< The head is shown at its last place, or without one, until the room is recognised.
	bool room_first = false; //!< The same after the start.
	bool room_unseen = false; //!< The saved room was not recognised since the start.
	bool tracking = false;    //!< Head tracking runs, whether it knows the room or not.
	bool worn = false;
};

/*!
 * Whether the head is shown at a held place, so nothing should be seen yet. After the start this ends as soon as head
 * tracking runs, if the program that is shown follows the room. It doesn't begin again when tracking is lost for a
 * moment.
 */
class RiftSHeldView
{
	bool shown = false;

public:
	bool
	update(const World &world, bool follows)
	{
		const bool waits = world.room_wait && world.state == "relocalizing";
		shown = waits && world.room_first && follows && (shown || (world.tracking && !world.standby));
		return waits && !shown;
	}
};

/*!
 * Whether SteamVR's boundary would stand in a wrong place now, see ovrd_boundary.hpp. Once @p hidden it stays so until
 * SteamVR has left the saved room for a game, or nobody would hide it in between.
 */
inline bool
rift_s_boundary_is_wrong(const World &world, bool in_saved_room, bool follows, bool hidden)
{
	return world.room_unseen && world.state == "relocalizing" && in_saved_room && (follows || hidden);
}

/*!
 * The tracker replaces the file twice a second, and reading it then can fail. That is no news about the room, so the
 * last answer stays for some seconds.
 */
inline World
world_status()
{
	static World last;
	static int64_t last_ns = 0;
	char path[1024];
	rift_s_world_control_path("status", path, sizeof(path));
	std::ifstream stream(path);
	int64_t stamp = 0;
	World world;
	stream >> stamp >> world.state;
	const int64_t now = os_monotonic_get_ns();
	if (stream && stamp <= now && now - stamp <= 2000000000LL) {
		std::string word;
		while (stream >> word) {
			world.standby |= word == "standby=1";
			world.room_wait |= word == "room_wait=1";
			world.room_first |= word == "room_first=1";
			world.room_unseen |= word == "room_unseen=1";
			world.tracking |= word == "tracking=1";
			world.worn |= word == "worn=1";
		}
		last = world;
		last_ns = now;
	} else if (now - last_ns > 5000000000LL) {
		last = {};
	}
	return last;
}
