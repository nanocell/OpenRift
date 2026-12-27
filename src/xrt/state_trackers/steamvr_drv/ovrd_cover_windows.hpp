// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The dark view at the start as a part of monado-surroundings, which runs from the start of SteamVR to its end.
 *
 * OpenRift-Island cannot show it: to SteamVR that is a game, which starts seconds later and closes for another game. The
 * room setup guard, which nothing replaces, must not do it either.
 *
 * SteamVR removes the overlays of a program that ends, so whatever goes wrong in here, ending the program brings the view
 * back. It ends itself when a call of the cover hangs.
 */
#pragma once

#include "openvr.h"
#include "os/os_time.h" // windows.h

#include <atomic>
#include <filesystem>
#include <functional>
#include <thread>

class RiftSCoverThread
{
	HANDLE done = nullptr;
	std::atomic<unsigned long long> alive{0}; //!< When it was last seen working with the cover on, 0 with it off.
	std::function<void()> hangs;
	std::thread worker, watcher;

public:
	using Get = void *(*)(const char *, vr::EVRInitError *);

	//! SteamVR's room setup is open, and the user has to see the room.
	std::atomic<bool> in_setup{false};

	//! @p hangs is called just before the program ends because SteamVR does not answer.
	RiftSCoverThread(Get get, std::function<void()> hangs);
	//! Removes the cover. May hang when SteamVR does, so something else has to end the program then.
	~RiftSCoverThread();
};

//! Writes the texts on black as Windows bitmaps. Returns 0 when that worked.
int
rift_s_cover_pictures(const std::filesystem::path &folder);
