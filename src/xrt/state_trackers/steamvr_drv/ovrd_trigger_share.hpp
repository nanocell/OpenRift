// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The controllers' triggers for RiftS-Setup on Windows, and their sticks for the moving island.
 *
 * SteamVR gives an overlay program the buttons only with a binding and only while nothing else has them. Room setup
 * must work in any case, so the driver also leaves the triggers in shared memory.
 */
#pragma once

#include "os/os_time.h" // windows.h

#include <atomic>
#include <cstdint>

constexpr const wchar_t *kRiftSTriggers = L"Local\\rifts_triggers_1";
//! How far the sticks are forward, -1 to 1, in place of the pull.
constexpr const wchar_t *kRiftSSticks = L"Local\\rifts_sticks_1";
//! The same to the side, 1 is right.
constexpr const wchar_t *kRiftSSticksSide = L"Local\\rifts_sticks_side_1";
//! How far the grips are pressed, 0 to 1.
constexpr const wchar_t *kRiftSGrips = L"Local\\rifts_grips_1";
//! Where fingers are, the sum of the numbers below.
constexpr const wchar_t *kRiftSTouches = L"Local\\rifts_touches_1";
/*!
 * The moving island says here that it follows when the room is recognised, see rift_s_room_share.h. Only the first
 * value counts, 1 for yes. It writes with each picture.
 */
constexpr const wchar_t *kRiftSFollows = L"Local\\rifts_follows_1";
//! There may be no picture for a moment. The island says so when it ends.
constexpr uint32_t kRiftSFollowsMs = 3000;
constexpr int kRiftSTouchesTrigger = 1, kRiftSTouchesThumb = 2;

struct RiftSTriggers
{
	struct Hand
	{
		std::atomic<uint32_t> time_ms; //!< Zero before the first value.
		std::atomic<float> pull;       //!< 0 to 1.
	} hand[2];                             //!< Left, right.
};

class RiftSTriggerShare
{
	HANDLE handle = nullptr;
	RiftSTriggers *triggers = nullptr;

	static uint32_t
	now_ms()
	{
		return uint32_t(os_monotonic_get_ns() / 1000000) | 1;
	}

public:
	//! The driver creates it. The program only looks for it.
	explicit RiftSTriggerShare(bool create, const wchar_t *name = kRiftSTriggers)
	{
		handle = create ? CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
		                                     sizeof(RiftSTriggers), name)
		                : OpenFileMappingW(FILE_MAP_READ, FALSE, name);
		if (handle)
			triggers = static_cast<RiftSTriggers *>(
			    MapViewOfFile(handle, create ? FILE_MAP_ALL_ACCESS : FILE_MAP_READ, 0, 0, sizeof(RiftSTriggers)));
	}
	~RiftSTriggerShare()
	{
		if (triggers)
			UnmapViewOfFile(triggers);
		if (handle)
			CloseHandle(handle);
	}
	RiftSTriggerShare(const RiftSTriggerShare &) = delete;
	RiftSTriggerShare &
	operator=(const RiftSTriggerShare &) = delete;

	bool
	available() const
	{
		return triggers != nullptr;
	}
	void
	write(int hand, float pull)
	{
		if (!triggers)
			return;
		triggers->hand[hand].pull.store(pull);
		triggers->hand[hand].time_ms.store(now_ms());
	}
	//! Zero when the driver has stopped writing.
	float
	read(int hand, uint32_t longest_ms = 500) const
	{
		const uint32_t written = triggers ? triggers->hand[hand].time_ms.load() : 0;
		return written != 0 && now_ms() - written < longest_ms ? triggers->hand[hand].pull.load() : 0;
	}
};
