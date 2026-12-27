// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Closes SteamVR's dashboard when that opened by itself.
 *
 * SteamVR opens it once when SteamVR starts, and Steam opens it on a page of its own after some games have loaded. No
 * setting prevents either, and there is no call that closes it. What does is the button that also opens it: the left
 * menu button. monado-surroundings sees whether the dashboard is open and decides, the driver presses.
 *
 * The checkbox "Close SteamVR's menu when it opens by itself" switches this off. It counts at once.
 */
#pragma once

#include "os/os_file.h"
#include "os/os_time.h" // windows.h

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <string>

//! The box is ticked while this file does not exist.
inline std::string
rift_s_keep_dashboard_path()
{
	char home[1024];
	if (!os_file_config_home(home, sizeof(home)))
		return {};
	return std::string(home) + "/monado/rifts-keep-dashboard";
}

inline bool
rift_s_closes_dashboard()
{
	const std::string path = rift_s_keep_dashboard_path();
	std::error_code error;
	return path.empty() || !std::filesystem::exists(path, error);
}

inline bool
rift_s_close_dashboard(bool on)
{
	const std::string path = rift_s_keep_dashboard_path();
	if (path.empty())
		return false;
	std::error_code error;
	if (on) {
		std::filesystem::remove(path, error);
		return !error;
	}
	std::filesystem::create_directories(std::filesystem::path(path).parent_path(), error);
	FILE *file = fopen(path.c_str(), "w");
	return file && fclose(file) == 0;
}

//! What the driver and monado-surroundings share.
class RiftSDashboardShare
{
	struct Shared
	{
		std::atomic<uint32_t> pressed_ms; //!< When the user held the button last. Zero for never.
		std::atomic<uint32_t> asked_ms;   //!< When a press was asked for. Zero once it was taken.
	};
	HANDLE handle = nullptr;
	Shared *shared = nullptr;

	static uint32_t
	now_ms()
	{
		return uint32_t(os_monotonic_get_ns() / 1000000) | 1;
	}

public:
	//! Everybody with the same name is connected. Tests use one of their own.
	explicit RiftSDashboardShare(const std::wstring &name = L"Local\\rifts_dashboard_1")
	{
		handle = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(Shared), name.c_str());
		if (handle)
			shared = static_cast<Shared *>(MapViewOfFile(handle, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(Shared)));
	}
	~RiftSDashboardShare()
	{
		if (shared)
			UnmapViewOfFile(shared);
		if (handle)
			CloseHandle(handle);
	}
	RiftSDashboardShare(const RiftSDashboardShare &) = delete;
	RiftSDashboardShare &
	operator=(const RiftSDashboardShare &) = delete;

	bool
	available() const
	{
		return shared != nullptr;
	}
	//! The driver calls this all the time while the user holds the button.
	void
	user_presses()
	{
		if (shared)
			shared->pressed_ms.store(now_ms());
	}
	//! How long ago the user held the button, or the maximum.
	uint32_t
	since_user_ms() const
	{
		const uint32_t pressed = shared ? shared->pressed_ms.load() : 0;
		return pressed ? now_ms() - pressed : UINT32_MAX;
	}
	void
	ask_for_press()
	{
		if (shared)
			shared->asked_ms.store(now_ms());
	}
	//! For the driver. An old request is worth nothing, because the dashboard may be closed by now.
	bool
	take_press()
	{
		const uint32_t asked = shared ? shared->asked_ms.exchange(0) : 0;
		return asked && now_ms() - asked < 200;
	}
};

//! What SteamVR sees of the button: the user's presses, and those that were asked for.
class RiftSDashboardButton
{
	std::chrono::steady_clock::time_point until{};

public:
	static constexpr std::chrono::milliseconds kLength{80};

	//! @p log is called when this presses.
	template <typename Log>
	bool
	update(bool user, RiftSDashboardShare &share, std::chrono::steady_clock::time_point now, Log log)
	{
		if (user)
			share.user_presses();
		// The user decides. Two presses would open the dashboard again.
		if (share.take_press() && share.since_user_ms() > 1000) {
			until = now + kLength;
			log("Closing the dashboard that opened by itself\n");
		}
		return user || now < until;
	}
};

/*!
 * Finds the openings that nobody asked for: the first one after SteamVR's start and one after each start of a game.
 * One that the user opened stays, and so does any other.
 *
 * At SteamVR's start the dashboard is there some seconds before the page that listens to the button. Presses until then
 * do nothing but perhaps make a sound, and nothing tells when it listens: a log had it 3.8 s after the opening. So the
 * first press waits, and another one follows only if that did not work. It looks before each, because a press opens a
 * closed dashboard.
 */
class RiftSDashboardWatch
{
	using Clock = std::chrono::steady_clock;
	using milliseconds = std::chrono::milliseconds;

	Clock::time_point begun{}, game_since{}, opened{}, asked{}, seen{};
	bool first = true, at_start = true, at_game = false, was_open = false, for_game = false;
	uint32_t game = 0;
	const char *why = nullptr; //!< Why the open dashboard is to be closed, or null.
	const char *closing = nullptr; //!< The same for the one that was closed last, until that is certain.
	int tries = 0;

public:
	static constexpr std::chrono::seconds kAfterStart{30}, kAfterGame{10};
	//! How long it tries. After that the user has probably begun to use the dashboard.
	static constexpr std::chrono::seconds kTryAtStart{15}, kTryAtGame{5};
	//! It takes a moment to appear, and at the start the page has to load.
	static constexpr milliseconds kFirstAtStart{4000}, kFirstAtGame{200};
	//! A press works within much less, once the page listens.
	static constexpr milliseconds kBetweenAtStart{4000}, kBetweenAtGame{1500};
	static constexpr uint32_t kUserMs = 5000; //!< The user's press opens it within much less.

	/*!
	 * @p scene is the process of the game that SteamVR shows, 0 without one or for the moving island.
	 * @p since_user_ms is how long ago the user held the button. @p leave_it says why this has to keep away, or is null.
	 * Nothing is pressed while the headset is not @p worn. Returns true when the button has to be pressed now.
	 */
	template <typename Log>
	bool
	update(bool open, uint32_t scene, uint32_t since_user_ms, const char *leave_it, bool worn, Clock::time_point now,
	       Log log)
	{
		if (first)
			begun = now;
		first = false;
		if (scene != 0 && scene != game) {
			at_game = true;
			game_since = now;
		}
		game = scene;

		if (open && !was_open) {
			why = nullptr;
			// A press that met the user's own closing, or an earlier press that worked late, has opened it again.
			const bool by_us = closing && now - asked < milliseconds(1000);
			if (!by_us) {
				opened = seen = now;
				tries = 0;
			}
			if (since_user_ms < kUserMs || leave_it) {
				log("The dashboard opened, %s\n", leave_it ? leave_it : "by the user's button");
			} else if (by_us) {
				log("The dashboard opened again by the driver's press\n");
				why = closing;
				opened = now; // Not seen, so that the time to try has an end even if it opens after each press.
			} else if (game != 0 && at_game && now - game_since < kAfterGame) {
				why = "after a game started";
				at_game = false;
				for_game = true;
			} else if (at_start && now - begun < kAfterStart) {
				why = "at SteamVR's start";
				at_start = false;
				for_game = false;
			}
			if (why && !by_us)
				log("The dashboard opened by itself %s\n", why);
			closing = nullptr;
		} else if (!open && was_open && tries > 0) {
			log("The dashboard is closed again after %.1f s, the driver pressed %d times, last %.2f s ago\n",
			    now_in_ms(now - opened) / 1e3, tries, now_in_ms(now - asked) / 1e3);
			closing = why;
			why = nullptr;
		}
		was_open = open;
		if (!open || !why)
			return false;
		// Whoever presses now wants to do it themselves.
		if (leave_it || since_user_ms < now_in_ms(now - opened)) {
			log("The dashboard stays, %s\n", leave_it ? leave_it : "the user pressed the button");
			why = nullptr;
			return false;
		}
		if (!worn)
			seen = now;
		if (now - seen < (for_game ? kFirstAtGame : kFirstAtStart) ||
		    (tries > 0 && now - asked < (for_game ? kBetweenAtGame : kBetweenAtStart)))
			return false;
		if (now - seen > (for_game ? kTryAtGame : kTryAtStart)) {
			log("The dashboard does not close, the driver pressed %d times\n", tries);
			why = nullptr;
			return false;
		}
		asked = now;
		tries++;
		return true;
	}

	//! Whether an opening may come soon, so that it is worth looking often.
	bool
	expects(Clock::time_point now) const
	{
		return why || (game != 0 && at_game && now - game_since < kAfterGame);
	}

private:
	static uint32_t
	now_in_ms(Clock::duration time)
	{
		return uint32_t(std::chrono::duration_cast<milliseconds>(time).count());
	}
};
