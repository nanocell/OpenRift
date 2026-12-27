// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  When to run the moving island, which to SteamVR is a game.
 */
#pragma once

#include <chrono>
#include <cstdint>

/*!
 * Whether a game that was started is still loading. SteamVR may know nothing of it until it connects as a game. Some
 * connect for a moment, leave and come back much later.
 */
class RiftSLoading
{
	using Clock = std::chrono::steady_clock;

	uint32_t last = 0, scene_before = 0;
	bool loading = false;
	Clock::time_point since{};

public:
	//! @p started is any number for what was started last and still runs, 0 for nothing. @p scene is the process of
	//! the game that SteamVR shows, 0 without one. The game before may still be there when the next one is started.
	bool
	update(uint32_t started, uint32_t scene, Clock::time_point now)
	{
		if (started != last) {
			last = started;
			scene_before = scene;
			loading = started != 0;
			since = now;
		}
		if (scene == 0)
			scene_before = 0;
		// It may also be a program that never uses the headset, which must not keep the island away.
		if ((scene != 0 && scene != scene_before) || now - since > std::chrono::seconds(90))
			loading = false;
		return loading;
	}
};

/*!
 * Starts the program while nothing else runs in SteamVR and ends it when it is not wanted or hangs. SteamVR itself
 * closes it when a game starts. A program that starts makes SteamVR close the one before it, so this must never start
 * while a game might be on its way: it waits after SteamVR has closed it.
 *
 * @p Process has start(), running(), code() of the last end, pulse(), which tells whether there was a new picture
 * since the last call, and finish().
 */
template <typename Process> class RiftSLive
{
	using Clock = std::chrono::steady_clock;
	using seconds = std::chrono::seconds;

	Process &process;
	bool started = false, was_free = false, was_asked = false, was_closing = false;
	int failures = 0;
	Clock::time_point begun{}, last_picture{}, free_since{}, closing_since{}, not_before{};

	template <typename Log>
	void
	failed(const char *why, int code, Clock::time_point now, Log log)
	{
		failures++;
		started = false;
		not_before = now + seconds(10);
		log("The moving island %s, code %d, %d of %d%s\n", why, code, failures, kMostFailures,
		    failures >= kMostFailures ? ". The still one stays until SteamVR starts again." : "");
	}

public:
	static constexpr int kMostFailures = 3;
	static constexpr int kSteamVRAsked = 3;

	explicit RiftSLive(Process &p) : process(p) {}

	//! @p closing is whether SteamVR waits for the program's end. A game may be waiting for it as well.
	template <typename Log>
	void
	let_go(bool closing, Clock::time_point now, Log log)
	{
		closing = closing && started && process.running();
		if (closing && !was_closing)
			closing_since = now;
		was_closing = closing;
		if (!closing || now - closing_since < seconds(2))
			return;
		log("The moving island did not leave by itself\n");
		process.finish();
		started = was_closing = false;
		not_before = now + seconds(15);
	}

	//! @p free is whether nothing runs in SteamVR or is about to. @p worn is whether the headset is in use.
	//! @p dashboard is whether SteamVR's dashboard is open.
	template <typename Log>
	void
	update(bool wanted, bool free, bool worn, bool dashboard, Clock::time_point now, Log log)
	{
		if (started && process.running()) {
			was_free = false;
			// SteamVR may hold the pictures back while nobody wears the headset.
			if (process.pulse() || !worn)
				last_picture = now;
			if (!wanted) {
				process.finish();
				started = false;
				// SteamVR has probably asked it too. Which of the two is faster must not matter below.
				was_asked = true;
				not_before = now + seconds(1);
			} else if (now - last_picture > seconds(8)) {
				process.finish();
				failed("hung", -1, now, log);
			} else if (now - begun > std::chrono::minutes(10)) {
				failures = 0;
			}
			return;
		}
		if (started) {
			const int code = process.code();
			if (code == kSteamVRAsked) {
				started = false;
				was_asked = true;
				not_before = now + seconds(15);
				log("The moving island gave way\n");
			} else {
				failed("ended", code, now, log);
			}
		}
		// The user can close the program in the dashboard, and is likely to pick a game there next. The same goes for a
		// game that ends while the dashboard is open.
		was_asked = was_asked && dashboard;
		if (!free || was_asked) {
			was_free = false;
			return;
		}
		if (!was_free) {
			was_free = true;
			free_since = now;
		}
		if (!wanted || failures >= kMostFailures || now < not_before || now - free_since < seconds(3))
			return;
		begun = last_picture = now;
		started = process.start();
		if (started)
			log("The moving island starts\n");
		else
			failed("could not start", -1, now, log);
	}
};
