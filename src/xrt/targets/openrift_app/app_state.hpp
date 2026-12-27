// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Looks up everything that the OpenRift app shows, on a thread of its own.
 */
#pragma once

#include "app_model.hpp"

#include "rift_s_power.hpp"

#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace openrift {

struct State
{
	Facts facts;
	rift_s::power::Status usb;
	bool can_restore_power = false;
	std::string radio_problem; //!< Why the headset did not tell which controllers are paired.
};

class Watcher
{
	std::mutex mutex;
	std::condition_variable wake;
	State state;
	bool stop = false, everything = true, radio = true, paused = false, reading = false;
	double half_since = -1;
	std::function<void()> changed;
	std::thread thread;

	void
	run();

public:
	//! @p on_change is called from the thread.
	explicit Watcher(std::function<void()> on_change);
	~Watcher();

	State
	get();
	//! Something was plugged in, set or paired, so look at everything again.
	void
	look_again();
	//! The PC was asleep: the headset starts again.
	void
	woke_up();
	//! Leaves the headset alone while it is being paired. Returns when nothing is being read from it any more.
	void
	pause(bool on);
};

} // namespace openrift
