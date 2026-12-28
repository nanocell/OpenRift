// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Looks up everything that the OpenRift app shows, on a thread of its own.
 */
#include "app_state.hpp"

#include "rift_s_headset.hpp"
#include "rift_s_system.hpp"

#include "../../state_trackers/steamvr_drv/ovrd_battery_file.hpp"
#include "../rift_s_menu/rift_s_menu_tracking.hpp"

#include <ctime>
#include <fstream>

namespace openrift {

namespace sys = rift_s::system;
namespace power = rift_s::power;
namespace pairing = rift_s::pairing;

namespace {

double
now_seconds()
{
	return double(os_monotonic_get_ns()) / 1e9;
}

void
read_battery(Hand &hand, bool left)
{
	const auto level = rift_s_battery_read(left);
	hand.percent = level.percent;
	hand.age = level.percent < 0 ? 0 : int64_t(std::difftime(std::time(nullptr), level.measured));
}

} // namespace

Watcher::Watcher(std::function<void()> on_change) : changed(std::move(on_change)), thread([this] { run(); }) {}

Watcher::~Watcher()
{
	{
		std::lock_guard lock(mutex);
		stop = true;
	}
	wake.notify_all();
	thread.join();
}

State
Watcher::get()
{
	std::lock_guard lock(mutex);
	return state;
}

void
Watcher::look_again()
{
	{
		std::lock_guard lock(mutex);
		everything = radio = true;
	}
	wake.notify_all();
}

void
Watcher::woke_up()
{
	{
		std::lock_guard lock(mutex);
		half_since = -1;
	}
	look_again();
}

void
Watcher::pause(bool on)
{
	std::unique_lock lock(mutex);
	paused = on;
	if (on)
		wake.wait(lock, [&] { return !reading; });
}

void
Watcher::run()
{
	while (true) {
		bool permissions, ask_radio;
		State s;
		{
			std::lock_guard lock(mutex);
			permissions = everything;
			ask_radio = radio;
			everything = radio = false;
			s = state;
		}
		Facts &f = s.facts;
		f.steamvr_found = !sys::steamvr_folder().empty();
		f.steamvr_running = sys::steamvr_running();
		f.registered = sys::is_registered();
		f.safe_mode = sys::blocked_by_safe_mode();
		const auto oculus = sys::oculus_service();
		f.oculus_installed = oculus != sys::OculusService::Missing;
		f.oculus_running = oculus == sys::OculusService::Running;

		auto usb = power::read_status(permissions);
		if (!permissions) { // As it was, for the devices that are still there.
			for (auto &device : usb.devices)
				for (const auto &before : s.usb.devices)
					if (before.instance == device.instance)
						device.may_switch_off = before.may_switch_off;
		}
		s.usb = usb;
		s.can_restore_power = power::can_restore();
		f.headset = usb.headset;
		f.main_part = usb.main_part;
		f.usb2_hub = usb.usb2_hub;
		f.usb3 = usb.usb3;
		f.cameras = usb.cameras;
		f.failed_link = usb.failed_link;
		f.power_known = usb.link || usb.suspend;
		f.power_saving = !usb.all_off();
		f.other_plans_save = usb.other_plans;

		read_battery(f.left, true);
		read_battery(f.right, false);
		std::ifstream file(sys::data_folder() / "rift-s-tracking-status.txt");
		const auto tracking = rift_s::menu::tracking_from(file, std::time(nullptr));
		f.tracking_fresh = f.steamvr_running && tracking.there && !tracking.old();
		f.room = f.tracking_fresh ? tracking.room : "";

		// Only once after each change, so that the headset is not disturbed all the time.
		const bool free = f.main_part && !f.oculus_running && !f.steamvr_running;
		if (!free) {
			f.left.paired = f.right.paired = std::nullopt;
			s.radio_problem.clear();
		} else if (ask_radio || (!f.left.paired && s.radio_problem.empty())) {
			bool allowed;
			{
				std::lock_guard lock(mutex);
				allowed = reading = !paused;
				radio |= paused;
			}
			if (allowed) {
				try {
					rift_s::Headset headset;
					bool left = false, right = false;
					for (const auto &c : pairing::Radio(headset).paired()) {
						left |= c.kind == pairing::kLeft;
						right |= c.kind == pairing::kRight;
					}
					f.left.paired = left;
					f.right.paired = right;
					s.radio_problem.clear();
				} catch (const std::exception &problem) {
					f.left.paired = f.right.paired = std::nullopt;
					s.radio_problem = problem.what();
				}
				{
					std::lock_guard lock(mutex);
					reading = false;
				}
				wake.notify_all();
			}
		}

		std::unique_lock lock(mutex);
		if (!f.headset || f.whole())
			half_since = -1;
		else if (half_since < 0)
			half_since = now_seconds();
		f.half_seconds = half_since < 0 ? 0 : now_seconds() - half_since;
		f.read = true;
		state = s;
		lock.unlock();
		changed();
		lock.lock();
		wake.wait_for(lock, std::chrono::seconds(2), [&] { return stop || everything; });
		if (stop)
			return;
		if (everything) { // Windows tells about each part of the headset on its own.
			wake.wait_for(lock, std::chrono::milliseconds(300), [&] { return stop; });
			if (stop)
				return;
		}
	}
}

} // namespace openrift
