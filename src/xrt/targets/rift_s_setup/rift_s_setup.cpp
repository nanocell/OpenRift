// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  RiftS-Setup: switches between this driver and Oculus, pairs controllers, sets the room and
 *         Windows' USB power saving.
 */
#include "rift_s_headset.hpp"
#include "rift_s_power.hpp"
#include "rift_s_room.hpp"
#include "rift_s_system.hpp"

#include "openvr.h"
#include "../../state_trackers/steamvr_drv/ovrd_battery_file.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_dashboard.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_early_start.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_island_sound.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_theme.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_vr_view.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_windows.hpp"

#include <conio.h>
#include <shellapi.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cwctype>
#include <memory>
#include <string>
#include <vector>

using namespace rift_s;

namespace {

const char *
hand_name(uint32_t kind)
{
	return kind == pairing::kLeft ? "left" : kind == pairing::kRight ? "right" : "unknown";
}

int
pair_controller(uint32_t kind)
{
	try {
		const auto result = pair(kind, [&](PairStep step) {
			if (step == PairStep::Waiting)
				printf("\nPairing the %s controller.\n"
				       "Hold %s together on that controller until its light flashes.\n"
				       "Press Esc to stop.\n\n",
				       hand_name(kind), kind == pairing::kLeft ? "MENU and Y" : "OCULUS and B");
			else if (step == PairStep::Found)
				printf("Found it, pairing...\n");
		}, [] { return _kbhit() && _getch() == 27; });
		if (result == PairResult::Stopped) {
			printf("Stopped. Nothing was changed.\n");
			return 1;
		}
		if (result == PairResult::Already)
			printf("This controller is already paired with the headset.\n");
		else
			printf("Paired. The %s controller is ready to use.\n", hand_name(kind));
		return 0;
	} catch (const std::exception &error) {
		printf("%s\n", error.what());
		return 1;
	}
}

std::string
narrow(const std::wstring &text)
{
	std::string out(text.size() * 4, '\0');
	const int size = WideCharToMultiByte(GetConsoleOutputCP(), 0, text.data(), int(text.size()), out.data(),
	                                     int(out.size()), nullptr, nullptr);
	out.resize(size_t(size > 0 ? size : 0));
	return out;
}

const char *
power_summary(const power::Status &usb)
{
	const bool plan_known = usb.link || usb.suspend;
	const bool devices_known = std::any_of(usb.devices.begin(), usb.devices.end(),
	                                       [](const auto &d) { return d.may_switch_off.has_value(); });
	if (!usb.all_off())
		return "ON, press 6 to turn it off";
	if (!plan_known && !devices_known)
		return "unknown";
	if (!usb.headset)
		return "off in the power plan, connect the headset to check its controller";
	return devices_known ? "off (recommended)" : "off in the power plan, unknown for the headset's controller";
}

//! The hand with its battery level, as far as that is known.
std::string
hand_with_battery(uint32_t kind)
{
	std::string text = hand_name(kind);
	if (kind != pairing::kLeft && kind != pairing::kRight)
		return text;
	const std::string level = rift_s_battery_text(rift_s_battery_read(kind == pairing::kLeft), std::time(nullptr));
	return level.empty() ? text : text + " " + level;
}

int
status()
{
	using system::OculusService;
	const auto oculus = system::oculus_service();
	const bool registered = system::is_registered();
	const auto radio = find_radio();
	const auto monitor = rift_s_find_monitor();
	const auto usb = power::read_status();
	const bool free_headset = oculus != OculusService::Running && !system::steamvr_running();

	printf("\n");
	printf("  Active driver:    %s\n", registered && oculus != OculusService::Running ? "open Rift S driver"
	                                   : registered ? "Oculus (the open driver is waiting for Oculus to be off)"
	                                   : oculus == OculusService::Missing ? "none"
	                                                                      : "Oculus");
	printf("  Oculus service:   %s\n", oculus == OculusService::Running   ? "running"
	                                   : oculus == OculusService::Stopped ? "stopped"
	                                                                      : "not installed");
	printf("  SteamVR:          %s\n", system::steamvr_folder().empty() ? "not found"
	                                   : system::steamvr_running()      ? "running"
	                                                                    : "closed");
	printf("  Headset on USB:   %s\n", !usb.headset  ? "no"
	                                   : !usb.usb3   ? "only half (USB 3 is missing, so are the cameras)"
	                                   : radio.empty() ? "yes, but it does not answer yet"
	                                                   : "yes");
	if (usb.headset)
		printf("  USB controller:   %s\n", narrow(usb.controller).c_str());
	printf("  USB power saving: %s\n", power_summary(usb));
	printf("  Headset screen:   %s", !monitor.connected   ? "not seen by Windows"
	                                 : monitor.on_desktop ? "part of the desktop"
	                                 : monitor.specialized ? "set aside for VR"
	                                                       : "connected, not on the desktop");
	if (monitor.on_desktop)
		printf(" (%ld x %ld at %ld, %ld, %.0f Hz)", monitor.rect.right - monitor.rect.left,
		       monitor.rect.bottom - monitor.rect.top, monitor.rect.left, monitor.rect.top, monitor.refresh_hz);
	printf("\n");
	if (system::blocked_by_safe_mode())
		printf("  Note:             SteamVR has turned this driver off after a crash. Turn it on again in\n"
		       "                    SteamVR under Settings, Startup / Shutdown, Manage SteamVR Add-Ons.\n");
	if (free_headset && !radio.empty()) {
		try {
			Headset headset;
			const auto list = pairing::Radio(headset).paired();
			printf("  Controllers:      %s", list.empty() ? "none paired" : "");
			for (size_t i = 0; i < list.size(); i++)
				printf("%s%s", i ? ", " : "", hand_with_battery(list[i].kind).c_str());
			printf("\n");
		} catch (const std::exception &problem) {
			printf("  Controllers:      %s\n", problem.what());
		}
	} else {
		// The headset is in use or absent, so this is only what the driver has noted.
		const bool noted = rift_s_battery_read(true).percent >= 0 || rift_s_battery_read(false).percent >= 0;
		if (noted)
			printf("  Controllers:      %s, %s\n", hand_with_battery(pairing::kLeft).c_str(),
			       hand_with_battery(pairing::kRight).c_str());
		else
			printf("  Controllers:      battery level not measured yet\n");
	}
	return 0;
}

int
use_open_driver()
{
	printf("Windows may ask for permission to stop the Oculus service.\n");
	std::string problem;
	if (!system::use_open_driver(problem)) {
		printf("%s\n", problem.c_str());
		return 1;
	}
	printf("The open driver is now in use. Start SteamVR.\n");
	return 0;
}

int
use_oculus()
{
	printf("Windows may ask for permission to start the Oculus service.\n");
	std::string problem;
	if (!system::use_oculus(problem)) {
		printf("%s\n", problem.c_str());
		return 1;
	}
	printf("Oculus is in use again.\n");
	return 0;
}

int
power_status(const power::Status &usb)
{
	auto plan = [](const char *label, const std::optional<power::PlanSetting> &setting, auto name) {
		if (!setting)
			printf("  %s not offered by Windows here\n", label);
		else
			printf("  %s %s plugged in, %s on battery\n", label, name(setting->plugged_in),
			       name(setting->on_battery));
	};
	printf("\n  Power saving for all USB controllers in this PC:\n");
	plan("  USB 3 link:       ", usb.link, power::link_power_name);
	plan("  Selective suspend:", usb.suspend, [](unsigned long value) { return value ? "on" : "off"; });

	printf("\n  May Windows switch these off to save power?\n");
	if (!usb.headset)
		printf("    The headset is not on USB, so its controller is unknown.\n");
	for (const auto &device : usb.devices)
		if (device.may_switch_off)
			printf("    %-4s %s\n", *device.may_switch_off ? "YES" : "no", narrow(device.name).c_str());
	if (usb.headset && std::none_of(usb.devices.begin(), usb.devices.end(),
	                                [](const auto &d) { return d.may_switch_off.has_value(); }))
		printf("    Windows does not say.\n");
	return 0;
}

int
change_power(bool restore)
{
	const auto usb = power::read_status();
	if (!restore && !usb.headset) {
		printf("Windows does not see the headset, so its USB controller is unknown. Connect it first.\n");
		return 1;
	}
	printf("Windows will ask for permission to change its power settings.\n");
	std::string problem;
	if (!power::change(restore, problem)) {
		printf("%s\n", problem.c_str());
		return 1;
	}
	printf(restore ? "The power settings are back to what they were.\n"
	               : "USB power saving is off. To get back the old settings, press 2 in this menu.\n");
	printf("Restart Windows once to be sure that every USB device follows.\n");
	return 0;
}

//! Empties the window, so each menu starts with the status at the top.
void
clear_screen()
{
	HANDLE console = GetStdHandle(STD_OUTPUT_HANDLE);
	CONSOLE_SCREEN_BUFFER_INFO info = {};
	if (!GetConsoleScreenBufferInfo(console, &info)) {
		printf("\n");
		return;
	}
	const DWORD cells = DWORD(info.dwSize.X) * DWORD(info.dwSize.Y);
	DWORD written = 0;
	FillConsoleOutputCharacterW(console, L' ', cells, {0, 0}, &written);
	FillConsoleOutputAttribute(console, info.wAttributes, cells, {0, 0}, &written);
	SetConsoleCursorPosition(console, {0, 0});
}

int
choose()
{
	printf("\n  Choose: ");
	const int key = _getch();
	if (key == 0 || key == 0xe0) { // Arrows and function keys come as two.
		_getch();
		return 0;
	}
	printf("%c\n\n", key >= 32 && key < 127 ? key : ' ');
	return key;
}

//! The menus clear the window, so leave time to read.
void
wait_for_key()
{
	printf("\n  Press any key to go back to the menu.");
	const int key = _getch();
	if (key == 0 || key == 0xe0)
		_getch();
}

void
power_menu()
{
	while (true) {
		clear_screen();
		status();
		power_status(power::read_status());
		printf("\n  USB POWER SAVING\n\n"
		       "  1  Turn it off for the headset (recommended)\n");
		if (power::can_restore())
			printf("  2  Put back the settings from before\n");
		printf("  0  Back\n");
		switch (choose()) {
		case '1':
			change_power(false);
			wait_for_key();
			break;
		case '2':
			if (power::can_restore()) {
				change_power(true);
				wait_for_key();
			}
			break;
		case '0':
		case 27:
		case 3: return;
		default: break; // Shows the status anew.
		}
	}
}

const char *
theme_title(RiftSTheme theme)
{
	return theme == RiftSTheme::Island  ? "OpenRift Island"
	       : theme == RiftSTheme::Still ? "OpenRift Island without movement"
	       : theme == RiftSTheme::Grid ? "OpenRift Floor grid"
	                                   : "SteamVR Home";
}

int
show_theme()
{
	const auto choice = rift_s_theme_read();
	printf("  Chosen: %s\n", theme_title(choice ? choice->theme : RiftSTheme::Island));
	return 0;
}

int
set_theme(RiftSTheme theme)
{
	if (!rift_s_theme_write(theme)) {
		printf("The choice could not be saved.\n");
		return 1;
	}
	printf("%s is chosen.\n", theme_title(theme));
	printf(system::steamvr_running() ? "If it does not appear within a few seconds, restart SteamVR.\n"
	                                 : "You will see it when you start SteamVR.\n");
	return 0;
}

int
show_volume()
{
	const int volume = rift_s_island_volume();
	printf(volume ? "  Sounds of the island: %d%%\n" : "  Sounds of the island: off\n", volume);
	return 0;
}

int
set_volume(int volume)
{
	if (!rift_s_set_island_volume(volume)) {
		printf("The volume could not be saved.\n");
		return 1;
	}
	return show_volume();
}

void
theme_menu()
{
	while (true) {
		clear_screen();
		status();
		printf("\n  THEME: WHAT YOU SEE WHEN NO GAME RUNS\n\n");
		show_theme();
		show_volume();
		printf("\n"
		       "  1  OpenRift Island: sand, sea and mountains, with animals\n"
		       "  2  OpenRift Floor grid: a dark, calm space\n"
		       "  3  SteamVR Home\n"
		       "  4  OpenRift Island without movement\n"
		       "  5  Sounds of the island: quieter\n"
		       "  6  Sounds of the island: louder\n"
		       "  0  Back\n\n"
		       "  3 switches SteamVR Home on, the others switch it off.\n");
		const int key = choose();
		switch (key) {
		case '1': set_theme(RiftSTheme::Island); break;
		case '2': set_theme(RiftSTheme::Grid); break;
		case '3': set_theme(RiftSTheme::Home); break;
		case '4': set_theme(RiftSTheme::Still); break;
		case '5':
		case '6':
			if (set_volume(rift_s_island_volume() + (key == '5' ? -20 : 20)) == 0)
				continue; // The line above the choices shows it.
			break;
		case '0':
		case 27:
		case 3: return;
		default: continue;
		}
		wait_for_key();
	}
}

int
show_vr_view()
{
	printf("  [%c] Force VR View Window open on start\n", rift_s_vr_view_forced() ? 'x' : ' ');
	return 0;
}

int
set_vr_view(bool on)
{
	if (!rift_s_vr_view_force(on)) {
		printf("The choice could not be saved.\n");
		return 1;
	}
	return show_vr_view();
}

int
show_close_dashboard()
{
	printf("  [%c] Close SteamVR's menu when it opens by itself\n", rift_s_closes_dashboard() ? 'x' : ' ');
	return 0;
}

int
set_close_dashboard(bool on)
{
	if (!rift_s_close_dashboard(on)) {
		printf("The choice could not be saved.\n");
		return 1;
	}
	return show_close_dashboard();
}

int
show_early_start()
{
	printf("  [%c] Start the island before your room is recognized\n", rift_s_starts_early() ? 'x' : ' ');
	return 0;
}

int
set_early_start(bool on)
{
	if (!rift_s_start_early(on)) {
		printf("The choice could not be saved.\n");
		return 1;
	}
	return show_early_start();
}

void
advanced_menu()
{
	while (true) {
		clear_screen();
		status();
		printf("\n  ADVANCED: WAYS AROUND WHAT STEAMVR DOES BY ITSELF\n\n"
		       "  1  [%c] Close SteamVR's menu when it opens by itself\n"
		       "         It does when SteamVR starts and after some games have loaded.\n"
		       "         It stays when you open it yourself.\n"
		       "  2  [%c] Force VR View Window open on start\n"
		       "         That is SteamVR's window on this PC with what the headset shows.\n"
		       "  3  [%c] Start the island before your room is recognized\n"
		       "         Your boundary is hidden until its place is known.\n"
		       "  0  Back\n\n",
		       rift_s_closes_dashboard() ? 'x' : ' ', rift_s_vr_view_forced() ? 'x' : ' ',
		       rift_s_starts_early() ? 'x' : ' ');
		int failed = 0;
		switch (choose()) {
		case '1': failed = set_close_dashboard(!rift_s_closes_dashboard()); break;
		case '2': failed = set_vr_view(!rift_s_vr_view_forced()); break;
		case '3': failed = set_early_start(!rift_s_starts_early()); break;
		case '0':
		case 27:
		case 3: return;
		default: break;
		}
		if (failed)
			wait_for_key();
	}
}

int
menu()
{
	while (true) {
		clear_screen();
		status();
		printf("\n  RIFT S SETUP\n\n"
		       "  1  Use the open driver\n"
		       "  2  Go back to Oculus\n"
		       "  3  Pair the left controller\n"
		       "  4  Pair the right controller\n"
		       "  5  Set floor, boundary and forward direction (SteamVR must be running)\n"
		       "  6  USB power saving\n"
		       "  7  Theme: what you see when no game runs\n"
		       "  8  Advanced: ways around what SteamVR does by itself\n"
		       "  0  Close\n\n"
		       "  Any other key looks up the status again.\n");
		switch (choose()) {
		case '1': use_open_driver(); break;
		case '2': use_oculus(); break;
		case '3': pair_controller(pairing::kLeft); break;
		case '4': pair_controller(pairing::kRight); break;
		case '5': room::run_setup(); break;
		case '6': power_menu(); continue;
		case '7': theme_menu(); continue;
		case '8': advanced_menu(); continue;
		case '0':
		case 27:
		case 3: return 0;
		default: continue;
		}
		wait_for_key();
	}
}

//! An argument that can hold a path with any characters.
std::wstring
wide_argument(int index)
{
	int count = 0;
	wchar_t **arguments = CommandLineToArgvW(GetCommandLineW(), &count);
	std::wstring text = arguments && index < count ? arguments[index] : L"";
	LocalFree(arguments);
	return text;
}

} // namespace

int
main(int argc, char **argv)
{
	const std::string command = argc > 1 ? argv[1] : "";
	if (command == "--oculus-off" || command == "--oculus-on")
		return system::switch_oculus_elevated(command == "--oculus-on",
		                                      argc > 2 ? strtoul(argv[2], nullptr, 10) : SERVICE_AUTO_START);
	if (command == "--usb-power-off" || command == "--usb-power-restore")
		return power::change_elevated(command == "--usb-power-restore", wide_argument(2));
	setvbuf(stdout, nullptr, _IONBF, 0);
	if (command.empty())
		return menu();
	if (command == "status")
		return status();
	if (command == "on")
		return use_open_driver();
	if (command == "off")
		return use_oculus();
	if (command == "pair-left")
		return pair_controller(pairing::kLeft);
	if (command == "pair-right")
		return pair_controller(pairing::kRight);
	if (command == "room")
		return room::run_setup();
	if (command == "room-check")
		return room::check();
	if (command == "room-view")
		return room::save_view();
	if (command == "theme") {
		if (argc < 3)
			return show_theme();
		if (const auto theme = rift_s_theme_from_name(argv[2]))
			return set_theme(*theme);
	}
	if (command == "island-volume") {
		char *end = nullptr;
		const long volume = argc > 2 ? strtol(argv[2], &end, 10) : 0;
		if (argc <= 2)
			return show_volume();
		if (end != argv[2] && *end == 0 && volume >= 0 && volume <= 100)
			return set_volume(int(volume));
	}
	if (command == "vr-view") {
		const std::string value = argc > 2 ? argv[2] : "";
		if (value.empty())
			return show_vr_view();
		if (value == "on" || value == "off")
			return set_vr_view(value == "on");
	}
	if (command == "close-dashboard") {
		const std::string value = argc > 2 ? argv[2] : "";
		if (value.empty())
			return show_close_dashboard();
		if (value == "on" || value == "off")
			return set_close_dashboard(value == "on");
	}
	if (command == "early-start") {
		const std::string value = argc > 2 ? argv[2] : "";
		if (value.empty())
			return show_early_start();
		if (value == "on" || value == "off")
			return set_early_start(value == "on");
	}
	if (command == "usb-power") {
		status();
		return power_status(power::read_status());
	}
	if (command == "usb-power-off" || command == "usb-power-restore")
		return change_power(command == "usb-power-restore");
	printf("RiftS-Setup [status | on | off | pair-left | pair-right | room | room-check | room-view |\n"
	       "             usb-power | usb-power-off | usb-power-restore |\n"
	       "             theme [island | grid | home | still] | vr-view [on | off] |\n"
	       "             island-volume [0 to 100] |\n"
	       "             close-dashboard [on | off] | early-start [on | off]]\n");
	return 2;
}
