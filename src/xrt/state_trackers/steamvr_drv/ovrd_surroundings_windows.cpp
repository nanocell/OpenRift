// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Shows the island around the user while no game runs, and follows the theme chosen in RiftS-Setup.
 *         Also sees to SteamVR's VR View window on the PC, see ovrd_vr_view.hpp.
 *
 * The moving island is OpenRift-Island, a program that this starts and watches over. The still one, which SteamVR
 * draws, is there when that does not run.
 *
 * A program of its own, because its calls to SteamVR's compositor may hang when that hangs or closes. The room setup
 * guard keeps the boundary working and must not wait for that.
 *
 * Runs as a child of vrserver: monado-surroundings <server> <unused> <stop>, inherited handles like the guard's.
 * It also shows the dark view at the start. When SteamVR hangs meanwhile, it ends to remove that and starts itself again
 * with a fourth argument, without the dark view.
 * monado-surroundings --cover-pictures <folder> writes what that shows as pictures, without SteamVR.
 */
#include "openvr.h"
#include "os/os_file.h"
#include "os/os_time.h" // windows.h
#include "util/u_private.h"
#include "ovrd_cover_windows.hpp"
#include "ovrd_dashboard.hpp"
#include "ovrd_live.hpp"
#include "ovrd_stage.hpp"
#include "ovrd_theme_apply.hpp"
#include "ovrd_vr_view.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <optional>
#include <string>
#include <thread>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

//! Not in the public header. The data starts with the step, 0 is "not in setup".
constexpr uint32_t kEventRoomSetupStep = 809;

using Get = void *(*)(const char *, vr::EVRInitError *);

template <typename... Arguments>
void
say(const char *format, Arguments... arguments)
{
	SYSTEMTIME t;
	GetLocalTime(&t);
	char text[2048] = {};
	snprintf(text, sizeof(text), format, arguments...);
	u_private_mask(text, sizeof(text)); // Logs get posted publicly.
	fprintf(stderr, "%02d:%02d:%02d.%03d island: %s", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds, text);
}

#define ovrd_log say
#include "ovrd_roomsetup_guard_process.hpp"
#undef ovrd_log

void
open_log(bool again)
{
	char root[512], path[640];
	if (!os_file_config_home(root, sizeof(root)))
		return;
	snprintf(path, sizeof(path), "%s/monado", root);
	os_file_make_dir(path);
	snprintf(path, sizeof(path), "%s/monado/rift-s-island.log", root);
	if (freopen(path, again ? "a" : "w", stderr))
		setvbuf(stderr, nullptr, _IONBF, 0);
}

//! Passes on the handles this one has got.
void
start_again()
{
	wchar_t path[1024];
	const DWORD length = GetModuleFileNameW(nullptr, path, 1024);
	if (!length || length >= 1024)
		return;
	std::wstring command = std::wstring(GetCommandLineW()) + L" again";
	STARTUPINFOW startup = {};
	startup.cb = sizeof(startup);
	PROCESS_INFORMATION info = {};
	if (!CreateProcessW(path, command.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr, nullptr, &startup, &info))
		say("could not start again, error %lu\n", GetLastError());
}

//! The driver's folder has bin/win64 with this program, and resources.
fs::path
find_resources()
{
	wchar_t path[1024];
	const DWORD length = GetModuleFileNameW(nullptr, path, 1024);
	return length && length < 1024 ? fs::path(path).parent_path().parent_path().parent_path() / "resources"
	                               : fs::path();
}

/*!
 * Ends this program with SteamVR whatever the main thread hangs in: when the server has gone, when the driver asks
 * for it, or when the main thread is done.
 */
class Leaving
{
	HANDLE events[3];

public:
	Leaving(HANDLE server, HANDLE stop) : events{server, stop, CreateEventW(nullptr, TRUE, FALSE, nullptr)}
	{
		std::thread([this] {
			WaitForMultipleObjects(3, events, FALSE, INFINITE);
			Sleep(1500);
			TerminateProcess(GetCurrentProcess(), 0);
		}).detach();
	}
	void
	begin()
	{
		SetEvent(events[2]);
	}
	//! Waits for some time. Returns true when it is time to leave.
	bool
	wait(DWORD milliseconds)
	{
		return WaitForMultipleObjects(2, events, FALSE, milliseconds) != WAIT_TIMEOUT;
	}
	//! An earlier one may still be on its way out. Waits for its end, so there are never two.
	bool
	wait_for_my_turn()
	{
		const HANDLE mutex = CreateMutexW(nullptr, FALSE, L"Local\\rifts_surroundings");
		if (!mutex)
			return false;
		const HANDLE any[] = {events[0], events[1], mutex}; // The mutex is kept until this program ends.
		const DWORD result = WaitForMultipleObjects(3, any, FALSE, INFINITE);
		return result == WAIT_OBJECT_0 + 2 || result == WAIT_ABANDONED_0 + 2;
	}
};

//! Whether SteamVR's window on the PC with the headset's picture is there.
bool
vr_view_window()
{
	const HWND window = FindWindowW(nullptr, L"VR View");
	return window && IsWindowVisible(window);
}

//! The process that SteamVR has started last, or was told of, as a game.
class LaunchedGame
{
	HANDLE process = nullptr;
	uint32_t id = 0;

public:
	LaunchedGame() = default;
	LaunchedGame(const LaunchedGame &) = delete;
	~LaunchedGame()
	{
		if (process)
			CloseHandle(process);
	}
	void
	look(vr::IVRApplications &applications, uint32_t ours)
	{
		if (applications.GetSceneApplicationState() != vr::EVRSceneApplicationState_Starting)
			return;
		char key[vr::k_unMaxApplicationKeyLength] = "";
		if (applications.GetStartingApplication(key, sizeof(key)) != vr::VRApplicationError_None || !key[0])
			return;
		const uint32_t found = applications.GetApplicationProcessId(key);
		if (found == 0 || found == id || found == ours)
			return;
		if (process)
			CloseHandle(process);
		process = OpenProcess(SYNCHRONIZE, FALSE, found);
		id = found;
		say("SteamVR starts %s, process %u%s\n", key, found, process ? "" : ", which cannot be watched");
	}
	//! 0 when it has ended.
	uint32_t
	running() const
	{
		return process && WaitForSingleObject(process, 0) == WAIT_TIMEOUT ? id : 0;
	}
};

class Surroundings
{
	Get get;
	vr::IVRSystem *system;
	vr::IVRSettings *settings;
	vr::IVRApplications *applications;
	RoomSetupGuardProcess moving{L"OpenRift-Island.exe", 1000};
	RiftSLive<RoomSetupGuardProcess> live{moving};
	RiftSLoading loading_in_steam, loading_process;
	LaunchedGame launched;
	vr::IVROverlay *overlay = nullptr;
	RiftSDashboardShare dashboard_button;
	RiftSDashboardWatch dashboard_watch;
	vr::EVRSceneApplicationState last_state = vr::EVRSceneApplicationState_None;
	uint32_t last_process = 0;
	bool was_loading = false;
	bool still = false; //!< The user has chosen the island without movement.
	const fs::path resources = find_resources();
	std::optional<RiftSStage<vr::IVRCompositor, vr::IVRApplications>> stage;
	std::string handled; //!< The choice that needs nothing more.
	int failures = 0;
	Clock::time_point next_theme{}, next_background{}, next_compositor{};
	bool island = false;

	//! The game that Steam has started last and that still runs, 0 without one.
	static uint32_t
	steam_game()
	{
		DWORD app = 0, size = sizeof(app);
		const LSTATUS error = RegGetValueW(HKEY_CURRENT_USER, L"Software\\Valve\\Steam", L"RunningAppID",
		                                   RRF_RT_REG_DWORD, nullptr, &app, &size);
		constexpr DWORD steamvr = 250820; // While no game runs.
		return error == ERROR_SUCCESS && app != steamvr ? app : 0;
	}

	void
	follow_choice(Clock::time_point now)
	{
		const auto choice = rift_s_theme_read();
		const std::string mark = choice ? choice->mark() : "none";
		still = choice && choice->theme == RiftSTheme::Still;
		if (mark == handled || now < next_theme)
			return;
		if (rift_s_theme_apply(*settings, resources, [](auto... arguments) { say(arguments...); }) || ++failures == 5) {
			// Trying for ever could undo what the user changes in SteamVR meanwhile.
			handled = mark;
			failures = 0;
			next_background = {};
		} else {
			next_theme = now + std::chrono::seconds(2 << failures);
		}
	}

public:
	Surroundings(Get g, vr::IVRSystem *v, vr::IVRSettings *s, vr::IVRApplications *a)
	    : get(g), system(v), settings(s), applications(a)
	{}

	//! A game on its way is there only for a moment before SteamVR forgets it for a while, and the dashboard that
	//! opens by itself after a start has to go at once.
	bool
	changing()
	{
		return dashboard_watch.expects(Clock::now()) ||
		       applications->GetSceneApplicationState() == vr::EVRSceneApplicationState_Starting;
	}

	bool
	game_runs()
	{
		if (applications->GetSceneApplicationState() == vr::EVRSceneApplicationState_None)
			return false;
		if (!moving.running())
			return true;
		// 0 while the moving island is on its way in or out.
		const uint32_t process = applications->GetCurrentSceneProcessId();
		return process != 0 && process != moving.id();
	}

	//! Who runs and who is on its way, to tell later why the island came or went.
	void
	log_scene()
	{
		const auto state = applications->GetSceneApplicationState();
		const uint32_t process = applications->GetCurrentSceneProcessId();
		if (state == last_state && process == last_process)
			return;
		last_state = state;
		last_process = process;
		char starting[vr::k_unMaxApplicationKeyLength] = "", running[vr::k_unMaxApplicationKeyLength] = "";
		applications->GetStartingApplication(starting, sizeof(starting));
		if (process)
			applications->GetApplicationKeyByProcessId(process, running, sizeof(running));
		say("SteamVR: state %d, process %u %s%s, starting \"%s\", Steam runs %u\n", int(state), process, running,
		    process && process == moving.id() ? " (the island)" : "", starting, steam_game());
	}

	void
	update(bool game, bool in_room_setup)
	{
		const auto now = Clock::now();
		log_scene();
		launched.look(*applications, moving.id());
		follow_choice(now);
		if (!game && now >= next_background) {
			next_background = now + std::chrono::seconds(1);
			// SteamVR's background decides, so that choosing another one there removes the model too.
			char background[1024] = "";
			vr::EVRSettingsError error = vr::VRSettingsError_None;
			settings->GetString("steamvr", "background", background, sizeof(background), &error);
			const fs::path picture = rift_s_theme_from_utf8(error == vr::VRSettingsError_None ? background : "");
			island = rift_s_theme_is_ours(picture) && picture.filename() == "island.png";
		}
		// The model would cover the cameras' picture, which SteamVR's room setup needs.
		const bool wanted = island && !in_room_setup;
		if (!stage && wanted && !game && now >= next_compositor) {
			next_compositor = now + std::chrono::seconds(5);
			vr::EVRInitError error = vr::VRInitError_None;
			auto *compositor = static_cast<vr::IVRCompositor *>(get(vr::IVRCompositor_Version, &error));
			if (compositor)
				stage.emplace(compositor, applications, resources / "environments" / "island" / "island.obj");
			else
				say("no compositor yet, error %d\n", int(error));
		}
		live.let_go(applications->GetSceneApplicationState() == vr::EVRSceneApplicationState_Quitting, now,
		            [](auto... arguments) { say(arguments...); });
		const uint32_t app = steam_game();
		uint32_t scene = applications->GetCurrentSceneProcessId();
		if (scene == moving.id())
			scene = 0;
		const bool loads_in_steam = loading_in_steam.update(app, scene, now);
		const bool loads = loading_process.update(launched.running(), scene, now) || loads_in_steam;
		if (loads != was_loading)
			say("%s, Steam runs %u, process %u\n", loads ? "a game loads" : "no game loads any more", app, launched.running());
		was_loading = loads;
		const bool free = !loads && applications->GetSceneApplicationState() == vr::EVRSceneApplicationState_None;
		const bool worn = system->GetTrackedDeviceActivityLevel(vr::k_unTrackedDeviceIndex_Hmd) ==
		                  vr::k_EDeviceActivityLevel_UserInteraction;
		if (!overlay) {
			vr::EVRInitError error = vr::VRInitError_None;
			overlay = static_cast<vr::IVROverlay *>(get(vr::IVROverlay_Version, &error));
		}
		const bool dashboard = overlay && overlay->IsDashboardVisible();
		const char *leave_it = in_room_setup                           ? "in room setup"
		                       : dashboard && !rift_s_closes_dashboard() ? "closing it is switched off"
		                                                                 : nullptr;
		if (dashboard_watch.update(dashboard, scene, dashboard_button.since_user_ms(), leave_it, worn, now,
		                           [](auto... arguments) { say(arguments...); }))
			dashboard_button.ask_for_press();
		live.update(stage && wanted && !still && !game, free, worn, dashboard, now, [](auto... arguments) { say(arguments...); });
		if (stage)
			stage->update(wanted, now, [](auto... arguments) { say(arguments...); });
	}
};

void
run(Leaving &leaving, Get get, bool with_cover)
{
	vr::EVRInitError error = vr::VRInitError_None;
	auto *system = static_cast<vr::IVRSystem *>(get(vr::IVRSystem_Version, &error));
	auto *settings = static_cast<vr::IVRSettings *>(get(vr::IVRSettings_Version, &error));
	auto *applications = static_cast<vr::IVRApplications *>(get(vr::IVRApplications_Version, &error));
	if (!system || !settings || !applications) {
		say("SteamVR lacks an interface, error %d\n", int(error));
		return;
	}
	std::optional<RiftSCoverThread> cover;
	if (with_cover)
		cover.emplace(get, start_again);
	Surroundings surroundings(get, system, settings, applications);
	say("running\n");
	RiftSVrView vr_view;
	bool in_room_setup = false, game = false;
	// Looks less often while a game runs.
	while (!leaving.wait(game && !surroundings.changing() ? 1000 : 100)) {
		vr::VREvent_t event{};
		while (system->PollNextEvent(&event, sizeof(event))) {
			if (event.eventType == vr::VREvent_Quit) {
				leaving.begin(); // From here on nothing may take long.
				// SteamVR has often noted by now that the window is closed. The next start may read that before the
				// driver can change it.
				rift_s_vr_view_apply(*settings, "at the end", [](auto... arguments) { say(arguments...); });
				return;
			}
			if (event.eventType == kEventRoomSetupStep) {
				uint32_t step = 0;
				memcpy(&step, &event.data, sizeof(step));
				in_room_setup = step != 0;
				if (cover)
					cover->in_setup = in_room_setup;
			}
			if (event.eventType == vr::VREvent_Compositor_StageOverrideReady)
				say("a model is ready\n");
		}
		game = surroundings.game_runs();
		surroundings.update(game, in_room_setup);
		vr_view.update(*settings, vr_view_window, Clock::now(), [](auto... arguments) { say(arguments...); });
	}
	leaving.begin();
}

} // namespace

int WINAPI
WinMain(HINSTANCE, HINSTANCE, LPSTR, int)
{
	if (__argc == 3 && strcmp(__argv[1], "--cover-pictures") == 0)
		return rift_s_cover_pictures(__argv[2]);
	if (__argc != 4 && __argc != 5)
		return 1; // Started by the driver only.
	const bool again = __argc == 5;
	auto handle = [](const char *text) { return reinterpret_cast<HANDLE>(uintptr_t(strtoull(text, nullptr, 10))); };
	static Leaving leaving(handle(__argv[1]), handle(__argv[3]));
	if (!leaving.wait_for_my_turn())
		return 0;
	open_log(again);

	// Beside this program, never from the search path. Without System32 the library loads, but cannot find
	// the user's folders and reports error 110.
	HMODULE library = LoadLibraryExW(L"openvr_api.dll", nullptr,
	                                 LOAD_LIBRARY_SEARCH_APPLICATION_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
	if (!library) {
		say("openvr_api.dll is missing, error %lu\n", GetLastError());
		return 1;
	}
	auto init = reinterpret_cast<uint32_t (*)(vr::EVRInitError *, vr::EVRApplicationType, const char *)>(
	    GetProcAddress(library, "VR_InitInternal2"));
	auto get = reinterpret_cast<Get>(GetProcAddress(library, "VR_GetGenericInterface"));
	auto shutdown = reinterpret_cast<void (*)()>(GetProcAddress(library, "VR_ShutdownInternal"));
	if (!init || !get || !shutdown)
		return 1;

	vr::EVRInitError error = vr::VRInitError_None, logged = vr::VRInitError_None;
	while (true) {
		init(&error, vr::VRApplication_Background, nullptr);
		if (error == vr::VRInitError_None)
			break;
		if (error != logged)
			say("SteamVR refused the connection, error %d\n", int(error));
		logged = error;
		if (leaving.wait(100)) // The dark view has to be there early.
			return 0;
	}
	try {
		run(leaving, get, !again);
	} catch (const std::exception &problem) {
		say("stopped: %s\n", problem.what());
	}
	leaving.begin();
	shutdown();
	say("finished\n");
	return 0;
}
