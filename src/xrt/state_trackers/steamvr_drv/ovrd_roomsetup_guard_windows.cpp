// Copyright 2026, lbgos
// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Guards SteamVR's own room setup on Windows and tells the tracker about it.
 *
 * The Windows counterpart of ovrd_roomsetup_guard.cpp. It follows SteamVR's in-headset room setup, has the
 * tracker save the map of the room together with the boundary, and puts the previous calibration back when
 * the compositor dies during a setup. The parts of the original that work around Linux and NVIDIA display
 * faults have no counterpart here.
 *
 * Runs as a child of vrserver: monado-roomsetup-guard <server> <ready> <stop>, three inherited handles.
 */
#include "openvr.h"
#include "os/os_file.h"
#include "os/os_time.h"
#include "util/u_private.h"
#include "ovrd_roomsetup_floor.hpp"
#include "ovrd_world_status.hpp"
#include "../../drivers/rift_s/rift_s_world_control.h"

#include <cjson/cJSON.h>
#include <tlhelp32.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

//! One line in the log, with the time.
void
log_line(const char *format, ...)
{
	SYSTEMTIME now;
	GetLocalTime(&now);
	char text[2048] = {};
	va_list arguments;
	va_start(arguments, format);
	vsnprintf(text, sizeof(text), format, arguments);
	va_end(arguments);
	u_private_mask(text, sizeof(text)); // Logs get posted publicly.
	fprintf(stderr, "%02d:%02d:%02d.%03d guard: %s", now.wHour, now.wMinute, now.wSecond, now.wMilliseconds, text);
}

/*
 * Files
 */

std::string
read_file(const fs::path &path)
{
	std::ifstream stream(path, std::ios::binary);
	if (!stream)
		return {};
	stream.seekg(0, std::ios::end);
	auto size = stream.tellg();
	if (size <= 0 || size > 4 * 1024 * 1024)
		return {};
	std::string bytes(static_cast<size_t>(size), '\0');
	stream.seekg(0);
	stream.read(bytes.data(), bytes.size());
	return stream ? bytes : std::string{};
}

fs::path
calibration_path()
{
	char config[1024];
	if (!os_file_config_home(config, sizeof(config)))
		return {};
	auto bytes = read_file(fs::path(config) / "openvr" / "openvrpaths.vrpath");
	std::unique_ptr<cJSON, decltype(&cJSON_Delete)> json(cJSON_Parse(bytes.c_str()), cJSON_Delete);
	auto *entry = cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(json.get(), "config"), 0);
	if (!cJSON_IsString(entry) || !entry->valuestring[0])
		return {};
	return fs::u8path(entry->valuestring) / "chaperone_info.vrchap";
}

//! Room setup is the only action that may establish a new physical world.
void
world_command(const char *command)
{
	char path[1024], temp[1050];
	rift_s_world_control_path("command", path, sizeof(path));
	snprintf(temp, sizeof(temp), "%s.tmp", path);
	FILE *file = fopen(temp, "w");
	if (!file) {
		log_line("could not write the command %s\n", command);
		return;
	}
	fprintf(file, "%lld %s\n", (long long)os_monotonic_get_ns(), command);
	bool ok = fclose(file) == 0 && os_file_replace(temp, path);
	log_line("world command %s sent=%d\n", command, ok);
}


/*
 * Processes
 */

struct CloseHandleDeleter
{
	void
	operator()(HANDLE handle) const
	{
		CloseHandle(handle);
	}
};
using Handle = std::unique_ptr<void, CloseHandleDeleter>;

bool
exited(HANDLE process)
{
	return process == nullptr || WaitForSingleObject(process, 0) != WAIT_TIMEOUT;
}

//! The compositor of this logon session. Holding the handle pins this very process, not its reusable id.
Handle
find_compositor()
{
	DWORD session = 0;
	ProcessIdToSessionId(GetCurrentProcessId(), &session);
	HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
	if (snapshot == INVALID_HANDLE_VALUE)
		return {};
	Handle owner(snapshot), result;
	PROCESSENTRY32W entry = {};
	entry.dwSize = sizeof(entry);
	for (BOOL more = Process32FirstW(snapshot, &entry); more; more = Process32NextW(snapshot, &entry)) {
		DWORD other = 0;
		if (_wcsicmp(entry.szExeFile, L"vrcompositor.exe") != 0 ||
		    !ProcessIdToSessionId(entry.th32ProcessID, &other) || other != session)
			continue;
		result.reset(OpenProcess(SYNCHRONIZE, FALSE, entry.th32ProcessID));
		if (!exited(result.get()))
			return result;
	}
	return {};
}


/*
 * Calibration
 */

struct Snapshot
{
	std::string file;
	std::vector<char> exported;
};

std::optional<Snapshot>
take_snapshot(vr::IVRChaperoneSetup &setup, const fs::path &path)
{
	Snapshot saved{read_file(path), {}};
	uint32_t size = 0;
	setup.ExportLiveToBuffer(nullptr, &size);
	if (saved.file.empty() || size == 0 || size > 4 * 1024 * 1024)
		return std::nullopt;
	saved.exported.resize(size_t(size) + 1, 0);
	if (!setup.ExportLiveToBuffer(saved.exported.data(), &size))
		return std::nullopt;
	return saved;
}

//! The unbounded session universe has no perimeter, which CommitWorkingCopy rejects. Without
//! require_commit the calibration is restored from the file alone.
bool
restore(vr::IVRChaperoneSetup &setup, const fs::path &path, const Snapshot &saved, bool require_commit = true)
{
	setup.RevertWorkingCopy();
	bool committed = setup.ImportFromBufferToWorking(saved.exported.data(), 0) &&
	                 setup.CommitWorkingCopy(vr::EChaperoneConfigFile_Live);
	if (!committed && require_commit)
		return false;
	// Commit updates the live calibration. Restore the complete file too, including other universes and
	// formatting that OpenVR's export does not retain.
	auto temporary = path;
	temporary += ".monado-guard-" + std::to_string(GetCurrentProcessId());
	std::error_code error;
	{
		std::ofstream stream(temporary, std::ios::binary | std::ios::trunc);
		stream.write(saved.file.data(), saved.file.size());
		stream.flush();
		if (!stream) {
			stream.close();
			fs::remove(temporary, error);
			return false;
		}
	}
	BOOL replaced = FALSE;
	for (int attempt = 0; attempt < 20 && !replaced; attempt++) {
		replaced = MoveFileExW(temporary.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH);
		if (!replaced)
			Sleep(10);
	}
	if (!replaced) {
		fs::remove(temporary, error);
		return false;
	}
	setup.ReloadFromDisk(vr::EChaperoneConfigFile_Live);
	return read_file(path) == saved.file;
}

//! Whether the saved room, universe 2, is the same in both of SteamVR's calibration files, or in neither.
bool
same_room(const std::string &a, const std::string &b)
{
	using Json = std::unique_ptr<cJSON, decltype(&cJSON_Delete)>;
	const Json files[] = {{cJSON_Parse(a.c_str()), cJSON_Delete}, {cJSON_Parse(b.c_str()), cJSON_Delete}};
	const cJSON *rooms[2] = {};
	for (int i = 0; i < 2; i++) {
		const cJSON *room = nullptr;
		cJSON_ArrayForEach(room, cJSON_GetObjectItemCaseSensitive(files[i].get(), "universes"))
		{
			const cJSON *id = cJSON_GetObjectItemCaseSensitive(room, "universeID");
			if (cJSON_IsString(id) && strcmp(id->valuestring, "2") == 0)
				rooms[i] = room;
		}
	}
	if (!rooms[0] || !rooms[1])
		return rooms[0] == rooms[1];
	// Not the time and other notes, which SteamVR may write anew.
	for (const char *key : {"collision_bounds", "play_area", "standing"}) {
		const cJSON *one = cJSON_GetObjectItemCaseSensitive(rooms[0], key);
		const cJSON *other = cJSON_GetObjectItemCaseSensitive(rooms[1], key);
		if (one != other && !cJSON_Compare(one, other, true))
			return false;
	}
	return true;
}

bool
same_transform(const vr::HmdMatrix34_t &a, const vr::HmdMatrix34_t &b)
{
	for (int row = 0; row < 3; ++row)
		for (int column = 0; column < 4; ++column)
			if (std::fabs(a.m[row][column] - b.m[row][column]) > 1e-4f)
				return false;
	return true;
}


/*
 * Messages in the headset
 */

class Notifier
{
	vr::IVROverlay *overlays;
	vr::IVRNotifications *notifications;
	vr::VROverlayHandle_t overlay = vr::k_ulOverlayHandleInvalid;
	std::string delivered;
	vr::VRNotificationId persistent = 0;
	Clock::time_point next_attempt{};

	bool
	available()
	{
		if (!overlays || !notifications)
			return false;
		if (overlay == vr::k_ulOverlayHandleInvalid)
			overlays->CreateOverlay("monado.roomsetup.guard", "Rift S room", &overlay);
		return overlay != vr::k_ulOverlayHandleInvalid;
	}

public:
	Notifier(vr::IVROverlay *o, vr::IVRNotifications *n) : overlays(o), notifications(n)
	{
		available();
	}
	~Notifier()
	{
		if (persistent)
			notifications->RemoveNotification(persistent);
		if (overlay != vr::k_ulOverlayHandleInvalid)
			overlays->DestroyOverlay(overlay);
	}
	void
	say(const char *text, vr::EVRNotificationType type)
	{
		vr::VRNotificationId id = 0;
		if (available())
			notifications->CreateNotification(overlay, 0, type, text, vr::EVRNotificationStyle_Application,
			                                  nullptr, &id);
		log_line("%s\n", text);
	}
	//! One lasting warning. Remembered only once OpenVR has accepted it, so a failure is tried again.
	void
	warn(const std::string &warning)
	{
		auto now = Clock::now();
		if (warning == delivered || now < next_attempt || !available())
			return;
		next_attempt = now + std::chrono::seconds(1);
		if (persistent) {
			auto error = notifications->RemoveNotification(persistent);
			if (error != vr::VRNotificationError_OK &&
			    error != vr::VRNotificationError_InvalidNotificationId)
				return;
			persistent = 0;
			delivered.clear();
		}
		if (!warning.empty()) {
			vr::VRNotificationId created = 0;
			if (notifications->CreateNotification(overlay, 0, vr::EVRNotificationType_Persistent,
			                                      warning.c_str(), vr::EVRNotificationStyle_Application,
			                                      nullptr, &created) != vr::VRNotificationError_OK)
				return;
			persistent = created;
			log_line("warning: %s\n", warning.c_str());
		}
		delivered = warning;
	}
};

//! Only for someone who wears the headset. The room is usually found within seconds after putting it on. @p guessed is
//! whether the saved room is in use although it was not recognised yet, with the boundary hidden.
std::string
warning_for(const World &world, bool guessed)
{
	static std::string state;
	static Clock::time_point since;
	const std::string &status = world.state;
	const std::string now = world.standby ? "standby" : status;
	if (now != state) {
		state = now;
		since = Clock::now();
	}
	// monado-surroundings says so meanwhile.
	if (world.standby || world.room_wait || Clock::now() - since < std::chrono::seconds(status == "relocalizing" ? 5 : 3))
		return {};
	if (status == "save_failed")
		return "The room could not be saved. Open RiftS-Setup on the PC and press 5 again.";
	if (status == "unanchored")
		return "No saved room yet. Open RiftS-Setup on the PC and press 5 to set your boundary.";
	// On the island nobody has to do anything, but should know that nothing shows the walls.
	if (status == "relocalizing" && guessed)
		return "Your boundary is not shown yet, because your room has not been recognized.";
	if (status == "relocalizing")
		return "Looking for your room. Uncover the headset cameras and look around. If it is not found, open "
		       "RiftS-Setup on the PC and press 5.";
	return {};
}


/*
 * The cameras' picture during room setup
 */

//! Room setup needs Room View. At other times it would cover the background, so it is on only for the setup.
class RoomView
{
	vr::IVRSettings *settings;
	bool shown = false;
	int32_t view = 0, style = 0;

public:
	explicit RoomView(vr::IVRSettings *s) : settings(s) {}
	~RoomView()
	{
		show(false);
	}
	void
	show(bool on)
	{
		if (!settings || on == shown)
			return;
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		if (on) {
			view = settings->GetInt32("camera", "roomView", &error);
			style = settings->GetInt32("camera", "roomViewStyle", &error);
		}
		settings->SetInt32("camera", "roomViewStyle", on ? 4 : style, &error); // 4 is opaque video.
		settings->SetInt32("camera", "roomView", on ? 1 : view, &error);
		shown = on;
		log_line("room view %s, error %d\n", on ? "on for the setup" : "as before", error);
	}
};


/*
 * Following SteamVR's room setup
 */

//! Not in the public header. The data starts with the step, 0 is "not in setup".
constexpr uint32_t kEventRoomSetupStep = 809;

bool
drawing(uint32_t step)
{
	return step == 5 || step == 7;
}

bool
shows_floor(uint32_t step)
{
	return step == 2 || step == 3 || drawing(step);
}

class Guard
{
	vr::IVRSystem &system;
	vr::IVRChaperoneSetup *setup;
	Notifier &notifier;
	HANDLE ready;
	fs::path path = calibration_path();
	std::unique_ptr<roomsetup::SavedFloor> floor;
	RoomView room_view;
	const bool available;

	std::optional<Snapshot> saved;
	Handle compositor;
	uint32_t step = 0;
	bool failed = false, failure_handled = false, native_commit = false;
	Clock::time_point commit_deadline{}, exit_deadline{};

	bool world_setup = false, saved_plane_trusted = false;
	Clock::time_point world_cancel_deadline{};

	bool floor_pending = false;
	Clock::time_point floor_deadline{};

	// Quick Calibrate puts the floor where the headset is. Off-head the Rift S is in standby and holds its
	// last head pose, so a calibration made then puts the floor at head height. Keep the last calibration
	// made while worn and restore it over such a change.
	std::optional<Snapshot> worn_calibration;
	vr::HmdMatrix34_t worn_standing{};
	uint64_t worn_universe = 0;
	bool calibration_changed = false;

	vr::IVRChaperone *chaperone;
	Clock::time_point next_session_check{};
	int session_attempts = 0, bounds_lines = 0;
	std::optional<Snapshot> before_session;
	Clock::time_point session_settled{};
	Clock::time_point next_bounds_check{};
	bool bounds_visible = false;

	uint64_t
	universe()
	{
		return system.GetUint64TrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd,
		                                             vr::Prop_CurrentUniverseId_Uint64);
	}
	void
	remember_calibration()
	{
		worn_calibration = take_snapshot(*setup, path);
		worn_standing = system.GetRawZeroPoseToStandingAbsoluteTrackingPose();
		worn_universe = universe();
	}

	/*!
	 * Until the room is recognized, SteamVR uses another tracking space. Without any calibration for it, it asks
	 * for its own room setup each time the headset is put on. Give it a floor and a boundary that is too far away
	 * to be seen. Once is enough, SteamVR keeps it.
	 */
	void
	calibrate_session()
	{
		const auto now = Clock::now();
		if (!chaperone || !available || step != 0 || world_setup || session_attempts >= 3 || now < next_session_check)
			return;
		next_session_check = now + std::chrono::seconds(2);
		const World world = world_status();
		// Only while the room cannot be recognized at any moment, or this could end up in the room's own space.
		if (world.state == "setup" || (!world.standby && world.state != "unanchored") || universe() != 3 ||
		    chaperone->GetCalibrationState() == vr::ChaperoneCalibrationState_OK)
			return;
		const auto before = take_snapshot(*setup, path);
		if (!before)
			return;
		session_attempts++;
		const vr::HmdMatrix34_t standing = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}}};
		vr::HmdMatrix34_t seated = standing;
		seated.m[1][3] = 1.2f;
		const float r = 25, height = 2.43f;
		vr::HmdVector2_t corners[4] = {{{-r, -r}}, {{r, -r}}, {{r, r}}, {{-r, r}}};
		vr::HmdQuad_t walls[4];
		for (int i = 0; i < 4; i++) {
			const auto &a = corners[i], &b = corners[(i + 1) % 4];
			walls[i].vCorners[0] = {{a.v[0], 0, a.v[1]}};
			walls[i].vCorners[1] = {{a.v[0], height, a.v[1]}};
			walls[i].vCorners[2] = {{b.v[0], height, b.v[1]}};
			walls[i].vCorners[3] = {{b.v[0], 0, b.v[1]}};
		}
		setup->RevertWorkingCopy();
		setup->SetWorkingStandingZeroPoseToRawTrackingPose(&standing);
		setup->SetWorkingSeatedZeroPoseToRawTrackingPose(&seated);
		setup->SetWorkingPlayAreaSize(2, 2);
		setup->SetWorkingPerimeter(corners, 4);
		setup->SetWorkingCollisionBoundsInfo(walls, 4);
		const bool ok = setup->CommitWorkingCopy(vr::EChaperoneConfigFile_Live);
		const uint64_t after = universe();
		log_line("calibration for the time before the room is recognized: set=%d space=%llu\n", ok,
		         (unsigned long long)after);
		if (after != 3) {
			log_line("the space changed meanwhile, previous calibration restored=%d\n",
			         restore(*setup, path, *before, false));
		} else if (ok) {
			before_session = before;
			session_settled = now + std::chrono::seconds(3);
		}
		remember_calibration();
	}

	//! SteamVR applies and writes a calibration some time after the commit. The saved room has to be in there still.
	void
	check_session()
	{
		if (!before_session || Clock::now() < session_settled)
			return;
		const std::string file = read_file(path);
		const bool kept = same_room(file, before_session->file);
		log_line("calibration for the time before the room is recognized: written=%d room kept=%d\n",
		         file != before_session->file, kept);
		if (!kept)
			log_line("previous calibration restored=%d\n", restore(*setup, path, *before_session, false));
		before_session.reset();
		remember_calibration();
	}

	//! For finding out why someone did or did not see the boundary.
	void
	watch_bounds()
	{
		if (Clock::now() < next_bounds_check)
			return;
		next_bounds_check = Clock::now() + std::chrono::milliseconds(250);
		const bool visible = chaperone && chaperone->AreBoundsVisible();
		if (visible == bounds_visible || bounds_lines >= 400)
			return;
		bounds_visible = visible;
		bounds_lines++;
		log_line("boundary %s\n", visible ? "shown" : "hidden");
	}

	void
	repair()
	{
		failure_handled = true;
		// Hide setup until a fresh SteamVR session, while retaining protection against a late Accept.
		ResetEvent(ready);
		bool ok = saved && restore(*setup, path, *saved);
		log_line("previous calibration restored=%d\n", ok);
		notifier.say(ok ? "Room Setup failed. Your previous boundary was restored. Restart SteamVR before "
		                  "drawing again."
		                : "Room Setup failed and the previous boundary could not be restored. Take the headset "
		                  "off and run Room Setup again after restarting SteamVR.",
		             vr::EVRNotificationType_Persistent);
	}

	void
	on_step(uint32_t next)
	{
		const auto now = Clock::now();
		log_line("room setup step %u -> %u\n", step, next);
		room_view.show(next != 0);
		if (drawing(next) && !drawing(step) && !failed) {
			saved = take_snapshot(*setup, path);
			exit_deadline = {};
			compositor = find_compositor();
			if (!saved || !compositor)
				log_line("this setup is not protected, snapshot=%d compositor=%d\n",
				        saved.has_value(), compositor != nullptr);
		}
		if (next == 0 && drawing(step)) {
			native_commit = true;
			exit_deadline = now + std::chrono::seconds(5);
			commit_deadline = now + std::chrono::seconds(2);
			failed |= saved && compositor && exited(compositor.get());
		}
		if (shows_floor(next) && !world_setup && !failed) {
			// Capture trust before begin switches the tracker into a new setup frame.
			saved_plane_trusted = world_status().state == "localized" && universe() == 2;
			world_setup = true;
			world_command("begin");
		}
		// Setup reopened within the cancel delay continues; a late cancel would end it mid-drawing.
		world_cancel_deadline = next == 0 && world_setup ? now + std::chrono::seconds(2) : Clock::time_point{};
		step = next;
		if (shows_floor(next)) {
			floor_pending = true;
			floor_deadline = now + std::chrono::seconds(1);
		}
	}

	void
	on_finished()
	{
		if (!native_commit)
			return;
		// Cancel has the same step-zero event, but no immediate commit. A later unrelated calibration
		// edit must not inherit that attempt.
		const bool immediate = Clock::now() <= commit_deadline;
		native_commit = false; // Our restore also emits this event.
		if (!immediate)
			return;
		failed |= saved && compositor && exited(compositor.get());
		if (failed) {
			// A handled failure already restored its snapshot. Later finishes must not restore that
			// stale snapshot over a newer setup.
			if (!failure_handled)
				repair();
			return;
		}
		if (world_setup) {
			world_command("save");
			world_setup = false;
			world_cancel_deadline = {};
		}
	}

	void
	check_calibration()
	{
		calibration_changed = false;
		if (before_session) // Our own change.
			return;
		const bool standby = system.GetTrackedDeviceActivityLevel(vr::k_unTrackedDeviceIndex_Hmd) ==
		                     vr::k_EDeviceActivityLevel_Standby;
		const auto current = universe();
		if (standby && step == 0 && worn_calibration && current == worn_universe &&
		    !same_transform(system.GetRawZeroPoseToStandingAbsoluteTrackingPose(), worn_standing)) {
			// SteamVR applies the reload asynchronously; its change event re-checks the result.
			bool ok = restore(*setup, path, *worn_calibration, false);
			log_line("calibration made off-head reverted=%d\n", ok);
			notifier.say(ok ? "The headset has to be worn for Quick Calibrate. The previous floor and "
			                  "boundary were kept."
			                : "Quick Calibrate ran while the headset was off and could not be undone. Run "
			                  "Room Setup before playing.",
			             vr::EVRNotificationType_Transient);
		} else if (!standby || current != worn_universe) {
			remember_calibration();
		}
	}

public:
	Guard(vr::IVRSystem &s, vr::IVRChaperoneSetup *c, Notifier &n, HANDLE r,
	      std::unique_ptr<roomsetup::SavedFloor> f, vr::IVRSettings *settings, vr::IVRChaperone *bounds)
	    : system(s), setup(c), notifier(n), ready(r), floor(std::move(f)), room_view(settings),
	      available(c != nullptr && !path.empty() && take_snapshot(*c, path).has_value()), chaperone(bounds)
	{
		if (!available) {
			log_line("no calibration to protect, room setup stays off\n");
			return;
		}
		floor->publish();
		remember_calibration();
		SetEvent(ready);
	}
	~Guard()
	{
		if (world_setup)
			world_command("cancel");
	}

	//! Returns false when SteamVR closes.
	bool
	update()
	{
		// Test before consuming Accept's events, including a compositor that exits right before Accept.
		if ((drawing(step) || Clock::now() <= exit_deadline) && saved && !failure_handled && compositor &&
		    exited(compositor.get())) {
			failed = true;
			log_line("the compositor exited during room setup\n");
			repair();
		}

		vr::VREvent_t event{};
		while (system.PollNextEvent(&event, sizeof(event))) {
			switch (event.eventType) {
			case vr::VREvent_Quit: return false;
			case kEventRoomSetupStep:
				if (available) {
					uint32_t next = 0;
					memcpy(&next, &event.data, sizeof(next));
					on_step(next);
				}
				break;
			case vr::VREvent_ChaperoneRoomSetupFinished: on_finished(); break;
			case vr::VREvent_ChaperoneUniverseHasChanged:
			case vr::VREvent_ChaperoneDataHasChanged:
			case vr::VREvent_StandingZeroPoseReset: calibration_changed = available; break;
			default: break;
			}
		}

		if (calibration_changed)
			check_calibration();
		if (world_setup && world_cancel_deadline != Clock::time_point{} && Clock::now() >= world_cancel_deadline) {
			world_command("cancel");
			world_setup = false;
			world_cancel_deadline = {};
		}
		const World world = world_status();
		notifier.warn(warning_for(world, world.room_unseen && universe() == 2));
		calibrate_session();
		check_session();
		watch_bounds();
		if (floor_pending && (step == 0 || floor->publish(step == 2, saved_plane_trusted) ||
		                      Clock::now() > floor_deadline))
			floor_pending = false;
		return true;
	}
};

void
open_log()
{
	char root[512], path[640];
	if (!os_file_config_home(root, sizeof(root)))
		return;
	snprintf(path, sizeof(path), "%s/monado", root);
	os_file_make_dir(path);
	snprintf(path, sizeof(path), "%s/monado/rift-s-guard.log", root);
	if (freopen(path, "w", stderr))
		setvbuf(stderr, nullptr, _IONBF, 0);
}

template <typename T>
T *
openvr_interface(void *(*get)(const char *, vr::EVRInitError *), const char *version)
{
	vr::EVRInitError error = vr::VRInitError_None;
	auto *result = static_cast<T *>(get(version, &error));
	if (!result)
		log_line("SteamVR offers no %s, error %d\n", version, error);
	return result;
}

} // namespace

int WINAPI
WinMain(HINSTANCE, HINSTANCE, LPSTR, int)
{
	open_log();
	if (__argc != 4) {
		log_line("started by the driver only\n");
		return 1;
	}
	auto handle = [](const char *text) { return reinterpret_cast<HANDLE>(uintptr_t(strtoull(text, nullptr, 10))); };
	Handle server(handle(__argv[1])), ready(handle(__argv[2])), stop(handle(__argv[3]));

	// Beside this program, never from the search path. Without System32 the library loads, but cannot find
	// the user's folders and reports error 110.
	HMODULE library = LoadLibraryExW(L"openvr_api.dll", nullptr,
	                                 LOAD_LIBRARY_SEARCH_APPLICATION_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
	if (!library) {
		log_line("openvr_api.dll is missing, error %lu\n", GetLastError());
		return 1;
	}
	auto init = reinterpret_cast<uint32_t (*)(vr::EVRInitError *, vr::EVRApplicationType, const char *)>(
	    GetProcAddress(library, "VR_InitInternal2"));
	auto get = reinterpret_cast<void *(*)(const char *, vr::EVRInitError *)>(
	    GetProcAddress(library, "VR_GetGenericInterface"));
	auto shutdown = reinterpret_cast<void (*)()>(GetProcAddress(library, "VR_ShutdownInternal"));
	if (!init || !get || !shutdown)
		return 1;

	HANDLE leave[] = {server.get(), stop.get()};
	// Without the guard there is no boundary, so it keeps trying as long as SteamVR runs.
	vr::EVRInitError error = vr::VRInitError_None, logged = vr::VRInitError_None;
	for (int attempt = 1;; attempt++) {
		init(&error, vr::VRApplication_Background, nullptr);
		if (error == vr::VRInitError_None)
			break;
		if (error != logged) {
			log_line("SteamVR refused the connection, error %d, attempt %d\n", error, attempt);
			logged = error;
		}
		if (WaitForMultipleObjects(2, leave, FALSE, attempt < 300 ? 100 : 2000) != WAIT_TIMEOUT)
			return 0;
	}

	auto *system = openvr_interface<vr::IVRSystem>(get, vr::IVRSystem_Version);
	if (!system) {
		shutdown();
		return 1;
	}
	auto *setup = openvr_interface<vr::IVRChaperoneSetup>(get, vr::IVRChaperoneSetup_Version);
	auto *overlays = openvr_interface<vr::IVROverlay>(get, vr::IVROverlay_Version);
	auto *notifications = openvr_interface<vr::IVRNotifications>(get, vr::IVRNotifications_Version);
	auto *mailbox = openvr_interface<roomsetup::Mailbox>(get, "IVRMailbox_001");
	auto *paths = openvr_interface<roomsetup::Paths>(get, "IVRPaths_001");
	auto *settings = openvr_interface<vr::IVRSettings>(get, vr::IVRSettings_Version);
	auto *chaperone = openvr_interface<vr::IVRChaperone>(get, vr::IVRChaperone_Version);
	{
		Notifier notifier(overlays, notifications);
		Guard guard(*system, setup, notifier, ready.get(),
		            std::make_unique<roomsetup::SavedFloor>(mailbox, paths), settings, chaperone);
		log_line("running\n");
		while (WaitForMultipleObjects(2, leave, FALSE, 20) == WAIT_TIMEOUT && guard.update()) {
		}
		ResetEvent(ready.get());
	}
	shutdown();
	log_line("finished\n");
	return 0;
}
