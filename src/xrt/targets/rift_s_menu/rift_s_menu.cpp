// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The OpenRift menu in the headset: status, theme, guardian and room setup, over any game.
 *
 * The driver starts one copy, monado-menu <server> <ready> <stop>, with inherited handles like the guard's. That one
 * only sleeps until the right controller's menu button is pressed. Then it starts a second copy, monado-menu --show,
 * which connects to SteamVR, shows the menu and ends when the menu closes. So a closed menu costs nothing, and one that
 * crashes or hangs is cleared away without anything else noticing.
 */
#include "rift_s_hands.hpp"
#include "rift_s_menu_panel.hpp"

#include "../../state_trackers/steamvr_drv/ovrd_battery_file.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_boundary.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_dashboard.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_early_start.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_island_sound.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_menu_share.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_vr_view.hpp"
#include "../../drivers/rift_s/rift_s_recording.h"

#include <timeapi.h>
#include <playsoundapi.h>

#include <cstdlib>
#include <deque>
#include <exception>

namespace fs = std::filesystem;
using namespace rift_s;
using namespace rift_s::menu;
using room::note;

static_assert(kGuidedNeeds == RIFT_S_RECORDING_GUIDED_BYTES + RIFT_S_RECORDING_SPARE_BYTES);
static_assert(kFreeNeeds == RIFT_S_RECORDING_FREE_BYTES + RIFT_S_RECORDING_SPARE_BYTES);

namespace {

constexpr wchar_t kCloseEvent[] = L"Local\\rifts_menu_close_1";
constexpr wchar_t kBeginEvent[] = L"Local\\rifts_menu_begin_1"; //!< The user is ready for a guided recording.
//! Exit codes of the shown menu.
constexpr int kStartRoomSetup = 10, kRecordGuided = 11, kRecordFree = 12;

fs::path
picture_folder()
{
	return system::driver_folder() / "resources" / "menu";
}

fs::path
recordings_folder()
{
	return system::data_folder() / "recordings";
}

Recordings
read_recordings()
{
	Recordings r;
	std::error_code error;
	for (const auto &folder : fs::directory_iterator(recordings_folder(), error)) {
		std::error_code none;
		if (!folder.is_directory(none))
			continue;
		r.count++;
		for (const auto &file : fs::directory_iterator(folder.path(), none)) {
			const auto size = file.file_size(none);
			r.bytes += none ? 0 : int64_t(size);
		}
	}
	const auto space = fs::space(system::data_folder(), error);
	r.free_bytes = error ? 0 : int64_t(space.available);
	return r;
}

Tracking
read_tracking()
{
	std::ifstream in(system::data_folder() / "rift-s-tracking-status.txt");
	return tracking_from(in, std::time(nullptr));
}

//! Only the two files that the driver writes, and the folders if nothing else is in them.
bool
delete_recordings()
{
	std::vector<fs::path> folders;
	std::error_code error;
	for (const auto &folder : fs::directory_iterator(recordings_folder(), error))
		if (folder.is_directory(error) && !folder.is_symlink(error))
			folders.push_back(folder.path());
	bool ok = true;
	for (const auto &folder : folders) {
		for (const char *name : {"head-tracking.bin", "light-points.bin"}) {
			std::error_code failed;
			fs::remove(folder / name, failed);
			ok = ok && !failed;
		}
		std::error_code failed;
		fs::remove(folder, failed);
		ok = ok && !failed;
		note("deleted the recording %s: %s", folder.filename().string().c_str(), failed ? failed.message().c_str() : "ok");
	}
	return ok;
}


/*
 * The menu while it is open
 */

//! The boundary's settings, which SteamVR follows while it runs.
class GuardianSettings
{
	vr::IVRSettings *settings;
	const char *const kSection = vr::k_pch_CollisionBounds_Section;

public:
	explicit GuardianSettings(vr::IVRSettings *s) : settings(s) {}

	Guardian
	read() const
	{
		Guardian g;
		if (!settings)
			return g;
		auto number = [&](const char *key, int otherwise) {
			vr::EVRSettingsError error = vr::VRSettingsError_None;
			const int value = settings->GetInt32(kSection, key, &error);
			return error == vr::VRSettingsError_None ? std::clamp(value, 0, 255) : otherwise;
		};
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		const float distance = settings->GetFloat(kSection, vr::k_pch_CollisionBounds_FadeDistance_Float, &error);
		if (error == vr::VRSettingsError_None && distance > 0 && distance < 10)
			g.distance_cm = int(std::lround(distance * 100));
		g.strength = int(std::lround(number(vr::k_pch_CollisionBounds_ColorGammaA_Int32, 255) / 2.55));
		g.colour = {number(vr::k_pch_CollisionBounds_ColorGammaR_Int32, 0),
		            number(vr::k_pch_CollisionBounds_ColorGammaG_Int32, 255),
		            number(vr::k_pch_CollisionBounds_ColorGammaB_Int32, 255)};
		error = vr::VRSettingsError_None;
		const bool line = settings->GetBool(kSection, vr::k_pch_CollisionBounds_GroundPerimeterOn_Bool, &error);
		g.floor_line = error == vr::VRSettingsError_None && line;
		// The driver may be hiding the boundary for a moment.
		if (const int kept = RiftSBoundary<vr::IVRSettings>::kept(*settings); kept >= 0) {
			if (g.strength == 0)
				g.strength = int(std::lround((kept & 255) / 2.55));
			g.floor_line = kept >= 256;
		}
		return g;
	}

	//! Writes only what differs, so nothing else of the user's settings changes.
	bool
	write(const Guardian &before, const Guardian &g)
	{
		if (!settings)
			return false;
		vr::EVRSettingsError error = vr::VRSettingsError_None;
		auto ok = [&] { return error == vr::VRSettingsError_None; };
		auto number = [&](const char *key, int from, int to) {
			if (ok() && from != to)
				settings->SetInt32(kSection, key, to, &error);
		};
		if (before.distance_cm != g.distance_cm)
			settings->SetFloat(kSection, vr::k_pch_CollisionBounds_FadeDistance_Float, float(g.distance_cm) / 100, &error);
		number(vr::k_pch_CollisionBounds_ColorGammaR_Int32, before.colour.r, g.colour.r);
		number(vr::k_pch_CollisionBounds_ColorGammaG_Int32, before.colour.g, g.colour.g);
		number(vr::k_pch_CollisionBounds_ColorGammaB_Int32, before.colour.b, g.colour.b);
		std::optional<int32_t> strength;
		std::optional<bool> line;
		if (before.strength != g.strength)
			strength = int32_t(std::lround(g.strength * 2.55));
		if (before.floor_line != g.floor_line)
			line = g.floor_line;
		if (ok() && (strength || line))
			error = RiftSBoundary<vr::IVRSettings>::choose(*settings, strength, line);
		if (!ok())
			note("guardian: not saved, error %d", int(error));
		return ok();
	}
};

template <typename T>
T *
ask(room::Api &api, const char *version)
{
	vr::EVRInitError error = vr::VRInitError_None;
	auto *result = static_cast<T *>(api.get(version, &error));
	if (!result)
		note("SteamVR offers no %s, error %d", version, int(error));
	return result;
}

class Menu
{
	static constexpr double kMetres = 1.2, kAhead = 1.3, kFloorMetres = 12;

	room::Api &api;
	RiftSMenuShare &share;
	vr::IVRChaperone *chaperone;
	vr::IVRApplications *applications;
	GuardianSettings settings;
	const TuneFiles tune{system::data_folder()};
	room::Graphics graphics;
	room::Hands hands;
	Panel panel{picture_folder()};
	room::Picture board, floor;
	room::PointerView pointer;
	room::Follower follower;

	Model model, drawn;
	int hover = -1, drawn_hover = -1;
	bool anything_drawn = false;
	int64_t next_look_ns = 0, next_map_ns = 0, next_tune_ns = 0;
	std::deque<Frames> counts;
	int exit_code = 0;
	uint32_t steamvr_pointer = vr::k_unTrackedDeviceIndexInvalid; //!< The controller that SteamVR points at us with.
	bool steamvr_points = false; //!< It did at least once.

	//! SteamVR takes the input from the game while its own pointer is on. What it says about that goes into the log.
	void
	listen()
	{
		for (const auto &event : hands.events)
			if (event.eventType == vr::VREvent_InputFocusChanged)
				note("input focus: process %u, before %u", event.data.process.pid, event.data.process.oldPid);
			else if (event.eventType == vr::VREvent_DashboardActivated)
				note("SteamVR's dashboard opened");
		vr::VREvent_t event{};
		while (board.next_event(event)) {
			uint32_t now = steamvr_pointer;
			if (event.eventType == vr::VREvent_MouseMove || event.eventType == vr::VREvent_FocusEnter)
				now = event.trackedDeviceIndex;
			else if (event.eventType == vr::VREvent_FocusLeave)
				now = vr::k_unTrackedDeviceIndexInvalid;
			else
				continue;
			if (!steamvr_points || now != steamvr_pointer)
				note("SteamVR's pointer: event %u, device %d", event.eventType, int(now));
			steamvr_points = true;
			steamvr_pointer = now;
		}
	}

	bool
	worn()
	{
		const auto level = api.system->GetTrackedDeviceActivityLevel(vr::k_unTrackedDeviceIndex_Hmd);
		return level == vr::k_EDeviceActivityLevel_UserInteraction ||
		       level == vr::k_EDeviceActivityLevel_UserInteraction_Timeout;
	}

	//! What was tracked, in SteamVR's play area.
	room::Frame
	standing(const room::Frame &raw)
	{
		const auto zero = room::frame(api.system->GetRawZeroPoseToStandingAbsoluteTrackingPose());
		return zero * raw;
	}
	//! The other way round, for a place on the floor of the play area.
	room::Frame
	floor_of_play_area()
	{
		const auto zero = room::frame(api.system->GetRawZeroPoseToStandingAbsoluteTrackingPose());
		const room::Vec at = zero.in({0, 0, 0});
		// Upright, so only the turn around the vertical axis is left.
		const room::Vec ahead = zero.turn_in({0, 0, 1});
		return room::lying(std::atan2(ahead[0], ahead[2]), {at[0], at[2]}, at[1] + 0.01);
	}

	Boundary
	read_boundary()
	{
		Boundary b;
		uint32_t count = 0;
		api.chaperone->GetLiveCollisionBoundsInfo(nullptr, &count);
		std::vector<vr::HmdQuad_t> walls(std::min(count, 4096u));
		count = uint32_t(walls.size());
		if (!walls.empty() && api.chaperone->GetLiveCollisionBoundsInfo(walls.data(), &count))
			for (uint32_t i = 0; i < std::min(count, uint32_t(walls.size())); i++)
				b.outline.push_back({walls[i].vCorners[0].v[0], walls[i].vCorners[0].v[2]});
		float width = 0, depth = 0;
		if (chaperone && chaperone->GetPlayAreaSize(&width, &depth)) {
			b.width = width;
			b.depth = depth;
		}
		b.room_known = api.system->GetUint64TrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd,
		                                                          vr::Prop_CurrentUniverseId_Uint64) == 2;
		const int state = chaperone ? int(chaperone->GetCalibrationState()) : 0;
		b.in_use = state >= vr::ChaperoneCalibrationState_OK && state < vr::ChaperoneCalibrationState_Error;
		return b;
	}

	Line
	controller(int hand)
	{
		const uint32_t device = hands.device[hand];
		const bool on = device < vr::k_unMaxTrackedDeviceCount && api.system->IsTrackedDeviceConnected(device);
		const auto level = rift_s_battery_read(hand == 0);
		return controller_line(on, hands.valid[hand], level.percent, rift_s_battery_text(level, std::time(nullptr)));
	}

	//! The moving island is a program like a game to SteamVR, but not to the user.
	static bool
	is_island(uint32_t id)
	{
		wchar_t path[1024] = L"";
		DWORD length = 1024;
		if (const HANDLE process = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, id)) {
			if (!QueryFullProcessImageNameW(process, 0, path, &length))
				path[0] = 0;
			CloseHandle(process);
		}
		return std::wstring(path).ends_with(L"\\OpenRift-Island.exe");
	}

	void
	look_at_game()
	{
		vr::Compositor_CumulativeStats stats = {};
		if (api.compositor)
			api.compositor->GetCumulativeStats(&stats, sizeof(stats));
		const uint32_t process = applications ? applications->GetCurrentSceneProcessId() : 0;
		counts.push_back({process == stats.m_nPid ? process : 0, stats.m_nNumFramePresents,
		                  stats.m_nNumReprojectedFrames + stats.m_nNumDroppedFrames});
		if (counts.size() > 6)
			counts.pop_front();
		const float hz = api.system->GetFloatTrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd,
		                                                           vr::Prop_DisplayFrequency_Float);
		model.picture = picture_line(int(std::lround(hz)), counts.front(), counts.back());

		if (process == 0 || is_island(process)) {
			model.game = {"None is running", Mood::Unknown};
			return;
		}
		char key[vr::k_unMaxApplicationKeyLength] = "", name[256] = "";
		vr::EVRApplicationError error = applications->GetApplicationKeyByProcessId(process, key, sizeof(key));
		if (error == vr::VRApplicationError_None)
			applications->GetApplicationPropertyString(key, vr::VRApplicationProperty_Name_String, name, sizeof(name), &error);
		model.game = {name[0] ? name : "Running", Mood::Good};
	}

	void
	look()
	{
		const std::time_t now = std::time(nullptr);
		char clock[16] = "";
		if (const std::tm *t = std::localtime(&now))
			std::strftime(clock, sizeof(clock), "%H:%M", t);
		model.clock = clock;
		model.headset = headset_line(hands.head_valid);
		model.room = room_line(room::world_status().state);
		model.left = controller(0);
		model.right = controller(1);
		look_at_game();
		const auto choice = rift_s_theme_read();
		model.theme = choice ? choice->theme : RiftSTheme::Island;
		model.force_vr_view = rift_s_vr_view_forced();
		model.island_volume = rift_s_island_volume();
		model.close_dashboard = rift_s_closes_dashboard();
		model.early_start = rift_s_starts_early();
		model.guardian = settings.read();
		model.boundary = read_boundary();
		if (model.page == Page::Record)
			model.recordings = read_recordings();
		if (model.page == Page::Tracking)
			model.tracking = read_tracking();
		show_floor();
	}

	void
	look_at_map()
	{
		auto marker = [&](const room::Frame &raw, bool seen) {
			if (!seen)
				return Marker{};
			const auto f = standing(raw);
			const auto yaw = room::yaw_of(f);
			// Rounded, so that a still head does not cause new pictures.
			auto rounded = [](double v, double step) { return std::round(v / step) * step; };
			return Marker{{rounded(f.at[0], 0.02), rounded(f.at[2], 0.02)}, rounded(yaw.value_or(model.head.yaw), 0.05), true};
		};
		const bool visible = model.page == Page::Guardian;
		model.head = marker(hands.head, visible && hands.head_valid);
		for (int hand = 0; hand < 2; hand++)
			model.hands[hand] = marker(hands.pose[hand], visible && hands.valid[hand]);
	}

	//! The boundary on the real floor, in the chosen colour, whether SteamVR shows its walls or not.
	void
	show_floor()
	{
		const bool on = model.preview && model.boundary.drawable() && model.boundary.reach() < kFloorMetres / 2;
		if (on) {
			static Boundary painted;
			static Guardian look;
			static bool ever = false;
			if (!ever || !(painted == model.boundary) || !(look == model.guardian)) {
				constexpr int size = 2048;
				floor.paint(panel.floor_line(model.boundary, model.guardian, size, kFloorMetres), size, size);
				painted = model.boundary;
				look = model.guardian;
				ever = true;
			}
			floor.place(floor_of_play_area());
		}
		floor.show(on);
	}

	void
	set_preview(bool on)
	{
		if (model.preview == on)
			return;
		model.preview = on;
		if (chaperone)
			chaperone->ForceBoundsVisible(on);
		show_floor();
	}

	void
	change_guardian(const Guardian &wanted)
	{
		if (!settings.write(model.guardian, wanted))
			model.problem = "SteamVR did not save that.";
		model.guardian = settings.read();
		show_floor();
	}

	void
	apply_tuning()
	{
		if (!model.tuning.can_apply())
			return;
		if (!tune.apply(model.tuning)) {
			model.problem = "That could not be saved.";
			return;
		}
		note("tuning %lld, %s", (long long)model.tuning.apply, model.tuning.text().c_str());
	}

	void
	look_at_tuning()
	{
		const auto before = model.tuning.state();
		tune.look(model.tuning);
		if (model.tuning.state() != before)
			note("tuning %lld: %s", (long long)model.tuning.apply, model.tuning.words().first.c_str());
	}

	//! Returns false when the menu is done.
	bool
	press(const Zone &zone)
	{
		note("pressed %d, %d", int(zone.action), zone.value);
		model.problem.clear();
		const bool confirmed = model.confirm_delete;
		model.confirm_delete = false;
		Guardian g = model.guardian;
		Tuning &t = model.tuning; // Only Apply gives it to the driver.
		if (zone.action >= Action::TuneLess && zone.action <= Action::TuneNormal && size_t(zone.value) >= t.list.size())
			return true;
		switch (zone.action) {
		case Action::None: break;
		case Action::Close: return false;
		case Action::Open:
			model.page = Page(zone.value);
			if (model.page != Page::Guardian)
				set_preview(false);
			if (model.page == Page::Record)
				model.recordings = read_recordings();
			if (model.page == Page::Tracking)
				model.tracking = read_tracking();
			if (model.page == Page::Tune || model.page == Page::Advanced)
				model.tuning = tune.read();
			break;
		case Action::TuneLess:
		case Action::TuneMore: {
			const Tunable &one = t.list[size_t(zone.value)];
			t.set(one, one.stepped(t.value(one), zone.action == Action::TuneMore ? 1 : -1));
			break;
		}
		case Action::TuneNormal: t.set(t.list[size_t(zone.value)], t.list[size_t(zone.value)].normal); break;
		case Action::TuneSet: t.active = zone.value; break;
		case Action::TuneAllNormal: t.sets[size_t(t.active)].clear(); break;
		case Action::TunePage: t.page = zone.value; break;
		case Action::TuneApply: apply_tuning(); break;
		case Action::TuneDrop: t.drop(); break;
		case Action::Theme:
			if (rift_s_theme_write(RiftSTheme(zone.value)))
				model.theme = RiftSTheme(zone.value);
			else
				model.problem = "The theme could not be saved.";
			break;
		case Action::Distance:
			g.distance_cm = stepped_distance(g.distance_cm, zone.value);
			change_guardian(g);
			break;
		case Action::Strength:
			g.strength = stepped_strength(g.strength, zone.value);
			change_guardian(g);
			break;
		case Action::Colour:
			g.colour = kColours[size_t(zone.value)];
			change_guardian(g);
			break;
		case Action::FloorLine:
			g.floor_line = !g.floor_line;
			change_guardian(g);
			break;
		case Action::Preview: set_preview(!model.preview); break;
		case Action::ForceVrView:
			if (!rift_s_vr_view_force(!model.force_vr_view))
				model.problem = "That could not be saved.";
			model.force_vr_view = rift_s_vr_view_forced();
			break;
		case Action::CloseDashboard:
			if (!rift_s_close_dashboard(!model.close_dashboard))
				model.problem = "That could not be saved.";
			model.close_dashboard = rift_s_closes_dashboard();
			break;
		case Action::EarlyStart:
			if (!rift_s_start_early(!model.early_start))
				model.problem = "That could not be saved.";
			model.early_start = rift_s_starts_early();
			break;
		case Action::IslandVolume:
			if (!rift_s_set_island_volume(stepped_volume(model.island_volume, zone.value)))
				model.problem = "That could not be saved.";
			model.island_volume = rift_s_island_volume();
			break;
		case Action::StartRoomSetup: exit_code = kStartRoomSetup; return false;
		case Action::RecordGuided: exit_code = kRecordGuided; return false;
		case Action::RecordFree: exit_code = kRecordFree; return false;
		case Action::DeleteRecordings:
			if (!confirmed) {
				model.confirm_delete = true;
				break;
			}
			if (!delete_recordings())
				model.problem = "Some could not be deleted.";
			model.recordings = read_recordings();
			break;
		}
		return true;
	}

	//! Where the pointer meets the menu, in the picture's pixels, and how far away that is.
	std::optional<room::Hit>
	meet(const room::Ray &ray) const
	{
		auto hit = room::meet(ray, follower.place);
		if (!hit)
			return std::nullopt;
		hit->x = (hit->x / kMetres + 0.5) * Panel::kWidth;
		hit->y = Panel::kHeight / 2.0 - hit->y / kMetres * Panel::kWidth;
		if (hit->x < 0 || hit->x >= Panel::kWidth || hit->y < 0 || hit->y >= Panel::kHeight)
			return std::nullopt;
		return hit;
	}

public:
	Menu(room::Api &a, RiftSMenuShare &s)
	    : api(a), share(s), chaperone(ask<vr::IVRChaperone>(a, vr::IVRChaperone_Version)),
	      applications(ask<vr::IVRApplications>(a, vr::IVRApplications_Version)),
	      settings(ask<vr::IVRSettings>(a, vr::IVRSettings_Version)), graphics(a.system), hands(a),
	      board(a.overlay, graphics, "board", 104), floor(a.overlay, graphics, "floor", 103), pointer(a.overlay, graphics)
	{
		board.size(kMetres);
		board.take_pointer(Panel::kWidth, Panel::kHeight);
		floor.size(kFloorMetres);
		if (tune.comes_back()) {
			model.page = Page::Tune;
			model.tuning = tune.read();
		}
	}
	~Menu()
	{
		if (model.preview && chaperone)
			chaperone->ForceBoundsVisible(false);
	}

	int
	run(HANDLE close)
	{
		const int64_t started = os_monotonic_get_ns();
		int64_t last = started;
		double off_head = 0;
		int64_t last_seen = started, last_paint = 0;
		bool was_worn = false, seen = false, ever_seen = false;
		const char *why = "the button or SteamVR's end";
		while (WaitForSingleObject(close, 8) == WAIT_TIMEOUT) {
			const int64_t now = os_monotonic_get_ns();
			const double seconds = std::min(double(now - last) / 1e9, 0.1);
			last = now;
			if (!hands.update()) {
				why = "SteamVR quits";
				break;
			}
			listen();
			// Only a menu that can be seen may keep the buttons from the game.
			const bool visible = board.seen();
			if (visible != seen)
				note("%s: head tracked %d, controllers tracked %d %d", visible ? "seen" : "not seen any more",
				     hands.head_valid, hands.valid[0], hands.valid[1]);
			seen = visible;
			share.set_open(visible);
			if (visible)
				last_seen = now;
			ever_seen = ever_seen || visible;
			// SteamVR may still keep the input from the game, so do not hold on to a menu that is gone.
			if (now - last_seen > (ever_seen ? 2000000000 : 5000000000)) {
				note("could not be shown: head tracked %d, overlay error %d", hands.head_valid, board.error());
				why = "it could not be shown";
				break;
			}
			// Two menus at once would fight over the pointer. SteamVR's own goes first.
			if (api.overlay->IsDashboardVisible()) {
				why = "SteamVR's dashboard is open";
				break;
			}
			was_worn = was_worn || worn();
			off_head = worn() ? 0 : off_head + seconds;
			if (was_worn && off_head > 5) {
				why = "the headset was taken off";
				break;
			}
			if (now >= next_look_ns) {
				next_look_ns = now + 1000000000;
				look();
			}
			if (model.page == Page::Tune && now >= next_tune_ns) {
				next_tune_ns = now + 250000000;
				look_at_tuning();
			}
			if (now >= next_map_ns) {
				next_map_ns = now + 66000000;
				look_at_map();
			}

			hover = -1;
			const auto ray = hands.ray();
			const auto met = ray && anything_drawn ? meet(*ray) : std::nullopt;
			if (ray) {
				if (met)
					hover = panel.zone_at(met->x, met->y);
				pointer.show(hands.device[hands.active], hands.pose[hands.active], *ray, hands.head.at,
				             met ? met->distance : 1.0, met.has_value(), false,
				             steamvr_pointer != hands.device[hands.active]);
			} else {
				pointer.hide();
			}
			if (hands.pressed && hover < 0)
				note("trigger %d beside the buttons, on the menu %d", hands.active, met.has_value());
			if (hands.pressed && hover >= 0) {
				api.system->TriggerHapticPulse(hands.device[hands.active], 0, 2000);
				const Zone zone = panel.zones()[size_t(hover)];
				if (!press(zone)) {
					why = "a button of the menu";
					break;
				}
				next_map_ns = 0;
			}

			// A picture that SteamVR refused is offered again.
			const bool again = anything_drawn && !board.painted() && now - last_paint > 250000000;
			if (!anything_drawn || again || !(model == drawn) || hover != drawn_hover) {
				last_paint = now;
				panel.draw(model, hover);
				board.paint(panel.rgba(), Panel::kWidth, Panel::kHeight);
				if (!anything_drawn)
					note("open after %.0f ms, overlay error %d", (os_monotonic_get_ns() - started) / 1e6, board.error());
				drawn = model;
				drawn_hover = hover;
				anything_drawn = true;
			}
			if (hands.head_valid && follower.update(hands.head, seconds, kAhead, 0.1)) {
				board.place(follower.place);
				board.show(true);
			}
		}
		share.set_open(false);
		// The next menu starts there again, so that comparing takes few presses.
		if (model.page == Page::Tune || tune.comes_back())
			tune.remember(model.tuning, model.page == Page::Tune);
		note("closed after %.1f s: %s", (os_monotonic_get_ns() - started) / 1e9, why);
		return exit_code;
	}
};

int
show_menu()
{
	const HANDLE close = OpenEventW(SYNCHRONIZE, FALSE, kCloseEvent);
	if (!close)
		return 1; // Started by hand.
	RiftSMenuShare share;
	room::Api api;
	if (!api.open()) {
		note("SteamVR did not accept the connection");
		return 1;
	}
	timeBeginPeriod(1);
	int result = 1;
	try {
		result = Menu(api, share).run(close);
	} catch (const std::exception &problem) {
		note("stopped: %s", problem.what());
	}
	share.set_open(false);
	timeEndPeriod(1);
	return result;
}


/*
 * A recording of the cameras. The driver writes it, this program tells it when and shows what to do.
 */

//! A tone as a sound file in memory, for the speakers of the headset or whatever SteamVR has chosen.
std::vector<uint8_t>
tones(int count, double hz, double seconds)
{
	constexpr int rate = 44100;
	const int tone = int(rate * seconds), gap = rate / 8, samples = count * (tone + gap);
	std::vector<uint8_t> wav(44 + size_t(samples) * 2);
	auto put = [&](size_t at, uint32_t value, int bytes) {
		for (int i = 0; i < bytes; i++)
			wav[at + size_t(i)] = uint8_t(value >> (8 * i));
	};
	memcpy(&wav[0], "RIFF", 4);
	put(4, uint32_t(wav.size() - 8), 4);
	memcpy(&wav[8], "WAVEfmt ", 8);
	put(16, 16, 4);
	put(20, 1, 2);
	put(22, 1, 2);
	put(24, rate, 4);
	put(28, rate * 2, 4);
	put(32, 2, 2);
	put(34, 16, 2);
	memcpy(&wav[36], "data", 4);
	put(40, uint32_t(samples) * 2, 4);
	for (int i = 0; i < samples; i++) {
		const int at = i % (tone + gap);
		// Soft at both ends, so it doesn't click.
		const double edge = std::clamp(std::min(at, tone - at) / (0.01 * rate), 0.0, 1.0);
		const double value = at < tone ? 0.7 * edge * std::sin(2 * 3.14159265358979 * hz * at / rate) : 0;
		put(44 + size_t(i) * 2, uint32_t(uint16_t(int16_t(value * 32000))), 2);
	}
	return wav;
}

class Beeper
{
	const std::vector<uint8_t> step = tones(1, 880, 0.35), end = tones(3, 1175, 0.22), wrong = tones(2, 300, 0.3),
	                           tick = tones(1, 660, 0.08);

	static void
	play(const std::vector<uint8_t> &wav)
	{
		PlaySoundW(reinterpret_cast<LPCWSTR>(wav.data()), nullptr, SND_MEMORY | SND_ASYNC | SND_NODEFAULT);
	}

public:
	~Beeper()
	{
		PlaySoundW(nullptr, nullptr, 0); // The sounds must outlive their playing.
	}
	void
	at_step() const
	{
		play(step);
	}
	void
	at_end() const
	{
		play(end);
	}
	void
	at_problem() const
	{
		play(wrong);
	}
	void
	at_countdown() const
	{
		play(tick);
	}
};

//! Then nobody will start it any more.
constexpr int kReadySeconds = 300;

int
record(bool guided)
{
	const HANDLE stop = OpenEventW(SYNCHRONIZE, FALSE, kCloseEvent);
	rift_s_recording_share *share = rift_s_recording_share_open(nullptr);
	room::Api api;
	if (!stop || !share || !api.open()) {
		note("a recording could not begin");
		return 1;
	}
	const Beeper beeper;
	room::Graphics graphics(api.system);
	const Panel panel(picture_folder());
	room::Picture sign(api.overlay, graphics, "sign", 105);
	sign.size(0.6);
	room::Frame place = room::frame(vr::HmdMatrix34_t{{{1, 0, 0, 0}, {0, 1, 0, -0.32f}, {0, 0, 1, -1.1f}}});
	sign.place_on(vr::k_unTrackedDeviceIndex_Hmd, place);
	std::string painted;
	auto show = [&](const std::string &title, const std::string &text, const std::string &time, bool recording) {
		const std::string all = title + "|" + text + "|" + time;
		if (all != painted) {
			sign.paint(panel.sign(title, text, time, recording), Panel::kSignWidth, Panel::kSignHeight);
			painted = all;
		}
		sign.show(true);
	};
	bool steamvr_ends = false;
	//! Returns false when the button was pressed or SteamVR ends.
	auto go_on = [&](DWORD ms) {
		if (WaitForSingleObject(stop, ms) == WAIT_OBJECT_0)
			return false;
		vr::VREvent_t event{};
		while (api.system->PollNextEvent(&event, sizeof(event)))
			steamvr_ends = steamvr_ends || event.eventType == vr::VREvent_Quit;
		return !steamvr_ends;
	};
	auto seconds_since = [](int64_t start) { return double(os_monotonic_get_ns() - start) / 1e9; };
	//! Keeps the last word in view for a moment.
	auto last_word = [&](const std::string &title, const std::string &text) {
		const int64_t start = os_monotonic_get_ns();
		while (seconds_since(start) < 6 && !steamvr_ends) {
			show(title, text, "", false);
			go_on(0);
			Sleep(100);
		}
	};

	if (guided) {
		const HANDLE begin = OpenEventW(SYNCHRONIZE, FALSE, kBeginEvent);
		const int64_t asked = os_monotonic_get_ns();
		note("waits for the button");
		while (WaitForSingleObject(begin, 0) != WAIT_OBJECT_0) {
			show("Press the Oculus button to start",
			     std::string("Sit at a table with both controllers on it. The first step: ") + kSteps[0].title + ".", "", false);
			if (!begin || seconds_since(asked) > kReadySeconds || !go_on(50)) {
				note("the recording was called off");
				return 0;
			}
		}
	}
	int64_t start = os_monotonic_get_ns();
	for (int left = kCountdownSeconds; left > 0; left--) {
		beeper.at_countdown();
		while (seconds_since(start) < kCountdownSeconds - left + 1) {
			show(guided ? std::string("Get ready: 1. ") + kSteps[0].title : "Recording starts soon", guided ? kSteps[0].text : "", std::to_string(left), false);
			if (!go_on(50)) {
				note("the recording was called off");
				return 0;
			}
		}
	}

	const uint32_t run = share->run + 1;
	share->step = guided ? 1 : 0;
	share->guided = guided ? 1 : 0;
	share->run = run;
	share->wanted_ms = rift_s_recording_now_ms();
	start = os_monotonic_get_ns();
	while (share->about_run != run && seconds_since(start) < 3) {
		share->wanted_ms = rift_s_recording_now_ms();
		if (!go_on(10))
			break;
	}
	if (share->about_run != run || share->state != RIFT_S_RECORDING_ON) {
		const bool full = share->about_run == run && share->state == RIFT_S_RECORDING_DISK_FULL;
		share->wanted_ms = 0;
		note("the driver did not record: answered %d, state %u", share->about_run == run, share->state);
		beeper.at_problem();
		last_word("Not recorded", full ? "It needs " + gigabytes(guided ? kGuidedNeeds : kFreeNeeds) + " free on the disk. There is " +
		                                      gigabytes(int64_t(share->free_megabytes) << 20) + "."
		                               : "The cameras aren't running, or the file could not be written.");
		return 1;
	}

	note("recording %s", guided ? "with steps" : "freely");
	beeper.at_step();
	start = os_monotonic_get_ns();
	const int length = guided ? kGuidedSeconds : kFreeSeconds;
	int step = 0;
	const char *why = "it was complete";
	uint32_t seen = 0;
	int64_t seen_at = start;
	bool stalled = false;
	while (true) {
		share->wanted_ms = rift_s_recording_now_ms();
		const double past = seconds_since(start);
		if (past >= length)
			break;
		if (share->state != RIFT_S_RECORDING_ON) {
			why = "the driver ended it";
			break;
		}
		if (share->pictures != seen) {
			seen = share->pictures;
			seen_at = os_monotonic_get_ns();
		} else if (seconds_since(seen_at) > 5) {
			why = "no more pictures came";
			stalled = true;
			break;
		}
		if (guided) {
			const Moment now = moment(past);
			// The pictures while the user gets ready belong to no step.
			share->step = now.counts ? uint32_t(now.step + 1) : 0;
			if (now.step != step) {
				step = now.step;
				beeper.at_step();
				note("step %d: %u pictures, %u left out", step + 1, share->pictures, share->lost_pictures);
			}
			show((now.counts ? "" : "Next: ") + std::to_string(step + 1) + ". " + kSteps[size_t(step)].title,
			     kSteps[size_t(step)].text, std::to_string(now.left), true);
		} else {
			const int left = length - int(past);
			char time[16];
			snprintf(time, sizeof(time), "%d:%02d", left / 60, left % 60);
			show("Recording", "", time, true);
		}
		if (!go_on(50)) {
			why = steamvr_ends ? "SteamVR ends" : "the button was pressed";
			break;
		}
	}
	const uint32_t pictures = share->pictures, lost = share->lost_pictures, megabytes = share->megabytes;
	const bool failed = stalled || share->state != RIFT_S_RECORDING_ON;
	share->wanted_ms = 0;
	note("recorded for %.1f s until %s: %u pictures, %u left out, %u MB", seconds_since(start), why, pictures, lost,
	     megabytes);
	if (failed)
		beeper.at_problem();
	else
		beeper.at_end();
	last_word(failed ? "The recording ended early" : "Recording saved",
	          gigabytes(int64_t(megabytes) * 1000000) + " on this PC" +
	              (lost ? ", " + std::to_string(lost) + " of " + std::to_string(pictures + lost) + " pictures left out." : "."));
	return 0;
}


/*
 * The menu while it is closed
 */

std::wstring
quoted(const fs::path &path)
{
	return L"\"" + path.wstring() + L"\"";
}

HANDLE
start(const fs::path &program, const wchar_t *argument, DWORD flags, WORD window, HANDLE job)
{
	std::wstring command = quoted(program) + L" " + argument;
	STARTUPINFOW startup = {};
	startup.cb = sizeof(startup);
	startup.dwFlags = STARTF_USESHOWWINDOW;
	startup.wShowWindow = window;
	PROCESS_INFORMATION info = {};
	if (!CreateProcessW(program.c_str(), command.data(), nullptr, nullptr, FALSE, flags | CREATE_SUSPENDED, nullptr,
	                    program.parent_path().c_str(), &startup, &info))
		return nullptr;
	if (job)
		AssignProcessToJobObject(job, info.hProcess);
	ResumeThread(info.hThread);
	CloseHandle(info.hThread);
	return info.hProcess;
}

class Waiting
{
	const HANDLE server, stop;
	const fs::path self;
	RiftSMenuShare share;
	HANDLE close = CreateEventW(nullptr, TRUE, FALSE, kCloseEvent);
	HANDLE begin = CreateEventW(nullptr, FALSE, FALSE, kBeginEvent);
	HANDLE job = CreateJobObjectW(nullptr, nullptr); //!< A shown menu never outlives this program.
	HANDLE setup = nullptr;
	//! A second press this soon is no wish to close a menu that has hardly appeared, or not yet.
	static constexpr ULONGLONG kTooSoonMs = 600, kStartingMs = 3000;

	//! Returns false when SteamVR closes.
	bool
	show()
	{
		ResetEvent(close);
		note("--- the button was pressed");
		const HANDLE menu = start(self, L"--show", 0, SW_SHOWNORMAL, job);
		if (!menu) {
			note("the menu did not start, error %lu", GetLastError());
			return true;
		}
		const ULONGLONG started = GetTickCount64();
		ULONGLONG asked_to_close = 0, last_seen = started;
		bool stay = true, was_seen = false;
		const HANDLE any[] = {menu, server, stop, share.button_event()};
		while (true) {
			const DWORD what = WaitForMultipleObjects(stay ? 4 : 1, any, FALSE, was_seen ? 250 : 30);
			if (what == WAIT_OBJECT_0)
				break;
			const ULONGLONG now = GetTickCount64();
			if (share.open()) {
				was_seen = true;
				last_seen = now;
			}
			if (what == WAIT_OBJECT_0 + 3 && now - started < (was_seen ? kTooSoonMs : kStartingMs)) {
				note("pressed again after %llu ms, too soon: ignored", now - started);
				continue;
			}
			if (what != WAIT_TIMEOUT) {
				note(what == WAIT_OBJECT_0 + 3 ? "the button was pressed again" : "SteamVR ends");
				stay = stay && what == WAIT_OBJECT_0 + 3;
				SetEvent(close);
				if (!asked_to_close)
					asked_to_close = now;
			}
			// SteamVR gives the game no input while the menu is there, so one that hangs has to go soon.
			const bool hangs = now - last_seen > (was_seen ? 4000 : 15000);
			if (hangs || (asked_to_close && now - asked_to_close > 1500)) {
				note("the menu does not answer and is ended");
				TerminateProcess(menu, 1);
				WaitForSingleObject(menu, 1000);
				break;
			}
		}
		share.set_open(false); // Also when it could not do that itself.
		DWORD code = 1;
		GetExitCodeProcess(menu, &code);
		note("the menu has ended, exit code %lu", code);
		CloseHandle(menu);
		if (stay && code == kStartRoomSetup) {
			if (setup)
				CloseHandle(setup);
			// The window on the PC stays small, so the game keeps the keyboard.
			setup = start(system::driver_folder() / "RiftS-Setup.exe", L"room", CREATE_NEW_CONSOLE,
			              SW_SHOWMINNOACTIVE, nullptr);
		}
		if (stay && (code == kRecordGuided || code == kRecordFree))
			stay = record_until_done(code == kRecordGuided);
		return stay;
	}

	//! The first press begins a guided recording, and the next one stops it. Returns false when SteamVR closes.
	bool
	record_until_done(bool guided)
	{
		ResetEvent(close);
		ResetEvent(begin);
		ResetEvent(share.button_event());
		const HANDLE recorder = start(self, guided ? L"--record guided" : L"--record free", 0, SW_SHOWNORMAL, job);
		if (!recorder) {
			note("the recording did not start, error %lu", GetLastError());
			return true;
		}
		const HANDLE any[] = {recorder, server, stop, share.button_event()};
		DWORD what = WaitForMultipleObjects(4, any, FALSE, INFINITE);
		if (guided && what == WAIT_OBJECT_0 + 3) {
			SetEvent(begin);
			what = WaitForMultipleObjects(4, any, FALSE, INFINITE);
		}
		if (what != WAIT_OBJECT_0) {
			SetEvent(close);
			// It shows its last word for some seconds. The driver stops by itself when this program is gone.
			if (WaitForSingleObject(recorder, what == WAIT_OBJECT_0 + 3 ? 9000 : 1500) != WAIT_OBJECT_0)
				TerminateProcess(recorder, 1);
		}
		CloseHandle(recorder);
		return what == WAIT_OBJECT_0 || what == WAIT_OBJECT_0 + 3;
	}

public:
	Waiting(HANDLE se, HANDLE st, fs::path own) : server(se), stop(st), self(std::move(own))
	{
		JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits = {};
		limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
		SetInformationJobObject(job, JobObjectExtendedLimitInformation, &limits, sizeof(limits));
	}
	void
	run(HANDLE ready)
	{
		if (!share.available() || !close)
			return;
		ResetEvent(share.button_event());
		// One log for each run of SteamVR. The menus that are shown add to it.
		std::error_code none;
		fs::remove(system::data_folder() / "rift-s-menu.log", none);
		const std::time_t today = std::time(nullptr);
		char date[32] = "";
		if (const std::tm *t = std::localtime(&today))
			std::strftime(date, sizeof(date), "%Y-%m-%d", t);
		note("waiting for the button, %s", date);
		SetEvent(ready);
		const HANDLE any[] = {server, stop, share.button_event()};
		while (WaitForMultipleObjects(3, any, FALSE, INFINITE) == WAIT_OBJECT_0 + 2) {
			// Room setup has the pointer and the whole view for itself.
			const bool in_setup = (setup && WaitForSingleObject(setup, 0) == WAIT_TIMEOUT) ||
			                      room::world_status().state == "setup";
			if (in_setup)
				note("--- the button was pressed during room setup: ignored");
			else if (!show())
				break;
		}
		ResetEvent(ready);
	}
};


/*
 * Pictures of the menu without SteamVR
 */

int
save_pictures(const fs::path &folder)
{
	Model m;
	m.clock = "20:15";
	m.headset = headset_line(true);
	m.room = room_line("localized");
	m.left = controller_line(true, true, 85, "85%");
	m.right = controller_line(true, true, 60, "60%");
	m.game = {"Beat Saber", Mood::Good};
	m.picture = picture_line(80, {1, 0, 0}, {1, 400, 12});
	m.boundary.outline = {{-1.5, -1.3}, {1.4, -1.35}, {1.55, 0.2}, {1.35, 1.3}, {-1.0, 1.35}, {-1.55, 0.8}};
	m.boundary.width = 2.65;
	m.boundary.depth = 2.35;
	m.boundary.room_known = m.boundary.in_use = true;
	m.head = {{0.2, 0.3}, 0.4, true};
	m.hands[0] = {{-0.15, 0.0}, 0, true};
	m.hands[1] = {{0.4, -0.1}, 0, true};
	Panel panel(picture_folder());
	auto save = [&](const char *name, int hover = -1) {
		panel.draw(m, hover);
		return panel.save(folder / name);
	};
	bool ok = save("status.png");
	m.page = Page::Tracking;
	ok = save("tracking-none.png") && ok;
	const std::string health = "updated=1000\npicture_ms=62\npicture_ms_worst=88\nleft_out_per_min=4\n"
	                           "points=88/75/31/40/9\nlight=64\nroom=found\n";
	std::istringstream first(health + "angles=factory\nmissing=-\ncorrections_per_min=-\n");
	m.tracking = tracking_from(first, 1004);
	ok = save("tracking.png") && ok;
	std::string cameras;
	for (int i = 0; i < 5; i++) {
		const std::string key = "camera." + std::to_string(i) + ".";
		cameras += key + "turn_deg=0." + std::to_string(61 - i * 9) + "\n" + key + "sure_deg=0.05\n" + key + "views=1234\n" + key +
		           "error_before_px=1.90\n" + key + "error_after_px=0.42\n";
	}
	std::istringstream later(health + cameras + "angles=learning\nmissing=down\ncorrections_per_min=14\nlight=8\n");
	m.tracking = tracking_from(later, 1004);
	ok = save("tracking-learning.png") && ok;
	std::istringstream old(health + cameras + "angles=learned\ncorrections_per_min=2\n");
	m.tracking = tracking_from(old, 1000 + 7 * 60);
	ok = save("tracking-old.png") && ok;
	m.page = Page::Theme;
	ok = save("theme.png") && ok;
	m.page = Page::Guardian;
	m.preview = true;
	ok = save("guardian.png", 5) && ok;
	m.boundary.in_use = false;
	ok = save("guardian-not-in-use.png") && ok;
	m.boundary = {};
	ok = save("guardian-not-recognized.png") && ok;
	m.boundary.room_known = true;
	m.problem = "SteamVR did not save that.";
	ok = save("guardian-none.png") && ok;
	m.problem.clear();
	m.page = Page::Room;
	ok = save("room.png") && ok;
	m.page = Page::Advanced;
	m.force_vr_view = true;
	ok = save("advanced.png") && ok;
	m.page = Page::Record;
	m.recordings = {0, 0, 312'000'000'000};
	ok = save("record.png") && ok;
	m.recordings = {2, 17'300'000'000, 12'500'000'000};
	m.confirm_delete = true;
	ok = save("record-full.png") && ok;
	m.page = Page::Tune;
	ok = save("tune-none.png") && ok;
	std::istringstream list("lost_samples_fix\t1\t0\t1\t1\t0\tUse every motion sample\nblend_time\t0.10\t0.00\t0.50\t0.02"
	                        "\t0\tTime to blend corrections in (s)\npicture_time\t0.0\t-15.0\t15.0\t0.5\t1\tPicture time (ms)\n"
	                        "forearms\t0\t0\t1\t1\t0\tHide the forearms from head tracking\nkeyframes\t7\t4\t15\t1\t1\t"
	                        "Reference pictures\ngap\t5\t1\t30\t1\t1\tPictures between them\nipd\t64.0\t58.0\t72.0\t0.5\t0\tEye "
	                        "distance (mm)\n");
	m.tuning.list = tune_list(list);
	m.tuning.sets[0] = m.tuning.asked = {{"blend_time", 0.14}, {"keyframes", 15}};
	m.tuning.apply = 3;
	m.tuning.driver = {TuneAnswer::State::Ready, 3, "", {{"blend_time", 0.14}, {"keyframes", 15}}};
	ok = save("tune.png") && ok;
	m.tuning.sets[0] = {{"blend_time", 0.14}, {"forearms", 1}, {"picture_time", -2.5}};
	ok = save("tune-waiting.png", 9) && ok;
	m.tuning.asked = m.tuning.sets[0];
	m.tuning.apply = 4;
	ok = save("tune-applying.png") && ok;
	m.tuning.driver.apply = 4;
	m.tuning.driver.state = TuneAnswer::State::Restarting;
	ok = save("tune-restarting.png") && ok;
	m.tuning.driver.state = TuneAnswer::State::Failed;
	m.tuning.driver.reason = "Head tracking did not find your room with these values, so the last good ones are back.";
	ok = save("tune-failed.png") && ok;
	panel.sign("4. " + std::string(kSteps[3].title), kSteps[3].text, "17", true, folder / "sign-step.png");
	panel.sign("Next: 8. " + std::string(kSteps[7].title), kSteps[7].text, "10", true, folder / "sign-next.png");
	panel.sign("Press the Oculus button to start", std::string("Sit at a table with both controllers on it. The first step: ") + kSteps[0].title + ".", "", false, folder / "sign-ready.png");
	panel.sign("Recording", "", "2:41", true, folder / "sign-free.png");
	m.page = Page::Status;
	m.headset = headset_line(false);
	m.room = room_line("relocalizing");
	m.left = controller_line(false, false, 40, "40% at 19:58");
	m.right = controller_line(true, false, 10, "10%");
	m.picture = picture_line(80, {1, 0, 0}, {1, 400, 190});
	ok = save("status-attention.png") && ok;
	return ok ? 0 : 1;
}

} // namespace

int WINAPI
WinMain(HINSTANCE, HINSTANCE, LPSTR, int)
{
	room::program = "menu";
	room::keep_log = true;
	const std::string command = __argc > 1 ? __argv[1] : "";
	if (command == "--show" && __argc == 2)
		return show_menu();
	if (command == "--record" && __argc == 3)
		return record(std::string(__argv[2]) == "guided");
	if (command == "--pictures" && __argc == 3)
		return save_pictures(__argv[2]);
	if (__argc != 4)
		return 1; // Started by the driver only.
	auto handle = [](const char *text) { return reinterpret_cast<HANDLE>(uintptr_t(strtoull(text, nullptr, 10))); };
	const HANDLE server = handle(__argv[1]), ready = handle(__argv[2]), stop = handle(__argv[3]);
	// The one of an earlier SteamVR may still be on its way out.
	const HANDLE turn = CreateMutexW(nullptr, FALSE, L"Local\\rifts_menu_waiting");
	const HANDLE any[] = {server, stop, turn};
	const DWORD result = turn ? WaitForMultipleObjects(3, any, FALSE, INFINITE) : WAIT_FAILED;
	if (result != WAIT_OBJECT_0 + 2 && result != WAIT_ABANDONED_0 + 2)
		return 0;
	wchar_t own[1024];
	const DWORD length = GetModuleFileNameW(nullptr, own, 1024);
	if (length && length < 1024)
		Waiting(server, stop, own).run(ready);
	return 0;
}
