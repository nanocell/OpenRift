// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Tests for what surrounds the user while no game runs.
 */
#include "catch_amalgamated.hpp"
#include "openvr.h"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_boundary.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_early_start.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_stage.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_theme_apply.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_vr_view.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_world_status.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_world_universe.hpp"

#include <fstream>
#include <map>
#include <set>
#include <sstream>

namespace fs = std::filesystem;
using Choice = std::optional<RiftSThemeChoice>;
using Due = std::optional<RiftSTheme>;

namespace {

auto quiet = [](auto...) {};

RiftSThemeState
state(const char *mark, const char *background, bool exists = true, bool offered = false)
{
	return {mark, background, exists, offered};
}

struct FakeSettings
{
	std::map<std::string, std::string> values;

	void
	GetString(const char *, const char *key, char *out, uint32_t size, vr::EVRSettingsError *error)
	{
		const auto found = values.find(key);
		*error = found == values.end() ? vr::VRSettingsError_UnsetSettingHasNoDefault : vr::VRSettingsError_None;
		snprintf(out, size, "%s", found == values.end() ? "" : found->second.c_str());
	}
	bool
	GetBool(const char *, const char *key, vr::EVRSettingsError *error)
	{
		const auto found = values.find(key);
		*error = found == values.end() ? vr::VRSettingsError_UnsetSettingHasNoDefault : vr::VRSettingsError_None;
		return found != values.end() && found->second == "true";
	}
	void
	SetString(const char *, const char *key, const char *value, vr::EVRSettingsError *)
	{
		values[key] = value;
	}
	void
	SetBool(const char *, const char *key, bool value, vr::EVRSettingsError *)
	{
		values[key] = value ? "true" : "false";
	}
	void
	SetFloat(const char *, const char *key, float value, vr::EVRSettingsError *)
	{
		values[key] = std::to_string(value);
	}
};

struct FakeCompositor
{
	int sets = 0, clears = 0;
	vr::EVRCompositorError error = vr::VRCompositorError_None;
	std::string path;

	vr::EVRCompositorError
	SetStageOverride_Async(const char *p, const vr::HmdMatrix34_t *, const vr::Compositor_StageRenderSettings *, uint32_t)
	{
		sets++;
		path = p;
		return error;
	}
	void
	ClearStageOverride()
	{
		clears++;
	}
};

struct FakeApplications
{
	vr::EVRSceneApplicationState state = vr::EVRSceneApplicationState_None;
	vr::EVRSceneApplicationState
	GetSceneApplicationState()
	{
		return state;
	}
};

} // namespace

TEST_CASE("The island is the default and leaves the user's own choices alone")
{
	CHECK(rift_s_theme_due({}, state("", "")) == Due(RiftSTheme::Island));
	// Up to version 11 the grid was the only one.
	CHECK(rift_s_theme_due({}, state("", "C:/d/resources/backgrounds/horizon.png", true, true)) == Due(RiftSTheme::Island));
	CHECK(rift_s_theme_due({}, state("", "D:/holiday.png")) == Due());
	CHECK(rift_s_theme_due({}, state("", "", false, true)) == Due());  // Removed in SteamVR.
	CHECK(rift_s_theme_due({}, state("island 0", "", false, true)) == Due());
	CHECK(rift_s_theme_due({}, state("island 0", "C:/d/resources/backgrounds/island.png")) == Due());
}

TEST_CASE("A choice is carried out once")
{
	const Choice grid = RiftSThemeChoice{RiftSTheme::Grid, 5};
	CHECK(rift_s_theme_due(grid, state("island 0", "D:/holiday.png")) == Due(RiftSTheme::Grid));
	CHECK(rift_s_theme_due(grid, state("grid 5", "D:/holiday.png")) == Due());
	CHECK(rift_s_theme_due(grid, state("grid 4", "D:/holiday.png")) == Due(RiftSTheme::Grid)); // Chosen again.
}

TEST_CASE("A moved driver folder gets its picture back")
{
	CHECK(rift_s_theme_due({}, state("island 0", "C:/old/resources/backgrounds/island.png", false)) ==
	      Due(RiftSTheme::Island));
	const Choice grid = RiftSThemeChoice{RiftSTheme::Grid, 5};
	CHECK(rift_s_theme_due(grid, state("grid 5", "C:/old/resources/backgrounds/horizon.png", false)) ==
	      Due(RiftSTheme::Grid));
}

TEST_CASE("SteamVR's settings follow the choice")
{
	// Files stay in a folder of the test's own.
	const fs::path folder = fs::temp_directory_path() / "rifts-theme-test";
	fs::remove_all(folder);
	fs::create_directories(folder / "resources" / "backgrounds");
	for (const char *name : {"island.png", "horizon.png"})
		std::ofstream(folder / "resources" / "backgrounds" / name) << "x";
#ifdef _WIN32
	_putenv_s("LOCALAPPDATA", folder.string().c_str());
#else
	setenv("XDG_CONFIG_HOME", folder.string().c_str(), 1);
#endif
	REQUIRE(fs::path(rift_s_theme_path()).parent_path().parent_path() == folder);
	REQUIRE_FALSE(rift_s_theme_read());

	FakeSettings settings;
	settings.values["enableHomeApp"] = "true";
	auto apply = [&] { return rift_s_theme_apply(settings, folder / "resources", quiet); };
	auto picture = [&] { return fs::u8path(settings.values["background"]).filename(); };
	apply();
	CHECK(picture() == "island.png");
	CHECK(settings.values["enableHomeApp"] == "false");
	settings.values["enableHomeApp"] = "true";
	apply();
	CHECK(settings.values["enableHomeApp"] == "true"); // Switched on again in SteamVR.

	REQUIRE(rift_s_theme_write(RiftSTheme::Grid));
	apply();
	CHECK(picture() == "horizon.png");
	CHECK(settings.values["enableHomeApp"] == "false");

	settings.values["enableHomeApp"] = "true"; // Switched on in SteamVR.
	settings.values["background"] = "D:/holiday.png";
	apply();
	CHECK(settings.values["enableHomeApp"] == "true");
	CHECK(picture() == "holiday.png");

	REQUIRE(rift_s_theme_write(RiftSTheme::Grid)); // The same again, within the same second.
	apply();
	CHECK(picture() == "horizon.png");
	CHECK(settings.values["enableHomeApp"] == "false");

	REQUIRE(rift_s_theme_write(RiftSTheme::Home));
	apply();
	CHECK(settings.values["enableHomeApp"] == "true");
	CHECK(rift_s_theme_read()->theme == RiftSTheme::Home);

	settings.values["background"] = "D:/caf\xe9.png"; // Not UTF-8. A picture of the user's own all the same.
	CHECK(apply());
	CHECK(settings.values["background"] == "D:/caf\xe9.png");

	REQUIRE(rift_s_theme_write(RiftSTheme::Island));
	fs::remove(folder / "resources" / "backgrounds" / "island.png");
	CHECK_FALSE(apply()); // To be tried again.
	fs::remove_all(folder);
}

TEST_CASE("SteamVR's VR View opens at each start only with the box ticked")
{
	const fs::path folder = fs::temp_directory_path() / "rifts-vr-view-test";
	fs::remove_all(folder);
#ifdef _WIN32
	_putenv_s("LOCALAPPDATA", folder.string().c_str());
#else
	setenv("XDG_CONFIG_HOME", folder.string().c_str(), 1);
#endif
	REQUIRE(fs::path(rift_s_vr_view_path()).parent_path().parent_path() == folder);
	FakeSettings settings;
	auto &value = settings.values["showMirrorView"];
	value = "false";
	std::chrono::steady_clock::time_point now{std::chrono::hours(1)};
	bool window = false;
	auto run = [&](RiftSVrView &view, int seconds) {
		for (int i = 0; i < seconds * 10; i++, now += std::chrono::milliseconds(100))
			view.update(settings, [&] { return window; }, now, quiet);
	};

	CHECK_FALSE(rift_s_vr_view_forced()); // Not ticked: SteamVR's own setting is left alone.
	rift_s_vr_view_apply(settings, "", quiet);
	RiftSVrView untouched;
	run(untouched, 5);
	CHECK(value == "false");
	REQUIRE(rift_s_vr_view_force(true));
	CHECK(rift_s_vr_view_forced());
	run(untouched, 20);
	CHECK(value == "false"); // Ticked now, for the next start.

	rift_s_vr_view_apply(settings, "", quiet);
	CHECK(value == "true");

	RiftSVrView normal;
	run(normal, 3);
	window = true;
	run(normal, 3);
	window = false; // The user closes it.
	value = "false";
	run(normal, 60);
	CHECK(value == "false");

	RiftSVrView closed_early; // Before it was ever seen.
	run(closed_early, 2);
	CHECK(value == "true");
	value = "false";
	run(closed_early, 60);
	CHECK(value == "false");

	RiftSVrView missing;
	run(missing, 10);
	CHECK(value == "true");
	now += std::chrono::seconds(1);
	missing.update(settings, [&] { return window; }, now, quiet);
	CHECK(value == "false"); // Off and on again, once.
	run(missing, 3);
	CHECK(value == "true");
	value = "false";
	run(missing, 60);
	CHECK(value == "false");

	REQUIRE(rift_s_vr_view_force(false));
	REQUIRE(rift_s_vr_view_force(false));
	CHECK_FALSE(rift_s_vr_view_forced());
	fs::remove_all(folder);
}

TEST_CASE("The model gives way to games and comes back")
{
	FakeCompositor compositor;
	FakeApplications applications;
	std::chrono::steady_clock::time_point now{std::chrono::hours(1)};
	{
		RiftSStage<FakeCompositor, FakeApplications> stage(&compositor, &applications, "C:/island.obj");
		stage.update(false, now, quiet);
		CHECK(compositor.sets == 0);
		stage.update(true, now, quiet);
		stage.update(true, now, quiet);
		CHECK(compositor.sets == 1);
		CHECK(compositor.path == "C:/island.obj");

		applications.state = vr::EVRSceneApplicationState_Running;
		stage.update(true, now, quiet);
		CHECK(compositor.sets == 1);
		CHECK(compositor.clears == 1);
		stage.update(true, now, quiet);
		CHECK(compositor.clears == 1); // Only once. The game may have a model of its own by now.
		applications.state = vr::EVRSceneApplicationState_None;
		stage.update(true, now, quiet);
		CHECK(compositor.sets == 2);

		stage.update(false, now, quiet); // Room setup.
		CHECK(compositor.clears == 2);

		compositor.error = vr::VRCompositorError_RequestFailed;
		stage.update(true, now, quiet);
		stage.update(true, now, quiet);
		CHECK(compositor.sets == 3); // Waits before it tries again.
		compositor.error = vr::VRCompositorError_None;
		stage.update(true, now + std::chrono::seconds(3), quiet);
		CHECK(compositor.sets == 4);
		CHECK(compositor.clears == 3);
	}
	CHECK(compositor.clears == 4);
}

TEST_CASE("The island's model is within SteamVR's limits")
{
	std::ifstream file(ISLAND_MODEL);
	REQUIRE(file);
	std::set<std::string> corners;
	size_t faces = 0, points = 0;
	float lowest = 1000, reach = 0;
	for (std::string line; std::getline(file, line);) {
		std::istringstream words(line);
		std::string kind;
		words >> kind;
		if (kind == "v") {
			float x = 0, y = 0, z = 0;
			REQUIRE(bool(words >> x >> y >> z));
			points++;
			lowest = std::min(lowest, std::hypot(x, z) < 2 ? y : lowest);
			reach = std::max(reach, std::hypot(x, y, z));
		} else if (kind == "f") {
			faces++;
			std::string corner;
			int count = 0;
			for (; words >> corner; count++)
				corners.insert(corner);
			REQUIRE(count == 3);
		}
	}
	CHECK(faces > 10000);
	CHECK(corners.size() <= 65000);
	CHECK(points <= 65000);
	CHECK(lowest > -0.05f); // The sand under the user is where the real floor is.
	CHECK(reach < 96);
}

namespace {
//! SteamVR's file, with sections.
struct SectionSettings
{
	std::map<std::string, int> values;
	std::vector<std::map<std::string, int>> history; //!< After each change, as it can be in the file when SteamVR ends.

	int
	get(const char *section, const char *key, vr::EVRSettingsError *error)
	{
		const auto found = values.find(std::string(section) + "/" + key);
		*error = found == values.end() ? vr::VRSettingsError_UnsetSettingHasNoDefault : vr::VRSettingsError_None;
		return found == values.end() ? 0 : found->second;
	}
	void
	set(const char *section, const char *key, int value, vr::EVRSettingsError *error)
	{
		values[std::string(section) + "/" + key] = value;
		history.push_back(values);
		*error = vr::VRSettingsError_None;
	}
	int32_t GetInt32(const char *s, const char *k, vr::EVRSettingsError *e) { return get(s, k, e); }
	bool GetBool(const char *s, const char *k, vr::EVRSettingsError *e) { return get(s, k, e) != 0; }
	void SetInt32(const char *s, const char *k, int32_t v, vr::EVRSettingsError *e) { set(s, k, v, e); }
	void SetBool(const char *s, const char *k, bool v, vr::EVRSettingsError *e) { set(s, k, v, e); }
	void
	RemoveKeyInSection(const char *section, const char *key, vr::EVRSettingsError *error)
	{
		values.erase(std::string(section) + "/" + key);
		history.push_back(values);
		*error = vr::VRSettingsError_None;
	}
};
} // namespace

TEST_CASE("The boundary is hidden for a while and always comes back as the user had it")
{
	SectionSettings settings;
	const std::string strength = "collisionBounds/CollisionBoundsColorGammaA",
	                  line = "collisionBounds/CollisionBoundsGroundPerimeterOn";
	const int had = GENERATE(255, 70, 0);
	const bool with_line = GENERATE(false, true);
	settings.values[strength] = had;
	settings.values[line] = with_line;
	const auto before = settings.values;
	using Boundary = RiftSBoundary<SectionSettings>;
	Boundary boundary(settings);
	boundary.update(false, quiet);
	CHECK(settings.values == before);
	CHECK(Boundary::kept(settings) < 0);
	boundary.update(true, quiet);
	boundary.update(true, quiet);
	CHECK(boundary.is_hidden());
	CHECK(settings.values[strength] == 0);
	CHECK(settings.values[line] == 0);
	CHECK(Boundary::kept(settings) == had + (with_line ? 256 : 0));

	SECTION("The room is recognised")
	{
		boundary.update(false, quiet);
		CHECK(settings.values == before);
	}
	SECTION("SteamVR ended in between")
	{
		Boundary next(settings);
		SECTION("Known at once") {}
		SECTION("Hidden again") next.update(true, quiet);
		next.update(false, quiet);
		CHECK(settings.values == before);
	}
	SECTION("The user chose another strength meanwhile")
	{
		settings.values[strength] = 120;
		boundary.update(false, quiet);
		CHECK(settings.values[strength] == 120);
		CHECK(Boundary::kept(settings) < 0);
	}
}

TEST_CASE("The boundary survives a SteamVR that is killed after any change of its settings")
{
	using Boundary = RiftSBoundary<SectionSettings>;
	const std::string strength = "collisionBounds/CollisionBoundsColorGammaA",
	                  line = "collisionBounds/CollisionBoundsGroundPerimeterOn";
	SectionSettings settings;
	settings.values[strength] = GENERATE(255, 70, 0);
	settings.values[line] = GENERATE(0, 1);
	const auto before = settings.values;
	{
		Boundary boundary(settings);
		boundary.update(true, quiet);
		boundary.update(false, quiet);
	}
	REQUIRE(settings.values == before);
	const auto files = settings.history;
	REQUIRE(files.size() >= 5);
	for (const auto &file : files) {
		// The next start finds no headset, or finds it and knows the room at once.
		SectionSettings next;
		next.values = file;
		Boundary(next).update(false, quiet);
		CHECK(next.values == before);

		// The next start hides it again, and must really do so, and is killed as well.
		next.values = file;
		next.history.clear();
		Boundary(next).update(true, quiet);
		CHECK(next.values[strength] == 0);
		CHECK(next.values[line] == 0);
		for (const auto &second : std::vector(next.history)) {
			SectionSettings third;
			third.values = second;
			Boundary(third).update(false, quiet);
			CHECK(third.values == before);
		}
	}
}

TEST_CASE("What the user chooses in the menu while the boundary is hidden counts when it comes back")
{
	using Boundary = RiftSBoundary<SectionSettings>;
	const std::string strength = "collisionBounds/CollisionBoundsColorGammaA",
	                  line = "collisionBounds/CollisionBoundsGroundPerimeterOn";
	SectionSettings settings;
	settings.values = {{strength, 200}, {line, GENERATE(0, 1)}};
	const int chosen = GENERATE(0, 90, 255);
	const bool chosen_line = GENERATE(false, true), killed = GENERATE(false, true);
	Boundary boundary(settings);
	boundary.update(true, quiet);
	CHECK(Boundary::choose(settings, chosen, {}) == vr::VRSettingsError_None);
	CHECK(Boundary::choose(settings, {}, chosen_line) == vr::VRSettingsError_None);
	CHECK(settings.values[strength] == 0); // Still in the wrong place, so still hidden.
	CHECK(settings.values[line] == 0);
	if (killed)
		Boundary(settings).update(false, quiet);
	else
		boundary.update(false, quiet);
	CHECK(settings.values == std::map<std::string, int>{{strength, chosen}, {line, chosen_line}});
	CHECK(Boundary::choose(settings, 40, !chosen_line) == vr::VRSettingsError_None);
	CHECK(settings.values == std::map<std::string, int>{{strength, 40}, {line, !chosen_line}});
}

TEST_CASE("The boundary comes back when the headset leaves USB before the room is recognised")
{
	const std::string strength = "collisionBounds/CollisionBoundsColorGammaA",
	                  line = "collisionBounds/CollisionBoundsGroundPerimeterOn";
	SectionSettings settings;
	settings.values = {{strength, 200}, {line, 1}};
	const auto before = settings.values;
	RiftSBoundary<SectionSettings> boundary(settings);
	RiftSWorldUniverse selection;
	uint64_t room = 2;
	int64_t now = 100 * 1000000000LL, stamp = 0;
	std::string status, details;
	World world;
	bool follows = true;
	// As the driver does it: the room twice a second, the boundary ten times, and world_status() forgets after 5 s.
	auto run = [&](double seconds, bool driver_writes) {
		for (int i = 0; i < int(seconds * 10); i++) {
			now += 100000000LL;
			if (driver_writes)
				stamp = now;
			if (now - stamp <= 2000000000LL) {
				world = {};
				world.state = status;
				world.room_unseen = details.find("room_unseen=1") != std::string::npos;
			} else if (now - stamp > 7000000000LL) {
				world = {};
			}
			if (i % 5 == 0)
				room = selection.update(status, stamp, now, details, room, follows);
			boundary.update(rift_s_boundary_is_wrong(world, room == 2, follows, boundary.is_hidden()), quiet);
		}
	};
	status = "relocalizing";
	details = "restart=0 tracking=1 world_valid=1 alignment_changed=1 paused=0 room_wait=1 room_first=1 room_unseen=1 worn=1 generation=1";
	run(3, true);
	REQUIRE(room == 2);
	REQUIRE(settings.values[strength] == 0);

	const double away = GENERATE(1.0, 4.0, 20.0);
	run(away, false);
	if (away > 10)
		CHECK(settings.values == before);
	SECTION("It doesn't come back") {
		run(20, false);
		CHECK(settings.values == before);
	}
	SECTION("It comes back, first unknown and then in the room")
	{
		details = "restart=0 tracking=1 world_valid=1 alignment_changed=1 paused=0 room_wait=0 room_first=0 room_unseen=1 worn=1 generation=2";
		run(10, true);
		CHECK((room == 3 || settings.values[strength] == 0)); // Never shown in the wrong place.
		status = "localized";
		details = "restart=0 tracking=1 world_valid=1 alignment_changed=0 paused=0 room_wait=0 room_first=0 room_unseen=0 worn=1 generation=2";
		run(1, true);
		CHECK(room == 2);
		CHECK(settings.values == before);
	}
	SECTION("A game starts meanwhile")
	{
		details = "restart=0 tracking=1 world_valid=1 alignment_changed=1 paused=0 room_wait=0 room_first=0 room_unseen=1 worn=1 generation=2";
		follows = false;
		run(2, true);
		CHECK(room == 3);
		CHECK(settings.values == before);
	}
}

TEST_CASE("A boundary that SteamVR has no settings for yet comes back at full strength")
{
	SectionSettings settings;
	RiftSBoundary<SectionSettings> boundary(settings);
	boundary.update(true, quiet);
	boundary.update(false, quiet);
	CHECK(settings.values["collisionBounds/CollisionBoundsColorGammaA"] == 255);
}

TEST_CASE("The island starts early unless the box is empty")
{
	const fs::path folder = fs::temp_directory_path() / "rifts-early-start-test";
	fs::remove_all(folder);
#ifdef _WIN32
	_putenv_s("LOCALAPPDATA", folder.string().c_str());
#else
	setenv("XDG_CONFIG_HOME", folder.string().c_str(), 1);
#endif
	REQUIRE(fs::path(rift_s_wait_for_room_path()).parent_path().parent_path() == folder);
	CHECK(rift_s_starts_early());
	REQUIRE(rift_s_start_early(false));
	CHECK_FALSE(rift_s_starts_early());
	REQUIRE(rift_s_start_early(true));
	REQUIRE(rift_s_start_early(true));
	CHECK(rift_s_starts_early());
	fs::remove_all(folder);
}
