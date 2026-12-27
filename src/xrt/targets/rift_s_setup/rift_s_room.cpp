// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Room setup in the headset: forward direction, floor and boundary, over the cameras' picture.
 *
 * Runs next to SteamVR and only uses its public interfaces, plus what the driver leaves for it: the cameras'
 * picture, the triggers, and the small file protocol with which the tracker saves the map of the room that belongs
 * to the boundary.
 */
#include "rift_s_hands.hpp"
#include "rift_s_room.hpp"
#include "rift_s_room_cameras.hpp"
#include "rift_s_room_view.hpp"
#include "rift_s_system.hpp"

#include "../../drivers/rift_s/rift_s_world_control.h"
#include "os/os_file.h"

#include <conio.h>
#include <timeapi.h>

#include <atomic>
#include <cstdio>
#include <string>
#include <vector>

namespace rift_s::room {
namespace {

constexpr float kWallHeight = 2.43f;
constexpr double kPi = 3.14159265358979323846;

void
world_command(const char *command)
{
	char path[1024], temp[1050];
	rift_s_world_control_path("command", path, sizeof(path));
	snprintf(temp, sizeof(temp), "%s.tmp", path);
	FILE *file = fopen(temp, "w");
	if (!file)
		return;
	fprintf(file, "%lld %s\n", (long long)os_monotonic_get_ns(), command);
	if (fclose(file) == 0)
		os_file_replace(temp, path);
}

//! SteamVR has the new boundary, so the tracker has to keep the room that belongs to it.
std::atomic<bool> boundary_set{false};

/*!
 * A click in a console window selects text, and the program then stops at its next output until a key is pressed. In
 * the headset that looks like a frozen setup, so the setup turns this off. The mode belongs to the window and outlives
 * the program, so it is put back afterwards.
 */
struct ConsoleClicks
{
	HANDLE input = INVALID_HANDLE_VALUE;
	DWORD before = 0;
	bool changed = false;

	void
	off()
	{
		input = GetStdHandle(STD_INPUT_HANDLE);
		if (!GetConsoleMode(input, &before) || !(before & ENABLE_QUICK_EDIT_MODE))
			return;
		changed = true; // First, because Ctrl+C comes in on another thread.
		SetConsoleMode(input, (before & ~DWORD(ENABLE_QUICK_EDIT_MODE)) | ENABLE_EXTENDED_FLAGS);
	}
	void
	restore()
	{
		if (changed)
			SetConsoleMode(input, before | ENABLE_EXTENDED_FLAGS);
	}
};
ConsoleClicks console_clicks;

//! Closing the window or Ctrl+C must not leave the tracker in room setup, nor the window without its usual clicks.
BOOL WINAPI
cancel_on_close(DWORD)
{
	console_clicks.restore();
	if (boundary_set)
		Sleep(1000); // SteamVR writes the boundary's file first.
	world_command(boundary_set ? "save" : "cancel");
	return FALSE;
}

//! While this exists, clicks do not stop the program, and the tracker is told when the program is ended.
struct CloseWatch
{
	CloseWatch()
	{
		console_clicks = {};
		SetConsoleCtrlHandler(cancel_on_close, TRUE);
		console_clicks.off();
	}
	~CloseWatch()
	{
		console_clicks.restore();
		SetConsoleCtrlHandler(cancel_on_close, FALSE);
	}
};

struct Room
{
	double floor = 0;
	Outline outline;
	double yaw = 0;
	PlayArea area;
};

enum class Result
{
	Done,
	Cancelled,
	Restarted, //!< Tracking started anew, so what was set so far is worthless.
	Refused,
};

//! SteamVR has the calibration in memory and writes it to disk itself.
bool
commit(vr::IVRChaperoneSetup &setup, const Room &room)
{
	const double c = std::cos(room.yaw), s = std::sin(room.yaw);
	vr::HmdMatrix34_t standing = {{{float(c), 0, float(s), float(room.area.center.x)},
	                               {0, 1, 0, float(room.floor)},
	                               {float(-s), 0, float(c), float(room.area.center.z)}}};
	auto seated = standing;
	seated.m[1][3] += 1.2f; // The usual height of a sitting head. Games reset it themselves.

	std::vector<vr::HmdVector2_t> perimeter;
	std::vector<vr::HmdQuad_t> walls;
	for (const auto &p : room.outline) {
		const double x = p.x - room.area.center.x, z = p.z - room.area.center.z;
		perimeter.push_back({{float(c * x - s * z), float(s * x + c * z)}});
	}
	for (size_t i = 0; i < perimeter.size(); i++) {
		const auto &a = perimeter[i], &b = perimeter[(i + 1) % perimeter.size()];
		vr::HmdQuad_t wall;
		wall.vCorners[0] = {{a.v[0], 0, a.v[1]}};
		wall.vCorners[1] = {{a.v[0], kWallHeight, a.v[1]}};
		wall.vCorners[2] = {{b.v[0], kWallHeight, b.v[1]}};
		wall.vCorners[3] = {{b.v[0], 0, b.v[1]}};
		walls.push_back(wall);
	}

	setup.RevertWorkingCopy();
	setup.SetWorkingStandingZeroPoseToRawTrackingPose(&standing);
	setup.SetWorkingSeatedZeroPoseToRawTrackingPose(&seated);
	setup.SetWorkingPlayAreaSize(float(room.area.width), float(room.area.depth));
	setup.SetWorkingPerimeter(perimeter.data(), uint32_t(perimeter.size()));
	setup.SetWorkingCollisionBoundsInfo(walls.data(), uint32_t(walls.size()));
	return setup.CommitWorkingCopy(vr::EChaperoneConfigFile_Live);
}

//! The headset's view of the setup and what the hands do in it.
class Scene
{
	Api &api;
	PoseHistory heads;
	int64_t last_ns = os_monotonic_get_ns();
	int64_t next_status_ns = 0;
	long long generation = -1;
	//! The OpenRift app has no console to press Esc in, so it makes this event and sets it.
	const HANDLE stop = OpenEventW(SYNCHRONIZE, FALSE, kStopEvent);

public:
	Graphics graphics;
	Hands hands;
	CameraView cameras;
	DialogView dialog;
	PointerView pointer;
	bool restarted = false;
	std::optional<double> floor_height; //!< Of the grid. The usual one while there is no grid yet.

	explicit Scene(Api &a)
	    : api(a), graphics(a.system), hands(a), cameras(a.overlay, graphics), dialog(a.overlay, graphics),
	      pointer(a.overlay, graphics)
	{
	}

	bool
	worn()
	{
		const auto level = api.system->GetTrackedDeviceActivityLevel(vr::k_unTrackedDeviceIndex_Hmd);
		return level == vr::k_EDeviceActivityLevel_UserInteraction ||
		       level == vr::k_EDeviceActivityLevel_UserInteraction_Timeout;
	}
	void
	expect_generation(long long g)
	{
		generation = g;
		restarted = false;
	}

	//! One turn. Returns false when it is time to leave.
	bool
	turn(double &seconds)
	{
		Sleep(8);
		const int64_t now = os_monotonic_get_ns();
		seconds = std::min((now - last_ns) / 1e9, 0.1);
		last_ns = now;
		if (!hands.update())
			return false;
		while (_kbhit())
			if (_getch() == 27)
				return false;
		if (stop && WaitForSingleObject(stop, 0) == WAIT_OBJECT_0)
			return false;
		if (hands.head_valid)
			heads.add(now, hands.head);
		if (!floor_height && hands.head_valid)
			floor_height = hands.head.at[1] - 1.6;
		if (floor_height)
			cameras.update(heads, hands.head, *floor_height);
		if (now >= next_status_ns) {
			next_status_ns = now + 250000000;
			const World world = world_status();
			if (generation >= 0 && world.generation >= 0 && world.generation != generation) {
				note("tracking started anew, %lld to %lld", generation, world.generation);
				restarted = true;
			}
		}
		return true;
	}

	//! Shows a dialog without buttons until @p done.
	template <typename F>
	bool
	wait(const Dialog &text, double limit, F &&done)
	{
		pointer.hide();
		double waited = 0, seconds = 0;
		while (!done()) {
			if (waited > limit || !turn(seconds))
				return false;
			waited += seconds;
			dialog.show(text);
			if (hands.head_valid)
				dialog.follow(hands.head, seconds);
		}
		return true;
	}
};

/*!
 * One step of the setup: shows the dialog, lets the pointer press its buttons and paint, and stops at Continue.
 *
 * @param describe Fills the dialog.
 * @param press    Gets the pressed button. Returns true when the step is over.
 * @param floor_ray Gets every turn the point on the floor that the pointer meets, if it does not meet the dialog.
 */
template <typename Describe, typename Press, typename OnFloor>
Result
step(Scene &scene, double &floor, Describe &&describe, Press &&press, OnFloor &&on_floor)
{
	double seconds = 0, no_hand = 0, off_head = 0;
	bool painting = false;
	while (scene.turn(seconds)) {
		if (scene.restarted)
			return Result::Restarted;
		off_head = scene.worn() ? 0 : off_head + seconds;
		if (off_head > 60) {
			note("the headset was taken off");
			break;
		}
		Dialog dialog;
		describe(dialog, seconds);
		auto &hands = scene.hands;
		const auto ray = hands.ray();
		no_hand = ray ? 0 : no_hand + seconds;
		if (no_hand > 2)
			dialog.text = "The headset does not see a controller. Turn one on and hold it in front of you. To cancel, take "
			              "the headset off for a minute.";
		if (scene.cameras.blind()) // The steps work without it, but not everybody wants to walk about then.
			dialog.title = "No camera picture: take care";
		const auto met = ray ? scene.dialog.meet(*ray) : std::nullopt;
		painting = painting && hands.holding;
		if (ray && met && !painting) {
			dialog.hover = scene.dialog.button_at(*ray, dialog);
			scene.pointer.show(hands.device[hands.active], hands.pose[hands.active], *ray, hands.head.at, *met, true,
			                   false);
			on_floor(std::nullopt, false);
			if (hands.pressed && dialog.hover >= 0) {
				note("pressed %s", dialog.buttons[size_t(dialog.hover)].text.c_str());
				if (press(dialog.hover))
					return Result::Done;
			}
		} else {
			const auto point = ray ? meet_floor(*ray, floor) : std::nullopt;
			painting = painting || (hands.pressed && point);
			on_floor(point, painting);
			if (ray) {
				const Vec end = point ? Vec{point->x, floor, point->z} : ray->from + unit(ray->along) * 1.0;
				const Vec way = end - ray->from;
				scene.pointer.show(hands.device[hands.active], hands.pose[hands.active], *ray, hands.head.at,
				                   std::sqrt(dot(way, way)), bool(point), true);
			} else {
				scene.pointer.hide();
			}
		}
		scene.dialog.show(dialog);
		scene.dialog.fade(painting);
		if (hands.head_valid && !painting)
			scene.dialog.follow(hands.head, seconds);
	}
	return Result::Cancelled;
}

Result
ask(Scene &scene, Room &room, bool floor_known)
{
	auto &hands = scene.hands;
	Point centre{hands.head.at[0], hands.head.at[2]};
	const auto ignore = [](std::optional<Point>, bool) {};
	auto place = [&] {
		scene.cameras.place_grid(centre, room.yaw, room.floor);
		scene.floor_height = room.floor;
	};
	scene.cameras.show_canvas(nullptr);
	place();
	scene.cameras.show_grid(true);

	// 1. Forward.
	Result result = step(
	    scene, room.floor,
	    [](Dialog &d, double) {
		    d.title = "1 of 3: Forward";
		    d.text = "Face the direction you want to look in when a game starts and press Set. The grid and its arrow "
		             "turn that way.";
		    d.buttons = {{"Set"}, {"Continue"}};
	    },
	    [&](int button) {
		    if (button == 1)
			    return true;
		    if (const auto yaw = yaw_of(hands.head)) {
			    room.yaw = *yaw;
			    centre = {hands.head.at[0], hands.head.at[2]};
			    place();
			    note("forward %.1f degrees", room.yaw * 180 / kPi);
		    }
		    return false;
	    },
	    ignore);
	if (result != Result::Done)
		return result;

	// 2. Floor.
	FloorFinder finder;
	const auto start = GetTickCount64();
	auto raise = [&] { finder.raise(hands.head.at[1] - 0.9); };
	if (floor_known) {
		finder.floor = room.floor;
		finder.known = true;
	} else {
		raise();
	}
	result = step(
	    scene, room.floor,
	    [&](Dialog &d, double) {
		    for (int hand = 0; hand < 2; hand++)
			    finder.touch(hand, (GetTickCount64() - start) / 1000.0, hands.lowest_point(hand));
		    if (finder.floor != room.floor) {
			    room.floor = finder.floor;
			    place();
		    }
		    d.title = "2 of 3: Floor";
		    d.text = finder.known ? "The grid should lie on your floor. If it is too high, touch the floor with a "
		                            "controller. If it is too low, press Reset."
		                          : "Put a controller on the floor. The grid goes down with it and stays there.";
		    d.buttons = {{"Reset"}, {"Continue", finder.known}};
	    },
	    [&](int button) {
		    if (button == 1)
			    return true;
		    raise();
		    return false;
	    },
	    ignore);
	if (result != Result::Done)
		return result;
	note("floor at %.3f, head %.3f above it", room.floor, hands.head.at[1] - room.floor);

	// 3. Boundary.
	Canvas canvas({hands.head.at[0], hands.head.at[2]});
	std::optional<Outline> outline;
	std::string hint;
	bool skipped = false, was_painting = false, changed = true;
	uint64_t next_picture = 0;
	result = step(
	    scene, room.floor,
	    [&](Dialog &d, double) {
		    d.title = "3 of 3: Boundary";
		    d.text = !hint.empty() ? hint
		             : outline     ? "Paint more to add space, or press Continue to save this boundary."
		                           : "Point at the floor, hold the trigger and draw around your free space. Let go to fill "
		                             "it in.\nSkip: no guardian while you play. Your old boundary is removed.";
		    d.buttons = {{"Reset"}, {"Continue", outline.has_value()}, {"Skip"}};
	    },
	    [&](int button) {
		    if (button == 0) {
			    canvas.clear();
			    outline.reset();
			    hint.clear();
			    changed = true;
			    return false;
		    }
		    skipped = button == 2;
		    return true;
	    },
	    [&](std::optional<Point> point, bool painting) {
		    if (painting && point) {
			    const size_t before = canvas.stroke.size();
			    canvas.draw(*point);
			    changed = changed || canvas.stroke.size() != before;
		    }
		    if (was_painting && !painting) {
			    const size_t points = canvas.stroke.size();
			    const bool closed = canvas.finish();
			    outline = canvas.outline();
			    if (outline) {
				    const PlayArea area = largest_play_area(*outline, room.yaw);
				    if (area.width * area.depth <= 0.25)
					    outline.reset();
			    }
			    note("stroke of %zu points, closed %d, boundary of %zu corners", points, closed,
			         outline ? outline->size() : 0);
			    hint = outline ? ""
			                   : "That is not enough space yet. Hold the trigger and draw all the way around your free "
			                     "space, then let go.";
			    changed = true;
		    }
		    was_painting = painting;
		    if (changed && GetTickCount64() >= next_picture) {
			    changed = false;
			    next_picture = GetTickCount64() + 40;
			    scene.cameras.show_canvas(&canvas);
		    }
	    });
	if (result != Result::Done)
		return result;

	if (skipped) {
		// SteamVR wants a boundary in any case. This one is too far away to ever show up.
		const Point p{hands.head.at[0], hands.head.at[2]};
		const double away = 25;
		room.outline = {{p.x - away, p.z - away}, {p.x + away, p.z - away}, {p.x + away, p.z + away}, {p.x - away, p.z + away}};
		room.area = {p, 2, 2};
		scene.cameras.show_canvas(nullptr);
	} else {
		room.outline = *outline;
		room.area = largest_play_area(room.outline, room.yaw);
	}
	return Result::Done;
}

//! What SteamVR knows from the last setup. Only true while the tracker recognizes the room.
bool
previous_room(Api &api, Room &room)
{
	const std::string state = world_status().state;
	const auto m = api.system->GetRawZeroPoseToStandingAbsoluteTrackingPose(); // From tracking to standing.
	const Frame standing = frame(m);
	const Vec floor = standing.in({0, 0, 0});
	note("before: %s, floor %.3f, forward %.1f degrees", state.c_str(), floor[1],
	     std::atan2(m.m[2][0], m.m[0][0]) * 180 / kPi);
	if (state != "localized")
		return false;
	room.floor = floor[1];
	room.yaw = std::atan2(m.m[2][0], m.m[0][0]);
	return true;
}

/*!
 * Whether what was set is still true. The tracker writes its status only twice a second, so this waits for one that is
 * newer than the last button press. Without a good one in time, the setup has to start over.
 */
Result
confirm(Scene &scene, long long generation)
{
	// The tracker looks at itself shortly before it puts the time on its status.
	const int64_t newer_than = os_monotonic_get_ns() + 50000000;
	Result result = Result::Restarted;
	double waited = 0, seconds = 0;
	while (waited < 3) {
		const World world = world_status();
		if (world.written_ns > newer_than) {
			if (world.generation != generation || world.state != "setup")
				break;
			if (world.tracking) {
				result = Result::Done;
				break;
			}
		}
		if (!scene.turn(seconds))
			return Result::Cancelled;
		waited += seconds;
		scene.dialog.fade(false);
		scene.dialog.show({"Saving", "Look around slowly.", {}});
		if (scene.hands.head_valid)
			scene.dialog.follow(scene.hands.head, seconds);
	}
	const World world = world_status();
	note("before saving: %s, tracking %d, generation %lld, expected %lld", world.state.c_str(), world.tracking,
	     world.generation, generation);
	return result;
}

//! SteamVR's clock ticks finer while this exists.
struct FineClock
{
	FineClock()
	{
		timeBeginPeriod(1);
	}
	~FineClock()
	{
		timeEndPeriod(1);
	}
};

bool
connect(Api &api)
{
	if (!system::steamvr_running()) {
		printf("Start SteamVR first and turn both controllers on.\n");
		return false;
	}
	if (!api.open()) {
		printf("SteamVR did not accept the connection.\n");
		return false;
	}
	return true;
}

} // namespace

int
run_setup()
{
	Api api;
	if (!connect(api))
		return 1;
	if (world_status().state.empty()) {
		printf("SteamVR is not using the open Rift S driver right now, so there is no room to set up.\n");
		return 1;
	}
	CloseWatch watch;
	printf("\nPut the headset on. The setup goes on in there. Esc in this window cancels it.\n");

	FineClock clock;
	Scene scene(api);
	Room room;
	Result result = Result::Restarted;
	for (int attempt = 0; attempt < 5 && result == Result::Restarted; attempt++) {
		scene.expect_generation(-1);
		scene.cameras.show_grid(false);
		scene.floor_height.reset();
		// Putting the headset on starts tracking anew. Everything has to be measured after that.
		int64_t steady_since = 0;
		long long generation = -1;
		const Dialog looking{"Room setup",
		                     attempt == 0 ? "Look around slowly. This starts in a moment."
		                                  : "Tracking started again, so this starts from the beginning. Look around slowly.",
		                     {}};
		if (!scene.wait(looking, 600, [&] {
			    const World world = world_status();
			    const int64_t now = os_monotonic_get_ns();
			    if (!scene.worn() || !scene.hands.head_valid || !world.tracking || world.generation != generation)
				    steady_since = now;
			    generation = world.generation;
			    return steady_since != 0 && now - steady_since > 1500000000;
		    })) {
			result = Result::Cancelled;
			break;
		}
		const bool known = previous_room(api, room);
		if (!known) {
			room.yaw = yaw_of(scene.hands.head).value_or(0);
			room.floor = scene.hands.head.at[1] - 1.5;
		}
		world_command("begin");
		if (!scene.wait(looking, 5, [] { return world_status().state == "setup"; })) {
			note("the driver did not start room setup");
			result = Result::Refused;
			break;
		}
		scene.expect_generation(generation);
		result = ask(scene, room, known);
		if (result == Result::Done) {
			scene.pointer.hide();
			result = confirm(scene, generation);
		}
		note("result %d", int(result));
	}
	scene.pointer.hide();

	auto last_words = [&](const char *title, const char *text, double seconds) {
		double waited = 0, part = 0;
		while (waited < seconds && scene.turn(part)) {
			waited += part;
			scene.dialog.fade(false);
			scene.dialog.show({title, text, {}});
			scene.dialog.follow(scene.hands.head, part);
		}
	};
	const bool committed = result == Result::Done && commit(*api.chaperone, room);
	boundary_set = committed;
	if (!committed) {
		if (result == Result::Done)
			note("SteamVR refused the boundary");
		world_command("cancel");
		last_words(result == Result::Cancelled ? "Cancelled" : "Room setup did not finish",
		           "Your previous boundary stays.", 3);
		return 1;
	}
	// The tracker binds its map to the boundary in SteamVR's file, so that has to be written first.
	last_words("Saving", "Look around slowly.", 1);
	world_command("save");
	std::string state;
	scene.expect_generation(-1);
	scene.wait({"Saving", "Look around slowly.", {}}, 10, [&] {
		state = world_status().state;
		return state == "localized" || state == "save_failed" || state == "unanchored";
	});
	// Not earlier: a "cancel" could replace the "save" before the tracker reads it. A second "save" does nothing.
	boundary_set = false;
	note("saved: %s, play area %.2f x %.2f, %zu corners", state.c_str(), room.area.width, room.area.depth,
	     room.outline.size());
	if (state == "save_failed" || state == "unanchored") {
		last_words("The room was not saved",
		           "The boundary works now, but it will be gone next time. Look around for a minute and run this again.", 6);
		return 1;
	}
	char text[160];
	if (room.outline.size() == 4 && room.area.width == 2 && room.area.depth == 2)
		snprintf(text, sizeof(text), "Forward and floor are set. There is no guardian while you play.");
	else
		snprintf(text, sizeof(text), "Your play area is %.1f x %.1f m.", room.area.width, room.area.depth);
	last_words("Done", text, 4);
	return 0;
}

namespace {

int
check(bool save)
{
	Api api;
	if (!connect(api))
		return 1;
	FineClock clock;
	Scene scene(api);
	double seconds = 0, waited = 0;
	scene.turn(seconds);
	const Vec at = scene.hands.head.at;
	const double yaw = yaw_of(scene.hands.head).value_or(0), floor = at[1] - 1.6;
	Canvas canvas({at[0], at[2]});
	for (int i = 0; i <= 40; i++)
		canvas.draw({at[0] + 1.5 * std::cos(i * kPi / 20), at[2] + 1.2 * std::sin(i * kPi / 20)});
	const bool closed = canvas.finish() && canvas.outline();
	scene.cameras.place_grid({at[0], at[2]}, yaw, floor);
	scene.floor_height = floor;
	scene.cameras.show_grid(true);
	scene.cameras.show_canvas(&canvas);
	scene.dialog.show({"1 of 3: Forward",
	                   "Face the direction you want to look in when a game starts and press Set. The grid and its arrow "
	                   "turn that way.",
	                   {{"Set"}, {"Continue"}, {"Skip", false}},
	                   0});
	bool aims[2] = {};
	while (waited < 10 && scene.turn(seconds)) {
		waited += seconds;
		scene.dialog.follow(scene.hands.head, seconds);
		if (save)
			scene.cameras.show_pattern({at[0], at[2]}, yaw, floor);
		for (int hand = 0; hand < 2; hand++) {
			scene.hands.lowest_point(hand);
			scene.hands.active = hand;
			if (const auto ray = scene.hands.ray()) {
				aims[hand] = true;
				scene.pointer.show(scene.hands.device[hand], scene.hands.pose[hand], *ray, scene.hands.head.at, 1, true,
				                   false);
			}
		}
	}
	const World world = world_status();
	const bool overlays = scene.cameras.error() == 0 && scene.dialog.error() == 0;
	printf("\ncamera pictures %d%s, floor overlay error %d, dialog overlay error %d, painting %s\n"
	       "left controller tracked %d points %d, right controller tracked %d points %d\n"
	       "head tracked %d, worn %d, driver says %s, generation %lld\n",
	       scene.cameras.frames, scene.worn() || save ? "" : " (needs the headset to be worn)", scene.cameras.error(),
	       scene.dialog.error(), closed ? "ok" : "failed", scene.hands.valid[0], aims[0], scene.hands.valid[1], aims[1],
	       scene.hands.head_valid, scene.worn(), world.state.empty() ? "nothing" : world.state.c_str(),
	       world.generation);
	if (!save)
		return (scene.cameras.frames > 0 || !scene.worn()) && overlays && closed ? 0 : 1;
	const auto path = system::data_folder() / "room-view.bmp";
	const bool saved = room::save_view(api.compositor, scene.graphics, path, [&] {
		const bool on = scene.turn(seconds);
		scene.dialog.follow(scene.hands.head, seconds);
		return on;
	});
	printf("picture %s\n", saved ? path.string().c_str() : "not saved");
	return saved && overlays && closed ? 0 : 1;
}

} // namespace

int
check()
{
	return check(false);
}

int
save_view()
{
	return check(true);
}

} // namespace rift_s::room
