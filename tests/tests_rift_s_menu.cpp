// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The OpenRift menu: its button, what the game still gets, its words and what can be pressed.
 */
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_menu_share.hpp"
#include "rift_s_menu_panel.hpp"

#include "catch_amalgamated.hpp"

#include <random>

using namespace rift_s::menu;

TEST_CASE("A press of the menu button goes to the menu or to SteamVR, never to both")
{
	using Now = RiftSMenuButton::Now;
	RiftSMenuButton button;
	CHECK(button.update(false, true) == Now::Nothing);
	CHECK(button.update(true, true) == Now::Pressed);
	CHECK_FALSE(button.for_steamvr());
	// The menu ends while the button is still down: SteamVR gets no half press.
	CHECK(button.update(true, false) == Now::Nothing);
	CHECK_FALSE(button.for_steamvr());
	CHECK(button.update(false, false) == Now::Nothing);
	// Without the menu everything is as before.
	CHECK(button.update(true, false) == Now::Pressed);
	CHECK(button.for_steamvr());
	CHECK(button.update(true, true) == Now::Nothing);
	CHECK(button.for_steamvr());
	CHECK(button.update(false, true) == Now::Nothing);
	CHECK_FALSE(button.for_steamvr());
}

TEST_CASE("The game gets a button back only after it was let go")
{
	RiftSMenuMute trigger;
	CHECK(trigger.pass(false, 0.8f) == 0.8f);
	CHECK(trigger.pass(true, 0.8f) == 0);
	CHECK(trigger.pass(true, 0.0f) == 0);
	CHECK(trigger.pass(true, 1.0f) == 0);
	CHECK(trigger.pass(false, 1.0f) == 0); // Still held from the click that closed the menu.
	CHECK(trigger.pass(false, 0.1f) == 0.1f);
	CHECK(trigger.pass(false, 1.0f) == 1.0f);

	// A worn stick may never be in its middle, so it does not have to be.
	RiftSMenuMute stick(false);
	CHECK(stick.pass(true, -0.9f) == 0);
	CHECK(stick.pass(false, 0.25f) == 0.25f);
	CHECK(stick.pass(false, -0.9f) == -0.9f);

	RiftSMenuMute button;
	CHECK_FALSE(button.pass(true, true));
	CHECK_FALSE(button.pass(false, true));
	CHECK_FALSE(button.pass(false, false));
	CHECK(button.pass(false, true));
}

TEST_CASE("The game has its buttons back when the menu goes silent")
{
	const std::wstring name = L"Local\\rifts_menu_test_" + std::to_wstring(GetCurrentProcessId());
	RiftSMenuShare driver(name), menu(name);
	REQUIRE(driver.available());
	menu.set_open(false);
	CHECK_FALSE(driver.open());
	CHECK(driver.silent_ms() == UINT32_MAX);
	menu.set_open(true);
	CHECK(driver.open());
	Sleep(400);
	CHECK_FALSE(driver.open());
	menu.set_open(true);
	CHECK(driver.open());
	menu.set_open(false);
	CHECK_FALSE(driver.open());

	driver.press();
	CHECK(WaitForSingleObject(menu.button_event(), 0) == WAIT_OBJECT_0);
	CHECK(WaitForSingleObject(menu.button_event(), 0) == WAIT_TIMEOUT); // One press, one time.
}

TEST_CASE("Settings move in steps and never make the boundary useless")
{
	CHECK(stepped_distance(70, 1) == 80);
	CHECK(stepped_distance(70, -1) == 60);
	CHECK(stepped_distance(65, 1) == 70);
	CHECK(stepped_distance(65, -1) == 60);
	CHECK(stepped_distance(30, -1) == 30);
	CHECK(stepped_distance(150, 1) == 150);
	CHECK(stepped_strength(100, 1) == 100);
	CHECK(stepped_strength(30, -1) == 30);
	// What the user has set lower in SteamVR stays until they change it here.
	CHECK(stepped_strength(10, 1) == 30);
}

TEST_CASE("The menu says when there is no boundary to rely on")
{
	Boundary b;
	CHECK(boundary_line(b).mood == Mood::Attention);
	CHECK_FALSE(b.drawable());
	// Before the room is recognized the guard gives SteamVR a boundary far away. The user has not skipped anything.
	b.outline = {{-25, -25}, {25, -25}, {25, 25}, {-25, 25}};
	b.in_use = true;
	CHECK_FALSE(b.skipped());
	CHECK_FALSE(b.drawable());
	CHECK(boundary_line(b) == Line{"Off until your room is recognized", Mood::Attention});
	b = {};
	b.room_known = true;
	CHECK(boundary_line(b).mood == Mood::Attention);
	b.outline = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
	b.width = 2;
	b.depth = 1.5;
	CHECK(boundary_line(b).mood == Mood::Attention); // SteamVR has it, but does not use it.
	b.in_use = true;
	CHECK(boundary_line(b) == Line{"2.00 x 1.50 m", Mood::Good});
	CHECK(b.drawable());
	// What room setup saves for Skip.
	b.outline = {{-25, -25}, {25, -25}, {25, 25}, {-25, 25}};
	CHECK(b.skipped());
	CHECK_FALSE(b.drawable());
	CHECK(boundary_line(b).mood == Mood::Attention);
}

TEST_CASE("The picture line counts the frames that SteamVR filled in")
{
	CHECK(picture_line(80, {7, 1000, 100}, {7, 1400, 300}) == Line{"80 Hz, SteamVR fills in 50%", Mood::Attention});
	CHECK(picture_line(80, {7, 1000, 100}, {7, 1400, 100}) == Line{"80 Hz, smooth", Mood::Good});
	CHECK(picture_line(80, {7, 1000, 100}, {7, 1010, 110}).text == "80 Hz");   // Too few to tell.
	CHECK(picture_line(80, {7, 9000, 100}, {8, 9400, 300}).text == "80 Hz");   // Another game.
	CHECK(picture_line(80, {7, 9000, 900}, {7, 100, 3}).text == "80 Hz");      // The counts started again.
	CHECK(picture_line(80, {0, 1000, 100}, {0, 1400, 300}).text == "80 Hz");   // No game.
}

TEST_CASE("Everything that can be pressed lies in the picture, is large enough and does not overlap")
{
	Panel panel("no such folder");
	Model m;
	m.boundary.room_known = true;
	m.boundary.outline = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
	m.recordings = {2, 5 * kGigabyte, 100 * kGigabyte};
	for (int i = 0; i < 3 * Tuning::kRows; i++) {
		Tunable t{"value" + std::to_string(i), "A value", 5, 0, 10, 1};
		if (i % 2)
			t.normal = 0, t.highest = 1;
		m.tuning.list.push_back(t);
		m.tuning.sets[0][t.name] = 1; // Not applied, so everything can be pressed.
	}
	m.tuning.page = 1;
	for (Page page : {Page::Status, Page::Tracking, Page::Theme, Page::Guardian, Page::Room, Page::Advanced, Page::Record, Page::Tune}) {
		m.page = page;
		panel.draw(m, -1);
		REQUIRE(panel.rgba().size() == size_t(Panel::kWidth) * Panel::kHeight * 4);
		const auto &zones = panel.zones();
		bool close = false;
		for (size_t i = 0; i < zones.size(); i++) {
			const Zone &a = zones[i];
			CHECK(a.x >= 0);
			CHECK(a.y >= 0);
			CHECK(a.x + a.width <= Panel::kWidth);
			CHECK(a.y + a.height <= Panel::kHeight);
			CHECK(std::min(a.width, a.height) >= 70);
			close = close || a.action == Action::Close;
			CHECK(panel.zone_at(a.x + a.width / 2, a.y + a.height / 2) == int(i));
			for (size_t j = i + 1; j < zones.size(); j++) {
				const Zone &b = zones[j];
				CHECK((a.x + a.width <= b.x || b.x + b.width <= a.x || a.y + a.height <= b.y || b.y + b.height <= a.y));
			}
		}
		CHECK(close);
		CHECK(panel.zone_at(-1, 5) == -1);
	}
}

TEST_CASE("The numbers of head tracking are read with care")
{
	auto read = [](const std::string &text, int64_t now) {
		std::istringstream in(text);
		return tracking_from(in, now);
	};
	CHECK_FALSE(read("", 100).there);
	CHECK_FALSE(read("updated=-\nlight=5\n", 100).there);

	const std::string text = "updated=100\r\nangles=learning\nnews=1\nno equals sign\ncamera.2.turn_deg=0.61\n"
	                         "camera.2.sure_deg=-\ncamera.9.turn_deg=3\nmissing=down\npicture_ms=55\npicture_ms_worst=oops\n"
	                         "left_out_per_min=0\ncorrections_per_min=-\npoints=88/-/3\nlight=nan\nroom=found\n";
	const Tracking t = read(text, 104);
	REQUIRE(t.there);
	CHECK_FALSE(t.old());
	CHECK(t == read(text, 107)); // Nothing to draw again.
	CHECK(t.cameras[2].turn == 0.61);
	CHECK_FALSE(t.cameras[2].sure);
	CHECK(t.delay == 55);
	CHECK_FALSE(t.delay_worst);
	CHECK(t.left_out == 0);
	CHECK_FALSE(t.corrections);
	CHECK_FALSE(t.light);
	CHECK(t.cameras[0].points == 88);
	CHECK_FALSE(t.cameras[1].points);
	CHECK(t.cameras[2].points == 3);
	CHECK_FALSE(t.cameras[4].points);
	CHECK(angles_words(t).find("Look down") != std::string::npos);

	const auto lines = tracking_lines(t);
	REQUIRE(lines.size() == 5);
	CHECK(lines[0].second == Line{"55 ms", Mood::Good});
	CHECK(lines[1].second == Line{"0 a minute", Mood::Good});
	CHECK(lines[2].second.mood == Mood::Unknown);
	CHECK(lines[3].second == Line{"Not known yet", Mood::Unknown});
	CHECK(lines[4].second.mood == Mood::Good);

	const Tracking later = read(text, 100 + 300);
	CHECK(later.old());
	CHECK(age_words(later.age) == "5 minutes");
	for (const auto &line : tracking_lines(later))
		CHECK(line.second.mood == Mood::Unknown); // Old numbers are neither good nor bad.
	CHECK(age_words(3600) == "60 minutes");
	CHECK(age_words(7200) == "2 hours");
	CHECK_FALSE(read(text, 50).old()); // The clock was set back.
}

TEST_CASE("The floor line is where the boundary is")
{
	Boundary b;
	b.outline = {{-1, -2}, {1, -2}, {1, 1}, {-1, 1}};
	Guardian look;
	look.colour = {255, 0, 0};
	const auto rgba = Panel("no such folder").floor_line(b, look, 400, 8); // 50 pixels a metre.
	auto pixel = [&](double x, double z) { return &rgba[(size_t(200 + z * 50) * 400 + size_t(200 + x * 50)) * 4]; };
	CHECK(pixel(0, -2)[0] > 100); // Ahead, in the upper half.
	CHECK(pixel(0, -2)[2] == 0);
	CHECK(pixel(1, 0)[3] > 100);
	CHECK(pixel(0, 2)[3] == 0);
	CHECK(pixel(0, 0)[3] < 60); // Hardly tinted inside.
}

TEST_CASE("A guided recording gives time to get ready for each step but the first")
{
	CHECK((moment(0).step == 0 && moment(0).counts && moment(0).left == 20));
	CHECK((moment(19.9).step == 0 && moment(19.9).counts && moment(19.9).left == 1));
	CHECK((moment(20).step == 1 && !moment(20).counts && moment(20).left == 5));
	CHECK((moment(25).step == 1 && moment(25).counts && moment(25).left == 20));
	// The headset comes off the head for the eighth.
	CHECK((moment(170).step == 7 && !moment(170).counts && moment(170).left == 10));
	CHECK((moment(180).step == 7 && moment(180).counts));
	const Moment last = moment(kGuidedSeconds - 0.1);
	CHECK((kGuidedSeconds == 225 && last.step == 8 && last.counts && last.left == 1));
}

TEST_CASE("Disk space is shown as Windows shows it")
{
	CHECK(gigabytes(17'000'000'000) == "15.8 GB");
	CHECK(gigabytes(kFreeNeeds) == "11.0 GB");
	CHECK(gigabytes(312'000'000'000) == "291 GB");
}

TEST_CASE("The list of values to try out is read with care")
{
	std::istringstream file("blend\t0.10\t0.00\t0.50\t0.02\t0\tBlending (s)\r\n"
	                        "forearms\t0\t0\t1\t1\t1\tForearms\n"
	                        "blend\t1\t0\t2\t1\t0\tTwice\n"
	                        "short\t1\t0\n"
	                        "nostep\t1\t0\t2\t0\t0\tNo step\n"
	                        "outside\t9\t0\t2\t1\t0\tOutside\n"
	                        "word\tnan\t0\t2\t1\t0\tNot a number\n");
	const auto list = tune_list(file);
	REQUIRE(list.size() == 2);
	const Tunable &blend = list[0];
	CHECK(blend.label == "Blending (s)");
	CHECK_FALSE(blend.is_switch());
	CHECK(blend.text(0.1) == "0.10");
	double value = blend.normal;
	for (int i = 0; i < 100; i++)
		value = blend.stepped(value, 1);
	CHECK(value == 0.5);
	for (int i = 0; i < 20; i++)
		value = blend.stepped(value, -1);
	CHECK(blend.is_normal(value));
	CHECK(blend.stepped(0.11, 1) == Catch::Approx(0.12));
	CHECK(blend.stepped(0.11, -1) == Catch::Approx(0.10));
	CHECK(list[1].is_switch());
	CHECK(list[1].restarts);
}

TEST_CASE("Values to try out reach the driver only with Apply, and its answer is shown")
{
	using State = TuneAnswer::State;
	const auto folder = std::filesystem::temp_directory_path() / ("rifts-tune-" + std::to_string(std::random_device{}()));
	std::filesystem::create_directories(folder);
	auto text = [&](const char *name) {
		std::ifstream file(folder / name);
		return std::string(std::istreambuf_iterator<char>(file), {});
	};
	auto put = [&](const char *name, const std::string &words) { std::ofstream(folder / name) << words; };
	const TuneFiles files(folder);
	CHECK(files.read() == Tuning{});
	CHECK_FALSE(files.comes_back());
	put("rift-s-tune-list.txt", "a\t5\t0\t10\t1\t0\tA\nb\t0.5\t0\t1\t0.1\t1\tB\n");
	Tuning t = files.read();
	REQUIRE(t.list.size() == 2);
	const Tunable a = t.list[0], b = t.list[1];
	CHECK(t.value(a) == 5);
	CHECK_FALSE(t.can_apply());

	// Changes wait, also over an end of the menu.
	t.set(a, 7);
	CHECK((t.waiting() == 1 && t.can_apply() && !t.restarts()));
	REQUIRE(files.remember(t, true));
	CHECK(text("rift-s-tune.conf").empty());
	CHECK(files.comes_back());
	CHECK(files.read() == t);
	REQUIRE(files.apply(t));
	CHECK(text("rift-s-tune.conf") == "apply=1\na=7\n");
	CHECK((t.waiting() == 0 && t.state() == State::Applying && !t.can_apply() && !t.late));

	put("rift-s-tune-status.txt", "apply=1\nstate=ready\nuse.a=7\nuse.b=0.5\n");
	files.look(t);
	CHECK((t.state() == State::Ready && t.unusual() == 1 && t.words().second));

	// The other set. Its values wait for Apply too, and dropping them goes back to the one in use.
	t.active = 1;
	CHECK(t.waits(a));
	t.set(b, 0.7);
	CHECK((t.waiting() == 2 && t.restarts() && t.in_use(a) == 7 && !t.words().second));
	Tuning dropped = t;
	dropped.drop();
	CHECK((dropped.active == 0 && dropped.waiting() == 0 && dropped.value(a) == 7));
	REQUIRE(files.apply(t));
	CHECK(text("rift-s-tune.conf") == "apply=2\nb=0.7\n");
	CHECK(t.state() == State::Applying); // The answer is still the one to the first.
	put("rift-s-tune-status.txt", "apply=2\nstate=restarting\nuse.a=5\nuse.b=0.7\n");
	files.look(t);
	CHECK(t.state() == State::Restarting);
	t.set(a, 6);
	CHECK((t.waiting() == 1 && !t.can_apply()));
	t.set(a, 5);
	CHECK(files.read() == t);

	// It fails, and the driver has the values before again, whether or not it has put them into the file.
	for (const char *conf : {"apply=2\nb=0.7\n", "apply=2\na=7\n"}) {
		put("rift-s-tune-status.txt", "apply=2\nstate=failed\nreason=Why.\nuse.a=7\nuse.b=0.5\n");
		put("rift-s-tune.conf", conf);
		files.look(t);
		CHECK((t.state() == State::Failed && t.driver.reason == "Why." && t.waiting() == 2 && t.can_apply()));
		dropped = t;
		dropped.drop();
		CHECK((dropped.waiting() == 0 && dropped.value(a) == 7 && dropped.value(b) == 0.5));
	}

	// No answer.
	REQUIRE(files.apply(t));
	CHECK(t.apply == 3);
	std::filesystem::last_write_time(folder / "rift-s-tune.conf",
	                                 std::filesystem::file_time_type::clock::now() - std::chrono::seconds(6));
	files.look(t);
	CHECK((t.late && !t.words().second));
	t.sets[1].clear();
	CHECK(t.can_apply());

	// Values from before there was Apply. A newer driver has other limits and has dropped a value.
	std::filesystem::remove(folder / "rift-s-tune-status.txt");
	put("rift-s-tune-menu.txt", "set=1\npage=0\nopen=0\nother.a=2\n");
	put("rift-s-tune.conf", "a=9\nb=0.7\nc\n");
	t = files.read();
	CHECK((t.changed() == 0 && t.unusual() == 0 && t.waiting() == 0 && t.words().second));
	put("rift-s-tune-list.txt", "a\t5\t0\t6\t1\t0\tA\n");
	put("rift-s-tune.conf", "apply=4\na=9\nb=0.7\nc\n");
	put("rift-s-tune-menu.txt", "set=0\napplied=0\n1.a=9\n1.b=0.7\n2.a=2\n");
	t = files.read();
	CHECK((t.value(t.list[0]) == 6 && t.changed() == 1 && t.waiting() == 0));
	CHECK(t.text() == "set 1: a=6");
	t.active = 1;
	CHECK((t.value(t.list[0]) == 2 && t.waiting() == 1));
	std::filesystem::remove_all(folder);
}
