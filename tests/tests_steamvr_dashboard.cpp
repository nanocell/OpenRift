// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Tests for closing SteamVR's dashboard when that opened by itself, and only then.
 */
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_dashboard.hpp"

#include "catch_amalgamated.hpp"

using std::chrono::milliseconds;
using std::chrono::seconds;

namespace {

auto quiet = [](auto...) {};

struct Room
{
	RiftSDashboardWatch watch;
	std::chrono::steady_clock::time_point now{std::chrono::hours(1)}, pressed{};
	bool open = false, setup = false, works = true, worn = true;
	uint32_t scene = 0;
	int presses = 0;

	void
	pass(milliseconds time)
	{
		for (auto end = now + time; now < end; now += milliseconds(100)) {
			const auto since = std::chrono::duration_cast<milliseconds>(now - pressed).count();
			if (watch.update(open, scene, uint32_t(since), setup ? "in room setup" : nullptr, worn, now, quiet)) {
				REQUIRE(open); // A press would open a closed one.
				presses++;
				open = !works;
			}
		}
	}
	void
	user_toggles()
	{
		pressed = now;
		open = !open;
	}
};

} // namespace

TEST_CASE("The dashboard that opens at SteamVR's start is closed once")
{
	Room r;
	r.pass(seconds(4));
	CHECK(r.presses == 0);
	r.open = true;
	r.pass(milliseconds(3900));
	CHECK(r.presses == 0); // Its page is still loading.
	r.pass(milliseconds(300));
	CHECK(r.presses == 1);
	CHECK_FALSE(r.open);
	r.pass(seconds(2));
	r.open = true; // Something else opens it.
	r.pass(seconds(60));
	CHECK(r.presses == 1);
	CHECK(r.open);
}

TEST_CASE("The dashboard may be open before anything looks")
{
	Room r;
	r.open = true;
	r.pass(seconds(5));
	CHECK(r.presses == 1);
}

TEST_CASE("The dashboard that opens after a game started is closed, for each game")
{
	Room r;
	r.pass(seconds(60));
	r.user_toggles(); // To pick the game.
	r.pass(seconds(12));
	CHECK(r.open);
	r.open = false; // SteamVR hides it.
	for (uint32_t game : {11u, 12u, 13u}) {
		r.scene = game;
		r.pass(milliseconds(1200));
		r.open = true;
		r.pass(seconds(20));
		CHECK_FALSE(r.open);
		r.open = true;
		r.pass(seconds(20));
		CHECK(r.open);
		r.open = false;
		r.scene = 0;
		r.pass(seconds(5));
	}
	CHECK(r.presses == 3);
}

TEST_CASE("The dashboard that the user opens stays open")
{
	Room r;
	SECTION("at SteamVR's start")
	{
		r.pass(seconds(4));
		r.user_toggles();
	}
	SECTION("while a game starts")
	{
		r.pass(seconds(60));
		r.scene = 11;
		r.pass(seconds(2));
		r.user_toggles();
		r.pass(milliseconds(500));
	}
	SECTION("before a game starts")
	{
		r.pass(seconds(60));
		r.user_toggles();
		r.pass(seconds(30));
		r.scene = 11;
	}
	SECTION("in the middle of a game")
	{
		r.scene = 11;
		r.pass(seconds(60));
		r.open = true;
	}
	SECTION("in room setup")
	{
		r.setup = true;
		r.pass(seconds(4));
		r.open = true;
	}
	r.pass(seconds(60));
	CHECK(r.open);
	CHECK(r.presses == 0);
}

TEST_CASE("The user is faster than the closing")
{
	Room r;
	r.pass(seconds(20));
	r.open = true;
	r.pass(milliseconds(200));
	r.user_toggles(); // Closes it, and opens it again.
	r.pass(milliseconds(100));
	r.user_toggles();
	r.pass(seconds(60));
	CHECK(r.open);
	CHECK(r.presses == 0);
}

TEST_CASE("Presses go on until SteamVR's page listens, but not for ever")
{
	Room r;
	r.works = false;
	SECTION("at SteamVR's start")
	{
		r.pass(seconds(4));
		r.open = true;
		r.pass(milliseconds(8600));
		CHECK(r.presses == 2);
		SECTION("it listens after some seconds")
		{
			r.works = true;
			r.pass(seconds(4));
			CHECK_FALSE(r.open);
			CHECK(r.presses == 3);
			r.pass(seconds(60));
			CHECK(r.presses == 3);
		}
		SECTION("the user closes it")
		{
			r.open = false;
			r.pass(seconds(60));
			CHECK(r.presses == 2);
		}
		SECTION("the user presses the button")
		{
			r.pressed = r.now;
			r.pass(seconds(60));
			CHECK(r.presses == 2);
		}
		SECTION("it never listens")
		{
			r.pass(seconds(60));
			CHECK(r.presses == 3);
		}
	}
	SECTION("after a game started")
	{
		r.pass(seconds(60));
		r.scene = 11;
		r.pass(seconds(1));
		r.open = true;
		r.pass(seconds(60));
		CHECK(r.presses == 4);
	}
}

TEST_CASE("Nothing is pressed while the headset is not worn")
{
	Room r;
	r.worn = false;
	r.pass(seconds(4));
	r.open = true;
	r.pass(seconds(60));
	CHECK(r.presses == 0);
	r.worn = true;
	r.pass(seconds(5));
	CHECK(r.presses == 1);
	CHECK_FALSE(r.open);
}

TEST_CASE("A dashboard that a press has opened is closed")
{
	Room r;
	r.works = false;
	r.pass(seconds(4));
	r.open = true;
	r.pass(milliseconds(4200));
	REQUIRE(r.presses == 1);
	r.open = false; // The user closes it with the pointer just when the press comes.
	r.pass(milliseconds(100));
	r.open = true;
	r.works = true;
	r.pass(seconds(5));
	CHECK(r.presses == 2);
	CHECK_FALSE(r.open);
	r.pass(seconds(2));
	r.open = true;
	r.pass(seconds(60));
	CHECK(r.presses == 2);
}

TEST_CASE("Closing is on until the user switches it off")
{
	const auto folder = std::filesystem::temp_directory_path() / "rifts-dashboard-test";
	std::filesystem::remove_all(folder);
	_putenv_s("LOCALAPPDATA", folder.string().c_str());
	REQUIRE(std::filesystem::path(rift_s_keep_dashboard_path()).parent_path().parent_path() == folder);
	CHECK(rift_s_closes_dashboard());
	REQUIRE(rift_s_close_dashboard(false));
	CHECK_FALSE(rift_s_closes_dashboard());
	REQUIRE(rift_s_close_dashboard(true));
	REQUIRE(rift_s_close_dashboard(true));
	CHECK(rift_s_closes_dashboard());
	std::filesystem::remove_all(folder);
}

TEST_CASE("The driver presses only when asked, briefly, and never over the user")
{
	const std::wstring name = L"Local\\rifts_dashboard_test_" + std::to_wstring(GetCurrentProcessId());
	RiftSDashboardShare ours(name), driver(name);
	REQUIRE(ours.available());
	REQUIRE(driver.available());
	RiftSDashboardButton button;
	std::chrono::steady_clock::time_point now{std::chrono::hours(1)};
	CHECK(ours.since_user_ms() == UINT32_MAX);
	CHECK_FALSE(button.update(false, driver, now, quiet));
	ours.ask_for_press();
	CHECK(button.update(false, driver, now, quiet));
	CHECK(button.update(false, driver, now + milliseconds(70), quiet));
	CHECK_FALSE(button.update(false, driver, now + milliseconds(90), quiet));
	CHECK(ours.since_user_ms() == UINT32_MAX); // It was not the user.

	ours.ask_for_press();
	Sleep(250);
	CHECK_FALSE(button.update(false, driver, now + seconds(1), quiet)); // Too old.

	CHECK(button.update(true, driver, now + seconds(2), quiet));
	CHECK(ours.since_user_ms() < 1000);
	ours.ask_for_press();
	CHECK_FALSE(button.update(false, driver, now + seconds(2), quiet));
}

TEST_CASE("A dashboard that opens again after each press is left open in the end")
{
	Room r;
	r.pass(seconds(4));
	for (int i = 0; i < 600; i++) {
		r.open = true;
		r.pass(milliseconds(100));
	}
	CHECK(r.presses > 1);
	CHECK(r.presses <= 11);
	CHECK(r.open);
}
