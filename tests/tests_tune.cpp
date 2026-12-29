// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"

#include "util/u_time.h"
#include "util/u_tune.h"
#include "rift_s_menu_tune.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

namespace {

struct Files
{
	std::filesystem::path dir = std::filesystem::temp_directory_path() / "rift-s-tune-test";
	std::string path = dir.string();
	int64_t now = U_TIME_1S_IN_NS;

	Files()
	{
		std::filesystem::remove_all(dir);
		std::filesystem::create_directories(dir);
	}
	~Files() { std::filesystem::remove_all(dir); }
	void
	wish(const char *text)
	{
		std::ofstream(dir / "rift-s-tune.conf") << text;
	}
	std::string
	read(const char *name)
	{
		std::ifstream file(dir / name);
		std::stringstream text;
		text << file.rdbuf();
		return "\n" + text.str();
	}
	bool
	status(const char *line)
	{
		return read("rift-s-tune-status.txt").find(std::string("\n") + line + "\n") != std::string::npos;
	}
	void
	poll()
	{
		u_tune_poll(path.c_str(), now += U_TIME_1S_IN_NS);
	}
	void
	start()
	{
		u_tune_load(path.c_str());
	}
};

} // namespace

TEST_CASE("Nothing changes until Apply, and then all at once")
{
	Files f;
	u_tune_set_normal(U_TUNE_IPD_MM, 63);
	const uint32_t before = u_tune_generation(), restarts = u_tune_restart_generation();
	f.start();
	f.poll();
	CHECK(f.status("apply=0"));
	CHECK(f.status("state=ready"));
	CHECK(f.status("use.ipd_mm=63"));
	CHECK(u_tune_generation() == before);
	CHECK(u_tune_on(U_TUNE_BLEND));

	// As written before there was Apply.
	f.wish("blend=0\n");
	f.poll();
	CHECK(u_tune_on(U_TUNE_BLEND));

	f.wish("apply=1\nblend=0\nipd_mm=65.5\r\nhead_filter=1\nnonsense\nunknown=4\nblend_ms=much\n");
	f.poll();
	CHECK_FALSE(u_tune_on(U_TUNE_BLEND));
	CHECK(u_tune_on(U_TUNE_HEAD_FILTER));
	CHECK(u_tune_get(U_TUNE_IPD_MM) == 65.5f);
	CHECK(u_tune_get(U_TUNE_BLEND_MS) == 50);
	CHECK(u_tune_generation() == before + 1);
	CHECK(u_tune_restart_generation() == restarts);
	CHECK(f.status("apply=1"));
	CHECK(f.status("state=ready"));
	CHECK(f.status("use.blend=0"));

	f.wish("apply=1\nblend=1\n");
	f.poll();
	CHECK_FALSE(u_tune_on(U_TUNE_BLEND));
	std::filesystem::remove(f.dir / "rift-s-tune.conf"); // While a menu replaces it.
	f.poll();
	CHECK_FALSE(u_tune_on(U_TUNE_BLEND));

	// Not again before half a second has passed.
	f.wish("apply=2\n");
	u_tune_poll(f.path.c_str(), f.now + 100 * U_TIME_1MS_IN_NS);
	CHECK_FALSE(u_tune_on(U_TUNE_BLEND));
	f.poll();
	CHECK(u_tune_on(U_TUNE_BLEND));
	CHECK(u_tune_get(U_TUNE_IPD_MM) == 63);
}

TEST_CASE("Head tracking starts again once for each Apply")
{
	Files f;
	f.start();
	uint32_t restarts = u_tune_restart_generation();
	f.wish("apply=5\npicture_time_ms=-7\nsensor_z_mm=-900\n");
	f.poll();
	CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == -7);
	CHECK(u_tune_get(U_TUNE_SENSOR_Z_MM) == -60);
	CHECK(u_tune_restart_generation() == restarts + 1);
	CHECK(f.status("state=restarting"));

	// The next wish waits until this one is answered. An answer to an earlier restart says nothing.
	f.wish("apply=6\npicture_time_ms=-8\n");
	u_tune_report(restarts, U_TUNE_SETTLED);
	f.poll();
	f.poll();
	CHECK(u_tune_restart_generation() == restarts + 1);
	CHECK(f.status("apply=5"));
	CHECK(f.status("state=restarting"));
	u_tune_report(restarts + 1, U_TUNE_SETTLED);
	f.poll();
	CHECK(f.status("state=ready"));
	f.poll();
	CHECK(f.status("apply=6"));
	CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == -8);
	CHECK(u_tune_restart_generation() == restarts + 2);
	u_tune_report(restarts + 2, U_TUNE_SETTLED);
	f.poll();

	SECTION("Values that don't settle go, and the last good ones come back")
	{
		f.wish("apply=7\npicture_time_ms=20\nblend=0\n");
		f.poll();
		u_tune_report(restarts + 3, U_TUNE_NOT_SETTLED);
		f.poll();
		CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == -8);
		CHECK(u_tune_on(U_TUNE_BLEND));
		CHECK(u_tune_restart_generation() == restarts + 4);
		CHECK(f.status("state=restarting"));
		CHECK(f.read("rift-s-tune.conf") == "\napply=7\npicture_time_ms=-8\n");
		const bool settled = GENERATE(true, false);
		u_tune_report(restarts + 4, settled ? U_TUNE_SETTLED : U_TUNE_NOT_SETTLED);
		f.poll();
		f.poll();
		CHECK(f.status("apply=7"));
		CHECK(f.status("state=failed"));
		CHECK(f.read("rift-s-tune-status.txt").find("\nreason=") != std::string::npos);
		CHECK(f.status("use.picture_time_ms=-8"));
		CHECK(u_tune_restart_generation() == restarts + 4);
	}
	SECTION("The headset leaving meanwhile says nothing about the values")
	{
		f.wish("apply=7\npicture_time_ms=20\nblend=0\n");
		f.poll();
		u_tune_report(restarts + 3, U_TUNE_INTERRUPTED);
		f.poll();
		CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == 20);
		CHECK_FALSE(u_tune_on(U_TUNE_BLEND));
		CHECK(u_tune_restart_generation() == restarts + 3);
		CHECK((f.status("apply=7") && f.status("state=ready")));
		CHECK(f.read("rift-s-tune.conf").find("picture_time_ms=20") != std::string::npos);
		// Nor do starts that find no headset.
		f.start();
		f.start();
		CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == 20);
		f.wish("apply=8\npicture_time_ms=-20\n");
		f.poll();
		u_tune_report(u_tune_restart_generation(), U_TUNE_NOT_SETTLED);
		f.poll();
		CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == 20);
		u_tune_report(u_tune_restart_generation(), U_TUNE_SETTLED);
		f.poll();
	}
	SECTION("The next start has the last values, and doesn't start twice for them")
	{
		f.start();
		f.poll();
		CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == -8);
		CHECK(u_tune_restart_generation() == restarts + 2);
		CHECK(f.status("state=ready"));
	}
	SECTION("After an end before they settled, the next starts have the last good ones")
	{
		f.wish("apply=7\npicture_time_ms=20\n");
		f.poll();
		CHECK(f.status("state=restarting"));
		for (int i = 0; i < 2; i++) {
			f.start();
			CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == -8);
			CHECK(f.status("use.picture_time_ms=-8"));
		}
	}
	f.wish("");
	f.start(); // All normal for the next test.
	CHECK(u_tune_get(U_TUNE_PICTURE_TIME_MS) == 0);
}

TEST_CASE("The list for the menu")
{
	Files f;
	u_tune_set_normal(U_TUNE_IPD_MM, 63);
	REQUIRE(u_tune_write_list(f.path.c_str()));
	std::ifstream list(f.dir / "rift-s-tune-list.txt");
	int lines = 0;
	for (std::string line; std::getline(list, line); lines++) {
		CHECK(std::count(line.begin(), line.end(), '\t') == 6);
		CHECK(line.size() - line.rfind('\t') - 1 <= 32);
		if (line.rfind("ipd_mm", 0) == 0)
			CHECK(line == "ipd_mm\t63\t55\t73\t0.5\t0\tEye distance (mm)");
	}
	CHECK(lines == U_TUNE_COUNT);
	list.close(); // Windows deletes no open file.
	CHECK(f.status("use.ipd_mm=63"));
}

TEST_CASE("The page of the menu and the driver understand each other")
{
	using namespace rift_s::menu;
	Files f;
	f.start();
	REQUIRE(u_tune_write_list(f.path.c_str()));
	const TuneFiles files(f.dir);
	Tuning t = files.read();
	REQUIRE(t.list.size() == U_TUNE_COUNT);
	CHECK((t.state() == TuneAnswer::State::Ready && t.unusual() == 0 && t.waiting() == 0));
	auto of = [&](enum u_tune_id id) {
		return *std::find_if(t.list.begin(), t.list.end(), [&](const Tunable &o) { return o.name == u_tune_name(id); });
	};
	auto look = [&] {
		f.poll();
		files.look(t);
	};
	const Tunable eyes = of(U_TUNE_EYES_UP_MM), sensor = of(U_TUNE_SENSOR_Y_MM);

	t.set(eyes, -5);
	REQUIRE(files.apply(t));
	CHECK(t.state() == TuneAnswer::State::Applying);
	look();
	CHECK((t.state() == TuneAnswer::State::Ready && t.in_use(eyes) == -5 && t.waiting() == 0));

	t.set(sensor, 20);
	const uint32_t restarts = u_tune_restart_generation();
	REQUIRE(files.apply(t));
	look();
	CHECK((t.state() == TuneAnswer::State::Restarting && u_tune_get(U_TUNE_SENSOR_Y_MM) == 20));
	const bool settled = GENERATE(true, false);
	u_tune_report(restarts + 1, settled ? U_TUNE_SETTLED : U_TUNE_NOT_SETTLED);
	look();
	if (settled) {
		CHECK((t.state() == TuneAnswer::State::Ready && t.in_use(sensor) == 20 && t.words().second));
	} else {
		CHECK((t.state() == TuneAnswer::State::Restarting && t.in_use(sensor) == 0));
		u_tune_report(restarts + 2, U_TUNE_SETTLED);
		look();
		CHECK((t.state() == TuneAnswer::State::Failed && t.waits(sensor) && !t.waits(eyes) && t.can_apply()));
		CHECK(t.words().first.starts_with("Head tracking did not find your room"));
	}

	// All normal again. The menu that opens next sees the same.
	t.sets[size_t(t.active)].clear();
	REQUIRE(files.apply(t));
	look();
	if (t.state() == TuneAnswer::State::Restarting) {
		u_tune_report(u_tune_restart_generation(), U_TUNE_SETTLED);
		look();
	}
	CHECK((t.state() == TuneAnswer::State::Ready && t.unusual() == 0));
	CHECK(files.read() == t);
}

TEST_CASE("The menu can switch the headset's own log on, at once")
{
	Files f;
	f.start();
	CHECK_FALSE(u_tune_on(U_TUNE_HEADSET_LOG));
	REQUIRE(u_tune_write_list(f.path.c_str()));
	std::ifstream file(f.dir / "rift-s-tune-list.txt");
	const auto list = rift_s::menu::tune_list(file);
	REQUIRE(list.size() == U_TUNE_COUNT);
	const auto &log = list.back();
	CHECK(log.name == "headset_log");
	CHECK(log.is_switch());
	CHECK(log.normal == 0);
	CHECK_FALSE(log.restarts);
	const uint32_t restarts = u_tune_restart_generation();
	f.wish("apply=1\nheadset_log=1\n");
	f.poll();
	CHECK(u_tune_on(U_TUNE_HEADSET_LOG));
	CHECK(u_tune_restart_generation() == restarts);
	f.start(); // And it stays on.
	CHECK(u_tune_on(U_TUNE_HEADSET_LOG));
}
