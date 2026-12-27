// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"

#include "rift_s/rift_s_picture_times.h"
#include "rift_s/rift_s_tracking_status.h"

#include <filesystem>
#include <fstream>
#include <sstream>

static std::string
written(const rift_s_tracking_status &s)
{
	const auto dir = std::filesystem::temp_directory_path() / "rift-s-tracking-status-test";
	std::filesystem::create_directories(dir);
	REQUIRE(rift_s_tracking_status_write(&s, dir.string().c_str()));
	std::ifstream file(dir / "rift-s-tracking-status.txt");
	std::stringstream text;
	text << "\n" << file.rdbuf();
	file.close();
	std::filesystem::remove_all(dir);
	return text.str();
}

static bool
has(const std::string &text, const std::string &line)
{
	return text.find("\n" + line + "\n") != std::string::npos;
}

TEST_CASE("What isn't known yet is a dash in the tracking status")
{
	rift_s_tracking_status s;
	rift_s_tracking_status_init(&s);
	const auto text = written(s);
	for (const char *line : {"updated=0", "angles=-", "camera.0.turn_deg=-", "camera.4.error_after_px=-", "missing=-",
	                         "picture_ms=-", "corrections_per_min=-", "points=-/-/-/-/-", "light=-", "room=-"}) {
		CAPTURE(line);
		CHECK(has(text, line));
	}
}

TEST_CASE("The tracking status says what is known")
{
	rift_s_tracking_status s;
	rift_s_tracking_status_init(&s);
	s.updated_s = 1798000000;
	s.angles = "learning";
	s.missing = "down";
	s.room = "found";
	s.cameras[2] = {0.61f, 0.05f, 1234, 1.9f, 0.4f};
	s.picture_ms = 54.6f;
	s.left_out_per_min = 0;
	s.points[0] = 88.4f;
	s.light = 0;
	const auto text = written(s);
	for (const char *line : {"updated=1798000000", "angles=learning", "camera.2.turn_deg=0.61", "camera.2.views=1234",
	                         "camera.2.error_before_px=1.90", "missing=down", "picture_ms=55", "left_out_per_min=0",
	                         "points=88/-/-/-/-", "light=0", "room=found"}) {
		CAPTURE(line);
		CHECK(has(text, line));
	}
}

TEST_CASE("Light goes from the cameras' limit to more than they need")
{
	CHECK(rift_s_tracking_status_light(9000, 255, 100, 9000 * 255) == 0);
	CHECK(rift_s_tracking_status_light(10, 10, 100, 9000 * 255) == 100);
	const float a = rift_s_tracking_status_light(4500, 255, 100, 9000 * 255);
	const float b = rift_s_tracking_status_light(2250, 255, 100, 9000 * 255);
	CHECK(a > 0);
	CHECK(b == Catch::Approx(2 * a));
	CHECK(std::isnan(rift_s_tracking_status_light(0, 0, 100, 9000 * 255)));
}

TEST_CASE("Head tracking's time for each picture and the ones that it leaves out")
{
	const timepoint_ns ms = U_TIME_1MS_IN_NS;
	rift_s_picture_times p{};
	CHECK(rift_s_picture_times_ms(&p, 0.95) == 0);

	// 100 pictures, five of them slow. Pictures have an exact time, not the one that they were given at.
	for (int i = 0; i < 100; i++) {
		const timepoint_ns picture = i * 33 * ms, given = picture + 20 * ms;
		rift_s_picture_times_given(&p, picture, given);
		rift_s_picture_times_arrived(&p, picture, given + (i % 20 == 0 ? 30 : 7) * ms + ms / 2);
	}
	CHECK(p.count == 100);
	CHECK(p.left_out == 0);
	CHECK(rift_s_picture_times_ms(&p, 0.5) == 8);
	CHECK(rift_s_picture_times_ms(&p, 0.95) == 8);
	CHECK(rift_s_picture_times_ms(&p, 0.96) == 30.5);
	CHECK(p.max_ms == 30.5);

	// The second of three was dropped for the third
	rift_s_picture_times_reset(&p);
	for (int i = 0; i < 3; i++)
		rift_s_picture_times_given(&p, (1000 + i) * 33 * ms, (1000 + i) * 33 * ms);
	rift_s_picture_times_arrived(&p, 1000 * 33 * ms, 1003 * 33 * ms);
	CHECK(p.left_out == 0);
	rift_s_picture_times_arrived(&p, 1002 * 33 * ms, 1003 * 33 * ms);
	CHECK(p.left_out == 1);
	CHECK(p.count == 2);
	CHECK(p.waiting_count == 0);

	// Head tracking that doesn't answer, and then very late
	for (int i = 0; i < 40; i++)
		rift_s_picture_times_given(&p, (2000 + i) * 33 * ms, (2000 + i) * 33 * ms);
	CHECK(p.waiting_count == RIFT_S_PICTURES_WAITING);
	CHECK(p.left_out == 25);
	rift_s_picture_times_arrived(&p, 2039 * 33 * ms, 2100 * 33 * ms);
	CHECK(p.left_out == 40);
	CHECK(p.max_ms == 61 * 33);
	CHECK(rift_s_picture_times_ms(&p, 1) == p.max_ms);
}
