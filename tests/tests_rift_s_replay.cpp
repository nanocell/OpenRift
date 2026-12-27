// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What a replay of a recording measures.
 */
#include "catch_amalgamated.hpp"

#include "xrt/xrt_config_os.h"
#ifdef XRT_OS_WINDOWS
#include "os/os_time.h" // windows.h
#endif

#include "rift_s_replay_measures.hpp"

#include <fstream>

using namespace rift_s::replay;

namespace {
//! The headset turns and moves 300 mm a second, except from @p down to @p up, in seconds.
Results
on_the_table(double down, double up)
{
	Recording recording;
	std::vector<Tracked> poses;
	auto moves = [&](double t) { return t < down || t > up; };
	for (int i = 0; i <= 45000; i++) {
		const double t = i / 1000.0;
		recording.imu.push_back({int64_t(i) * 1'000'000 + 1, Vec3(0, 0, 9.81), Vec3(moves(t) ? 0.5 : 0.01, 0, 0)});
	}
	for (int i = 0; i < 1340; i++) {
		Tracked p;
		const double t = i / 30.0;
		p.t = int64_t(t * 1e9) + 1000;
		p.step = t < 5 ? 7 : t < 25 ? 8 : 9;
		p.world_from_imu.p.x() = moves(t) ? 0.3 * std::abs(t - (t < down ? down : up)) : 0.001 * (i % 2);
		poses.push_back(p);
	}
	return judge(recording, poses);
}
} // namespace

TEST_CASE("Only a headset that lies on the table is measured there")
{
	Results r = on_the_table(8, 35);
	CHECK(find(r, "step8_table_seconds") == Catch::Approx(16).margin(0.2)); // 1 s to come to rest
	CHECK(find(r, "step8_table_largest_mm") <= 1.001);
	CHECK(find(r, "step9_table_seconds") == Catch::Approx(9).margin(0.2)); // Picked up again after 10 s
	CHECK(find(r, "step9_table_largest_mm") <= 1.001);
	CHECK(find(r, "step9_table_from_step8_mm") <= 1.001);

	r = on_the_table(3, 100);
	CHECK(find(r, "step8_table_seconds") == Catch::Approx(20).margin(0.2));
	CHECK(find(r, "step9_table_largest_mm") <= 1.001);

	r = on_the_table(200, 201); // Never there
	CHECK(find(r, "step8_table_seconds") < 0.1);
	CHECK(std::isnan(find(r, "step8_table_largest_mm")));
}

namespace {
struct Bytes : std::string
{
	template <typename T>
	void
	put(T v)
	{
		append(reinterpret_cast<const char *>(&v), sizeof(v));
	}
};

void
record(std::ofstream &out, char type, const std::string &contents)
{
	Bytes head;
	head.put(type), head.put(uint32_t(contents.size()));
	out << head << contents;
}
} // namespace

TEST_CASE("A recording tells the values of the tuning page")
{
	const fs::path path = fs::temp_directory_path() / "rift-s-replay-test.bin";
	{
		std::ofstream out(path, std::ios::binary);
		out.write("RSHT\1\0\0\0", 8);
		for (int i = 0; i < kCameras; i++) {
			Bytes c;
			c.put(uint8_t(i)), c.put(int32_t(640)), c.put(int32_t(480)), c.put(int32_t(0));
			for (int k = 0; k < 18; k++)
				c.put(0.0);
			for (int k = 0; k < 16; k++)
				c.put(k % 5 == 0 ? 1.0f : k == 12 ? 0.5f : 0.0f);
			c.put(30.0);
			record(out, 'C', c);
			if (i == 2) {
				Bytes lens;
				lens.put(uint8_t(i));
				for (int k = 0; k < 8; k++)
					lens.put(k / 8.0);
				record(out, 'L', lens);
			}
		}
		record(out, 'J', std::string(296, '\0'));
		Bytes sample;
		sample.put(int64_t(5)), sample.append(24, '\0');
		record(out, 'I', sample);
		for (const char *text : {"blend=1\nblend_ms=50\n", "blend=1\nblend_ms=80\n", "blend=1\nblend_ms=80\n"}) {
			Bytes values;
			values.put(int64_t(7));
			values += text;
			record(out, 'T', values);
		}
	}
	Recording r = read_recording(path, 0);
	fs::remove(path);
	CHECK_FALSE(r.cameras[1].exact);
	REQUIRE(r.cameras[2].exact);
	CHECK((*r.cameras[2].exact)[7] == 7 / 8.0);
	REQUIRE(r.tuning.size() == 2);
	CHECK(r.tuning[0].first == 7);
	CHECK(r.tuning[0].second == "blend=1 blend_ms=50");
	CHECK(r.tuning[1].second == "blend_ms=80");

	move_sensor(r, Vec3(-0.005, 0.02, -0.025));
	for (const Camera &c : r.cameras)
		CHECK((c.imu_from_camera.p - Vec3(0.495, 0.02, -0.025)).norm() < 1e-6);
}

TEST_CASE("The exact lens of a file is used in both directions")
{
	const fs::path path = fs::temp_directory_path() / "rift-s-replay-lenses.txt";
	std::vector<Camera> cameras(kCameras);
	for (Camera &c : cameras)
		c.fx = c.fy = 190, c.cx = 320, c.cy = 240;
	auto write = [&](int count, const char *end) {
		std::ofstream out(path);
		out << "# made up\n\n";
		for (int i = 0; i < count; i++)
			out << i << " 0.28 0.04 -0.22 0.16 -0.055 0.008 0.0006 -0.0013" << end << "\n";
	};
	write(5, "");
	read_lenses(path, cameras);
	const Camera &c = cameras[4];
	REQUIRE(c.exact);

	// k1 to k6 for the angle, then p1 along x and p2 along y, as the lens model of the controllers' tracking has it.
	const double a = 0.5, s = a * a;
	const double r = a * (1 + s * (0.28 + s * (0.04 + s * (-0.22 + s * (0.16 + s * (-0.055 + s * 0.008))))));
	const Eigen::Vector2d p = c.project(Vec3(std::sin(a), 0, std::cos(a)));
	CHECK(p.x() == Catch::Approx(320 + 190 * (r * (1 + 2 * 0.0006 * r) + 0.0006 * r * r)).epsilon(1e-12));
	CHECK(p.y() == Catch::Approx(240 - 190 * 0.0013 * r * r).epsilon(1e-12));

	for (double x = 40; x <= 600; x += 40)
		for (double y = 20; y <= 460; y += 40) {
			const Vec3 v = c.unproject(x, y);
			CHECK(v.norm() == Catch::Approx(1));
			CHECK((c.project(v) - Eigen::Vector2d(x, y)).norm() < 1e-6);
		}
	CHECK((c.project(Vec3::UnitZ()) - Eigen::Vector2d(320, 240)).norm() < 1e-9);

	write(4, "");
	CHECK_THROWS(read_lenses(path, cameras)); // One is missing
	write(5, " 1");
	CHECK_THROWS(read_lenses(path, cameras)); // Too many numbers
	fs::remove(path);
}
