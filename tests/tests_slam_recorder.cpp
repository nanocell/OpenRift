// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"

#include "tracking/t_slam_recorder.hpp"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>

using namespace xrt::auxiliary::tracking::slam;

struct Record
{
	char type;
	std::vector<uint8_t> bytes;

	template <typename T>
	T
	at(size_t offset) const
	{
		T v;
		REQUIRE(offset + sizeof(T) <= bytes.size());
		std::memcpy(&v, bytes.data() + offset, sizeof(T));
		return v;
	}
};

static std::vector<Record>
read_all(const std::string &path)
{
	std::ifstream in(path, std::ios::binary);
	std::vector<char> all{std::istreambuf_iterator<char>(in), {}};
	REQUIRE(all.size() >= 8);
	CHECK(std::memcmp(all.data(), "RSHT\1\0\0\0", 8) == 0);
	std::vector<Record> out;
	size_t i = 8;
	while (i < all.size()) {
		uint32_t size;
		REQUIRE(i + 5 <= all.size());
		std::memcpy(&size, all.data() + i + 1, 4);
		REQUIRE(i + 5 + size <= all.size());
		out.push_back({all[i], {all.begin() + i + 5, all.begin() + i + 5 + size}});
		i += 5 + size;
	}
	return out;
}

static std::string
test_file(const char *name)
{
	return (std::filesystem::temp_directory_path() / name).string();
}

TEST_CASE("The recording of head tracking holds what was put in")
{
	const std::string path = test_file("openrift-test-head-tracking.bin");
	{
		auto r = SlamRecorder::open(path, 1 << 20);
		REQUIRE(r != nullptr);
		t_slam_calibration c{};
		c.cam_count = 5;
		c.cams[4].base.intrinsics[0][2] = 321.5;
		r->calibration(c);
		r->imu(7, {1, 2, 3}, {4, 5, 6});
		const openrift_slam_point points[] = {{42, 3, 100.25f, 639.5f, -0.5f, 0.25f, 0.4f},
		                                      {43, 0, 10, 20, NAN, NAN, 0}};
		openrift_slam_numbers n{{.1, .2, .3}, {.01, .02, .03}, 1, 2, points};
		xrt_pose pose = XRT_POSE_IDENTITY;
		pose.position = {1, 2, 3};
		r->picture(8, pose, {0, 0, 1}, n, true);
		r->picture(9, pose, {0, 0, 1}, n, false);
		r->started_over();
		CHECK(r->left_out() == 0);
	}
	auto all = read_all(path);
	REQUIRE(all.size() == 10);
	CHECK(all[4].type == 'C');
	CHECK(all[4].at<double>(1 + 12 + 16) == 321.5);
	CHECK(all[5].type == 'J');
	CHECK(all[6].type == 'I');
	CHECK(all[6].at<int64_t>(0) == 7);
	CHECK(all[6].at<float>(8 + 5 * 4) == 6);
	const Record &p = all[7];
	CHECK(p.type == 'P');
	CHECK(p.at<float>(8 + 6 * 4) == 3);
	CHECK(p.at<float>(8 + 10 * 4) == .1f);
	CHECK(p.at<uint8_t>(72) == 3);
	CHECK(p.at<uint16_t>(73) == 2);
	CHECK(p.at<uint32_t>(75) == 42);
	CHECK(p.at<uint8_t>(79) == 3);
	CHECK(p.at<uint16_t>(80) == 6416);
	CHECK(p.at<uint16_t>(82) == 40928);
	CHECK(p.at<int16_t>(84) == -128);
	CHECK(p.at<int16_t>(86) == 64);
	CHECK(p.at<float>(88) == .4f);
	CHECK(p.at<int16_t>(92 + 9) == INT16_MIN);
	CHECK(p.bytes.size() == 75 + 2 * 17);
	CHECK(all[8].at<uint8_t>(72) == 1);
	CHECK(all[8].bytes.size() == 75);
	CHECK(all[9].type == 'R');
	std::filesystem::remove(path);
}

TEST_CASE("The recording of head tracking stops at its size limit")
{
	const std::string path = test_file("openrift-test-head-tracking-limit.bin");
	{
		auto r = SlamRecorder::open(path, 200000);
		REQUIRE(r != nullptr);
		for (int i = 0; i < 20000; i++)
			r->imu(i, {}, {});
	}
	CHECK(std::filesystem::file_size(path) <= 200000);
	CHECK(std::filesystem::file_size(path) > 100000);
	read_all(path); // Whole records only.
	std::filesystem::remove(path);
	CHECK(SlamRecorder::open(test_file("no-such-folder") + "/x/y.bin", 1000) == nullptr);
}

TEST_CASE("A recording with pictures holds all cameras of an exposure or none")
{
	const std::string path = test_file("openrift-test-head-tracking-pictures.bin");
	std::vector<uint8_t> pixels(48 * 10);
	for (size_t i = 0; i < pixels.size(); i++)
		pixels[i] = uint8_t(i);
	SlamRecorder::Totals totals{};
	{
		auto r = SlamRecorder::open(path, 100 << 20, 400000); // Little may wait, so some can be left out.
		REQUIRE(r != nullptr);
		for (int i = 0; i < 2000; i++) {
			const int64_t step = i;
			r->extra('S', &step, sizeof(step));
			for (unsigned camera = 0; camera < 5; camera++)
				r->frame(i, camera, pixels.data(), 48, 40, 10, {{1, 2, 3, 4, uint8_t(camera)}}, 5);
		}
		totals = r->totals();
		r->close();
		r->started_over(); // Nothing after that.
	}
	CHECK(totals.pictures + totals.lost_pictures == 2000);
	CHECK(totals.pictures > 0);
	CHECK(!totals.ended);
	uint64_t frames = 0, steps = 0;
	int64_t time = -1;
	for (const Record &f : read_all(path)) {
		if (f.type == 'S') {
			steps++;
			continue;
		}
		REQUIRE(f.type == 'F');
		CHECK(f.at<uint8_t>(8) == frames % 5);
		if (frames % 5 == 0) {
			CHECK(f.at<int64_t>(0) > time);
			time = f.at<int64_t>(0);
		}
		CHECK(f.at<int64_t>(0) == time);
		CHECK(f.at<uint8_t>(13) == 1);
		CHECK(f.at<float>(14 + 8) == 3);
		CHECK(f.at<uint8_t>(30) == frames % 5);
		REQUIRE(f.bytes.size() == 31 + 400);
		CHECK(f.bytes[31 + 40] == 48); // The rows without what is between them.
		CHECK(f.bytes[31 + 399] == uint8_t(9 * 48 + 39));
		frames++;
	}
	CHECK(frames == totals.pictures * 5);
	CHECK(steps == 2000);
	std::filesystem::remove(path);
}

TEST_CASE("A recording with pictures stops between exposures at its size limit")
{
	const std::string path = test_file("openrift-test-head-tracking-pictures-limit.bin");
	const std::vector<uint8_t> pixels(400);
	{
		auto r = SlamRecorder::open(path, 50000, 1 << 20);
		REQUIRE(r != nullptr);
		for (int i = 0; i < 100; i++)
			for (unsigned camera = 0; camera < 5; camera++)
				r->frame(i, camera, pixels.data(), 40, 40, 10, {}, 5);
		CHECK(r->totals().ended);
	}
	CHECK(read_all(path).size() % 5 == 0);
	CHECK(std::filesystem::file_size(path) > 40000);
	CHECK(std::filesystem::file_size(path) <= 50000);
	std::filesystem::remove(path);
}
