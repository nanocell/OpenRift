// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"

#include "math/m_api.h"
#include "math/m_vec3.h"
#include "tracking/t_head_filter.hpp"

#include <cmath>
#include <functional>
#include <random>
#include <vector>

using xrt::auxiliary::tracking::HeadFilter;
using Eigen::Quaterniond;
using Eigen::Vector3d;

static constexpr timepoint_ns MS = U_TIME_1MS_IN_NS;
static constexpr timepoint_ns START = 1000 * MS;
static constexpr int IMU_MS = 2;
static constexpr int PICTURE_MS = 34;
static constexpr xrt_vec3 GRAVITY = {0, 0, -MATH_GRAVITY_M_S2};

static double
yaw_at(double t, double size)
{
	return size * 0.3 * std::sin(1.9 * t);
}

//! A head that sways by about @p size times 10 cm and turns along.
static Vector3d
position_at(double t, double size)
{
	return size * Vector3d(0.10 * std::sin(1.3 * t), 0.06 * std::sin(2.1 * t + 1), 0.04 * std::sin(1.7 * t + 2));
}

static Quaterniond
turn_at(double t, double size)
{
	return Quaterniond(Eigen::AngleAxisd(yaw_at(t, size), Vector3d::UnitZ()) *
	                   Eigen::AngleAxisd(0.5, Vector3d::UnitX()));
}

struct Run
{
	double raw_speed = 0;  //!< How fast the tracker's error moves, mm/s
	double speed = 0;      //!< How fast the filter's error moves, mm/s
	double raw_mm = 0;     //!< Typical error of the tracker
	double mm = 0;         //!< Typical error of the filter
	double longest_mm = 0; //!< Longest error of the filter in the second half
	int followed = 0;
	HeadFilter filter{};
};

//! Errors of the tracker as measured: tremble, and a slide of 3 mm that snaps back about every 0.7 s.
static Run
run(double size, std::function<Vector3d(double)> tracker_error, double seconds = 40)
{
	std::mt19937 random(3);
	std::normal_distribution<double> normal(0, 1);
	auto noise = [&](double s) { return Vector3d(normal(random) * s, normal(random) * s, normal(random) * s); };
	const Vector3d gyro_bias(0.002, -0.001, 0.003);
	const Vector3d accel_bias(0.03, 0.08, -0.02);
	const double h = 1e-3;

	Run out;
	std::vector<HeadFilter::Imu> imu;
	Vector3d last_error = Vector3d::Zero(), last_raw = Vector3d::Zero();
	int count = 0;
	for (int ms = 0; ms < seconds * 1000; ms += IMU_MS) {
		// A sample tells what happened over the interval that it ends.
		double t = (ms - IMU_MS / 2.0) / 1000.0;
		Quaterniond q = turn_at(t, size);
		Quaterniond dq = turn_at(t - h, size).conjugate() * turn_at(t + h, size);
		Vector3d gyro = 2 * dq.vec() / (2 * h) + gyro_bias + noise(0.002);
		Vector3d a =
		    (position_at(t + h, size) - 2 * position_at(t, size) + position_at(t - h, size)) / (h * h);
		Vector3d accel = q.conjugate() * (a + Vector3d(0, 0, MATH_GRAVITY_M_S2)) + accel_bias + noise(0.05);
		imu.push_back({START + ms * MS,
		               {(float)gyro.x(), (float)gyro.y(), (float)gyro.z()},
		               {(float)accel.x(), (float)accel.y(), (float)accel.z()}});
		if (ms % PICTURE_MS != 0) {
			continue;
		}

		double now = ms / 1000.0;
		Vector3d p = position_at(now, size);
		Vector3d raw = tracker_error(now) + noise(0.0005);
		Vector3d v = (position_at(now + h, size) - position_at(now - h, size)) / (2 * h) + noise(0.01);
		Quaterniond r = turn_at(now, size);
		xrt_space_relation rel{};
		rel.relation_flags = XRT_SPACE_RELATION_BITMASK_ALL;
		rel.pose.orientation = {(float)r.x(), (float)r.y(), (float)r.z(), (float)r.w()};
		rel.pose.position = {(float)(p + raw).x(), (float)(p + raw).y(), (float)(p + raw).z()};
		rel.linear_velocity = {(float)v.x(), (float)v.y(), (float)v.z()};
		auto result = out.filter.sample(START + ms * MS, imu.data(), imu.size(), GRAVITY, &rel);
		imu.clear();
		out.followed += result == HeadFilter::Result::FOLLOWED;

		Vector3d error = Vector3d(rel.pose.position.x, rel.pose.position.y, rel.pose.position.z) - p;
		if (now > seconds / 2) {
			out.raw_speed += (raw - last_raw).norm() / PICTURE_MS * 1e6;
			out.speed += (error - last_error).norm() / PICTURE_MS * 1e6;
			out.raw_mm += raw.norm() * 1e3;
			out.mm += error.norm() * 1e3;
			out.longest_mm = std::max(out.longest_mm, error.norm() * 1e3);
			count++;
		}
		last_error = error;
		last_raw = raw;
	}
	out.raw_speed /= count;
	out.speed /= count;
	out.raw_mm /= count;
	out.mm /= count;
	INFO("raw speed " << out.raw_speed << " mm/s, filtered " << out.speed << ", raw " << out.raw_mm << " mm, filtered "
	                  << out.mm << ", longest " << out.longest_mm);
	CHECK(out.speed > 0);
	return out;
}

static Vector3d
slide(double t)
{
	return Vector3d(0.0025, 0.001, 0.0015) * (std::fmod(t, 0.7) / 0.7 - 0.5);
}

TEST_CASE("Tremble and slides of the tracker hardly move a quiet head")
{
	Run r = run(0.2, slide);
	CAPTURE(r.raw_speed, r.speed, r.raw_mm, r.mm, r.longest_mm);
	CHECK(r.speed < r.raw_speed / 5);
	CHECK(r.mm < r.raw_mm);
	CHECK(r.longest_mm < 3);
	CHECK(r.followed == 0);

	// It has learned the sensor's errors, the one across the view best.
	CHECK(r.filter.gyro_bias().x == Catch::Approx(0.002).margin(0.001));
	CHECK(r.filter.gyro_bias().y == Catch::Approx(-0.001).margin(0.001));
}

TEST_CASE("A head in motion is steadied without lagging behind")
{
	Run r = run(3, slide);
	CAPTURE(r.raw_speed, r.speed, r.raw_mm, r.mm, r.longest_mm);
	CHECK(r.speed < r.raw_speed / 2);
	CHECK(r.longest_mm < 5);
	CHECK(r.followed == 0);
}

TEST_CASE("A lasting correction is followed within a second or two")
{
	// 15 mm, as when the tracker finds its map again: too small to take at once.
	Run r = run(0.2, [](double t) { return Vector3d(t < 18 ? 0.015 : 0, 0, 0); });
	CAPTURE(r.raw_mm, r.mm, r.longest_mm);
	CHECK(r.longest_mm < 4);
}

TEST_CASE("A large correction is taken at once, and the sensor's errors are kept")
{
	Run r = run(0.2, [](double t) { return Vector3d(t < 30 ? 0 : 0.2, 0, 0); });
	CHECK(r.followed == 1);
	CHECK(r.filter.gyro_bias().x == Catch::Approx(0.002).margin(0.001));
}

TEST_CASE("Without motion sensor samples the tracker's pose is passed on")
{
	HeadFilter f;
	xrt_space_relation rel{};
	rel.pose = XRT_POSE_IDENTITY;
	CHECK(f.sample(START, nullptr, 0, GRAVITY, &rel) == HeadFilter::Result::STARTED);
	rel.pose.position.x = 0.01f;
	CHECK(f.sample(START + 33 * MS, nullptr, 0, GRAVITY, &rel) == HeadFilter::Result::STARTED);
	CHECK(rel.pose.position.x == 0.01f);

	// A long gap starts again too.
	HeadFilter::Imu late{START + 2000 * MS, {}, {0, 0, (float)MATH_GRAVITY_M_S2}};
	rel.pose.position.x = 0.02f;
	CHECK(f.sample(START + 2000 * MS, &late, 1, GRAVITY, &rel) == HeadFilter::Result::STARTED);
	CHECK(rel.pose.position.x == 0.02f);
}
