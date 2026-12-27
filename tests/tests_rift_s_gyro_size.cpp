// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tests of what is learned about the size of the gyroscope's values.
 */
#include "rift_s/rift_s_gyro_size.h"

#include "util/u_time.h"

#include "catch_amalgamated.hpp"

#include <cmath>
#include <filesystem>
#include <memory>
#include <random>

#include <Eigen/Geometry>

using Catch::Approx;

namespace {

constexpr int64_t kMs = 1000000;

struct Head
{
	double turning = 1; //!< How much it turns
	Eigen::Quaterniond
	at(double t) const
	{
		const Eigen::Vector3d v = Eigen::Vector3d(0.5 * std::sin(1.9 * t), 0.7 * std::sin(1.3 * t + 1),
		                                          0.3 * std::sin(2.3 * t + 2)) *
		                          turning;
		return Eigen::Quaterniond(Eigen::AngleAxisd(v.norm() + 1e-15, v.normalized()));
	}
	Eigen::Vector3d
	rate(double t) const
	{
		const Eigen::AngleAxisd d(at(t - 1e-4).conjugate() * at(t + 1e-4));
		return d.axis() * d.angle() / 2e-4;
	}
};

struct Run
{
	std::unique_ptr<rift_s_gyro_size> g = std::make_unique<rift_s_gyro_size>();
	Head head;
	double size = 0.007, later_ms = 0.6, pose_error_deg = 0.02;
	Eigen::Vector3d constant{0.007, 0.014, -0.0035};
	std::mt19937 random{1};
	int64_t ms = 1000;
	int wrong_every = 0, poses = 0;

	void
	go(double seconds)
	{
		std::normal_distribution<double> n;
		for (int64_t end = ms + int64_t(seconds * 1000); ms < end; ms++) {
			Eigen::Vector3d w = head.rate(ms / 1000.0) / (1 + size) + constant;
			for (int i = 0; i < 3; i++) {
				w[i] += 0.002 * n(random);
			}
			xrt_vec3 v = {float(w.x()), float(w.y()), float(w.z())};
			rift_s_gyro_size_imu(g.get(), ms * kMs, &v);
			if (ms % 33 != 0) {
				continue;
			}
			// A pose comes 60 ms after its picture, in a frame of its own.
			const int64_t taken = ms - 60;
			Eigen::Vector3d e(n(random), n(random), n(random));
			e *= pose_error_deg * M_PI / 180;
			if (wrong_every > 0 && ++poses % wrong_every == 0) {
				e.x() += 0.05;
			}
			const Eigen::Quaterniond q = Eigen::Quaterniond(Eigen::AngleAxisd(0.8, Eigen::Vector3d(1, 2, 3).normalized())) *
			                             head.at((taken + later_ms) / 1000.0) *
			                             Eigen::Quaterniond(1, e.x() / 2, e.y() / 2, e.z() / 2).normalized();
			xrt_quat o = {float(q.x()), float(q.y()), float(q.z()), float(q.w())};
			rift_s_gyro_size_pose(g.get(), taken * kMs, &o);
		}
	}
};

} // namespace

TEST_CASE("The size of the gyroscope is learned within a minute of looking around")
{
	Run r;
	rift_s_gyro_size_init(r.g.get(), 0, 0.01f);
	r.go(60);
	CHECK(r.g->learned == Approx(0.007).margin(0.0004));
	CHECK(r.g->sure < RIFT_S_GYRO_SIZE_SURE_ENOUGH);
	CHECK(std::abs(r.g->learned - 0.007) < 2 * r.g->sure);
	CHECK(r.g->later_s == Approx(0.0006).margin(0.0002));
	CHECK(r.g->now == Approx(0.007).margin(0.0006));
	CHECK(r.g->refused < 5);
}

TEST_CASE("A right gyroscope stays as it is")
{
	Run r;
	r.size = 0;
	rift_s_gyro_size_init(r.g.get(), 0, 0.01f);
	r.go(60);
	CHECK(std::abs(r.g->now) < 0.0005);
}

TEST_CASE("Nothing is changed while the head keeps still")
{
	Run r;
	r.head.turning = 0.01;
	rift_s_gyro_size_init(r.g.get(), 0, 0.01f);
	r.go(120);
	CHECK(r.g->sure > RIFT_S_GYRO_SIZE_SURE_ENOUGH);
	CHECK(r.g->now == 0);
}

TEST_CASE("What is learned follows the temperature, never in a jump")
{
	Run r;
	r.size = 0.004;
	rift_s_gyro_size_init(r.g.get(), 0.004f, 0.0003f);
	CHECK(r.g->now == Approx(0.004));
	r.go(30);
	r.size = 0.007;
	float before = r.g->now;
	for (int i = 0; i < 300; i++) {
		r.go(1);
		REQUIRE(std::abs(r.g->now - before) < 0.0006f);
		before = r.g->now;
	}
	CHECK(r.g->now == Approx(0.007).margin(0.0006));
}

TEST_CASE("Poses that jump are left out")
{
	Run r;
	r.wrong_every = 37;
	rift_s_gyro_size_init(r.g.get(), 0, 0.01f);
	r.go(90);
	CHECK(r.g->learned == Approx(0.007).margin(0.0007));
	CHECK(r.g->refused > 0);
}

TEST_CASE("A gap in the samples or a new start of head tracking does no harm")
{
	Run r;
	rift_s_gyro_size_init(r.g.get(), 0, 0.01f);
	for (int i = 0; i < 12; i++) {
		r.go(5);
		r.ms += 700;
		rift_s_gyro_size_lost(r.g.get());
	}
	CHECK(r.g->learned == Approx(0.007).margin(0.0006));
	CHECK(r.g->refused < 5);
}

TEST_CASE("The size is kept for the next session")
{
	const std::string path = (std::filesystem::temp_directory_path() / "openrift-test-gyro-size.txt").string();
	float learned = 0, sure = 0;
	REQUIRE(rift_s_gyro_size_save(path.c_str(), 0.00712f, 0.0002f));
	REQUIRE(rift_s_gyro_size_load(path.c_str(), &learned, &sure));
	CHECK(learned == Approx(0.00712f));
	CHECK(sure == Approx(0.0002f));
	REQUIRE(rift_s_gyro_size_save(path.c_str(), 0.3f, 0.0002f));
	CHECK_FALSE(rift_s_gyro_size_load(path.c_str(), &learned, &sure));
	std::filesystem::remove(path);
	CHECK_FALSE(rift_s_gyro_size_load(path.c_str(), &learned, &sure));
}
