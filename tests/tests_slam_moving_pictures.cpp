// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tests of finding screens whose picture moves with the head.
 */
#include "tracking/t_slam_moving_pictures.hpp"

#include "catch_amalgamated.hpp"

#include <cmath>
#include <functional>
#include <random>

using namespace xrt::auxiliary::tracking::slam;
using Catch::Approx;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace {

struct Room
{
	t_slam_calibration calibration{};
	std::vector<Vector3d> wall, screen;
	MovingPictures finder;
	std::mt19937 random{3};
	double fps = 30, t = 0;
	int first_masked = -1;

	//! How the picture on the screen moves, for a movement of the head.
	std::function<Vector3d(const Vector3d &head)> shown = [](const Vector3d &h) { return Vector3d(-3 * h.x(), -3 * h.y(), 0); };
	//! What head tracking makes of the head's place.
	std::function<Vector3d(double)> slip = [](double) { return Vector3d(0, 0, 0); };
	std::function<double(double)> heading = [](double) { return 0.0; };

	Room()
	{
		calibration.cam_count = 3;
		for (int i = 0; i < 3; i++) {
			auto &c = calibration.cams[i];
			c.base.image_size_pixels = {640, 480};
			c.base.intrinsics[0][0] = c.base.intrinsics[1][1] = 280;
			c.base.intrinsics[0][2] = 320, c.base.intrinsics[1][2] = 240;
			c.base.distortion_model = T_DISTORTION_FISHEYE_KB4;
			c.base.kb4.k1 = 0.02;
			c.has_fisheye62 = true;
			c.fisheye62[0] = 0.02, c.fisheye62[6] = 0.001;
			for (int k = 0; k < 4; k++) {
				c.T_imu_cam.v[k * 5] = 1;
			}
			c.T_imu_cam.v[12] = i == 0 ? 0.055f : i == 1 ? -0.055f : 0;
			if (i == 2) { // To the side
				Eigen::Matrix3f m(Eigen::AngleAxisf(1.6f, Eigen::Vector3f::UnitY()));
				for (int k = 0; k < 9; k++) {
					c.T_imu_cam.v[(k / 3) * 4 + k % 3] = m(k % 3, k / 3);
				}
			}
		}
		std::uniform_real_distribution<double> u(-1, 1);
		for (int i = 0; i < 150; i++) {
			wall.push_back({2.0 * u(random), 1.3 * u(random), 2.4 + 0.4 * u(random)});
		}
		for (int i = 0; i < 60; i++) {
			screen.push_back({0.5 + 0.5 * u(random), 0.2 + 0.28 * u(random), 1.7});
		}
		finder.calibration(calibration, true);
	}

	Vector3d
	head(double time) const
	{
		return {0.06 * std::sin(3 * time), 0.03 * std::sin(2.1 * time), 0.02 * std::sin(1.3 * time)};
	}
	Quaterniond
	turned(double time) const
	{
		return Quaterniond(Eigen::AngleAxisd(0.2 * std::sin(1.7 * time), Vector3d(0.2, 1, 0.1).normalized()));
	}
	bool
	project(uint32_t camera, const Vector3d &x, const Vector3d &p, const Quaterniond &q, float *px, float *py) const
	{
		const auto &c = calibration.cams[camera];
		Eigen::Matrix3d m;
		for (int k = 0; k < 9; k++) {
			m(k % 3, k / 3) = c.T_imu_cam.v[(k / 3) * 4 + k % 3];
		}
		const Vector3d l = m.transpose() * (q.conjugate() * (x - p) - Vector3d(c.T_imu_cam.v[12], 0, 0));
		const double r = std::hypot(l.x(), l.y()), a = std::atan2(r, l.z()), u = l.x() / r * a, v = l.y() / r * a, t2 = a * a;
		*px = float(280 * (u * (1 + 0.02 * t2) + 0.002 * u * v) + 320);
		*py = float(280 * (v * (1 + 0.02 * t2) + 0.001 * (t2 + 2 * v * v)) + 240);
		return a < 1.3 && *px > 0 && *py > 0 && *px < 640 && *py < 480;
	}

	void
	run(double seconds, bool masked = false)
	{
		std::normal_distribution<float> noise(0, 0.15f);
		for (const double end = t + seconds; t < end; t += 1 / fps) {
			const int64_t ts = 1000000000 + int64_t(t * 1e9);
			const Vector3d h = head(t);
			const Quaterniond q = turned(t);
			std::vector<openrift_slam_point> points;
			for (size_t i = 0; i < wall.size() + screen.size(); i++) {
				const bool on_screen = i >= wall.size();
				const Vector3d x = on_screen ? screen[i - wall.size()] + shown(h) : wall[i];
				for (uint32_t c = 0; c < 3; c++) {
					openrift_slam_point p{uint32_t(i), c, 0, 0, 0, 0, 0};
					if (!project(c, x, h, q, &p.x, &p.y)) {
						continue;
					}
					if (masked) {
						const auto m = finder.mask(ts, c);
						if (m && p.x > m->x && p.x < m->x + m->w && p.y > m->y && p.y < m->y + m->h) {
							continue;
						}
					}
					p.x += noise(random), p.y += noise(random);
					points.push_back(p);
				}
			}
			const Vector3d said = h + slip(t);
			xrt_space_relation rel{};
			const Quaterniond qs = Quaterniond(Eigen::AngleAxisd(heading(t), Vector3d::UnitY())) * q;
			rel.pose.orientation = {float(qs.x()), float(qs.y()), float(qs.z()), float(qs.w())};
			rel.pose.position = {float(said.x()), float(said.y()), float(said.z())};
			finder.picture(ts, rel, points.data(), uint32_t(points.size()));
		}
	}
};

} // namespace

TEST_CASE("A screen whose picture moves with the head is found and masked")
{
	Room r;
	r.run(4);
	const auto a = r.finder.area();
	REQUIRE(a.has_value());
	CHECK(a->flat);
	CHECK(a->middle.x() == Approx(0.5).margin(0.2));
	CHECK(a->middle.y() == Approx(0.2).margin(0.1));
	CHECK(a->middle.z() == Approx(1.7).margin(0.05));

	// All of it, in both front cameras, now and a bit later while the head turns on.
	const int64_t ts = 1000000000 + int64_t(r.t * 1e9);
	for (uint32_t c : {0u, 1u}) {
		const auto m = r.finder.mask(ts, c);
		REQUIRE(m.has_value());
		CHECK(m->w * m->h < 0.4 * 640 * 480);
		int in = 0, all = 0;
		for (const auto &x : r.screen) {
			float px, py;
			if (r.project(c, x, r.head(r.t), r.turned(r.t), &px, &py)) {
				all++;
				in += px > m->x && px < m->x + m->w && py > m->y && py < m->y + m->h;
			}
		}
		CHECK(in >= 0.95 * all);
	}

	// It stays masked although nothing is seen of it any more, and when its picture stands still.
	r.run(60, true);
	CHECK(r.finder.area().has_value());
	r.shown = [](const Vector3d &) { return Vector3d(0, 0, 0); };
	r.run(30, true);
	CHECK(r.finder.area().has_value());

	r.finder.clear();
	CHECK_FALSE(r.finder.area().has_value());
}

TEST_CASE("A screen of which only a part is seen is found too")
{
	Room r;
	for (auto &x : r.screen) {
		x.x() += 1.6; // Its larger part is outside of the front cameras' common view most of the time.
	}
	r.run(8);
	REQUIRE(r.finder.area().has_value());
	CHECK(r.finder.area()->middle.x() > 1.5);
}

TEST_CASE("Nothing is masked in a room that stands still")
{
	Room r;
	r.shown = [](const Vector3d &) { return Vector3d(0, 0, 0); };
	r.run(20);
	CHECK_FALSE(r.finder.area().has_value());
}

TEST_CASE("A slip of head tracking itself doesn't make the room a moving picture")
{
	Room r;
	r.shown = [](const Vector3d &) { return Vector3d(0, 0, 0); };
	r.slip = [](double t) { return Vector3d(0.1 * t, 0, 0); };
	r.run(10);
	CHECK_FALSE(r.finder.area().has_value());
}

TEST_CASE("A slip after a good time doesn't mask a wall")
{
	for (double seconds : {0.05, 0.5, 2.0, 6.0}) {
		INFO("over " << seconds << " s");
		Room r;
		// A flat wall and little else, so that what moves would look like a screen.
		for (auto &x : r.wall) {
			x.z() = 2;
		}
		r.shown = [](const Vector3d &) { return Vector3d(0, 0, 0); };
		r.run(5);
		r.slip = [&](double t) -> Vector3d { return Vector3d(0.17, 0.05, 0) * std::clamp((t - 5) / seconds, 0.0, 1.0); };
		for (int i = 0; i < 40; i++) {
			r.run(0.25);
			REQUIRE_FALSE(r.finder.area().has_value());
		}
	}
}

TEST_CASE("A turned view of head tracking doesn't mask what is near or far")
{
	Room r;
	r.shown = [](const Vector3d &) { return Vector3d(0, 0, 0); };
	r.run(5);
	// The heading runs away while the head turns, so far points move most.
	r.heading = [](double t) { return 0.06 * std::min(1.0, (t - 5) / 2); };
	for (int i = 0; i < 40; i++) {
		r.run(0.25);
		REQUIRE_FALSE(r.finder.area().has_value());
	}
}

TEST_CASE("Somebody who walks by is left out only for a moment")
{
	Room r;
	std::uniform_real_distribution<double> u(-1, 1);
	for (auto &x : r.screen) {
		x += Vector3d(0, 0, 0.15 * u(r.random));
	}
	r.shown = [&](const Vector3d &) { return Vector3d(0.15 * r.t, 0, 0); };
	r.run(5);
	r.shown = [](const Vector3d &) { return Vector3d(0.75, 0, 0); };
	r.run(15);
	CHECK_FALSE(r.finder.area().has_value());
}

TEST_CASE("Nothing is masked for a headset with other lenses")
{
	Room r;
	r.calibration.cams[0].has_fisheye62 = false;
	r.calibration.cams[0].base.distortion_model = T_DISTORTION_OPENCV_RADTAN_8;
	r.finder.calibration(r.calibration, true);
	r.run(4);
	CHECK_FALSE(r.finder.mask(1000000000 + int64_t(r.t * 1e9), 0).has_value());
}
