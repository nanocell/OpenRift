// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"

#include "math/m_api.h"
#include "math/m_vec3.h"
#include "tracking/t_pose_blend.h"

#include <cmath>
#include <random>

static constexpr timepoint_ns MS = U_TIME_1MS_IN_NS;

static xrt_space_relation
relation(xrt_vec3 position, xrt_vec3 velocity = {}, float yaw = 0, xrt_vec3 angular_velocity = {})
{
	xrt_space_relation r{};
	r.relation_flags = XRT_SPACE_RELATION_BITMASK_ALL;
	const xrt_vec3 up = {0, 1, 0};
	math_quat_from_angle_vector(yaw, &up, &r.pose.orientation);
	r.pose.position = position;
	r.linear_velocity = velocity;
	r.angular_velocity = angular_velocity;
	return r;
}

static float
yaw_of(const xrt_space_relation &r)
{
	return 2 * std::atan2(r.pose.orientation.y, r.pose.orientation.w);
}

TEST_CASE("A small correction starts where the view was and fades in")
{
	t_pose_blend b{};
	auto before = relation({0.002f, 0, 0}, {0.01f, 0, 0}, 0.004f);
	auto after = relation({0, 0, 0}, {0, 0, 0}, 0);
	t_pose_blend_update(&b, &before, &after, 1000 * MS);

	auto shown = after;
	t_pose_blend_apply(&b, 1000 * MS, &shown);
	CHECK(shown.pose.position.x == Catch::Approx(0.002f).margin(1e-6));
	CHECK(shown.linear_velocity.x == Catch::Approx(0.01f).margin(1e-6));
	CHECK(yaw_of(shown) == Catch::Approx(0.004f).margin(1e-5));

	// The reported velocity is the slope of the reported position.
	auto a = after, c = after, d = after;
	t_pose_blend_apply(&b, 1040 * MS, &a);
	t_pose_blend_apply(&b, 1041 * MS, &c);
	t_pose_blend_apply(&b, 1042 * MS, &d);
	CHECK((d.pose.position.x - a.pose.position.x) / 0.002f == Catch::Approx(c.linear_velocity.x).margin(2e-4));

	auto later = after;
	t_pose_blend_apply(&b, 1500 * MS, &later);
	CHECK(std::abs(later.pose.position.x) < 5e-5f);
	CHECK(std::abs(yaw_of(later)) < 5e-5f);
}

TEST_CASE("Orientations slightly off unit length still blend")
{
	t_pose_blend b{};
	auto before = relation({0.002f, 0, 0}, {}, 0.3f);
	auto after = relation({0, 0, 0}, {}, 0.3f);
	for (auto *r : {&before, &after}) {
		r->pose.orientation.w *= 1.0003f;
		r->pose.orientation.y *= 1.0003f;
	}
	t_pose_blend_update(&b, &before, &after, 1000 * MS);
	REQUIRE(b.active);
	auto shown = after;
	t_pose_blend_apply(&b, 1000 * MS, &shown);
	CHECK(shown.pose.position.x == Catch::Approx(0.002f).margin(1e-6));
}

TEST_CASE("Motion that both predictions agree on is not delayed")
{
	t_pose_blend b{};
	for (int i = 1; i < 60; i++) {
		timepoint_ns ts = i * 33 * MS;
		float x = 1.5f * ts / 1e9f;
		auto same = relation({x, 0, 0}, {1.5f, 0, 0}, 0.1f * i, {0, 3, 0});
		t_pose_blend_update(&b, &same, &same, ts);
		auto shown = same;
		t_pose_blend_apply(&b, ts + 10 * MS, &shown);
		CHECK(shown.pose.position.x == Catch::Approx(x).margin(1e-6));
		CHECK(yaw_of(shown) == Catch::Approx(yaw_of(same)).margin(1e-5));
	}
}

TEST_CASE("A tracker that found its place again is shown at once")
{
	t_pose_blend b{};
	auto after = relation({0, 0, 0});
	auto far = relation({0.05f, 0, 0});
	auto turned = relation({0, 0, 0}, {}, 0.1f);
	auto near = relation({0.002f, 0, 0});
	for (auto &before : {far, turned}) {
		t_pose_blend_update(&b, &near, &after, 1000 * MS);
		REQUIRE(b.active);
		t_pose_blend_update(&b, &before, &after, 1033 * MS);
		auto shown = after;
		t_pose_blend_apply(&b, 1034 * MS, &shown);
		CHECK(shown.pose.position.x == 0);
		CHECK(yaw_of(shown) == Catch::Approx(0).margin(1e-6));
	}
}

TEST_CASE("Corrections never add up to more than the limit, and bad input is dropped")
{
	t_pose_blend b{};
	auto after = relation({0, 0, 0});
	auto before = relation({0.02f, 0, 0});
	for (int i = 0; i < 200; i++) {
		t_pose_blend_update(&b, &before, &after, (1000 + i * 2) * MS);
		auto shown = after;
		t_pose_blend_apply(&b, (1000 + i * 2) * MS, &shown);
		CHECK(std::abs(shown.pose.position.x) <= 0.0301f);
	}
	auto bad = relation({NAN, 0, 0});
	t_pose_blend_update(&b, &before, &after, 2000 * MS);
	t_pose_blend_update(&b, &bad, &after, 2033 * MS);
	CHECK_FALSE(b.active);
	auto fast = relation({0.01f, 0, 0}, {INFINITY, 0, 0});
	t_pose_blend_update(&b, &fast, &after, 2066 * MS);
	CHECK_FALSE(b.active);
}

TEST_CASE("A still head trembles far less")
{
	// Samples 24 times a second with independent errors, seen by a 500 Hz reader.
	std::mt19937 random(7);
	std::normal_distribution<float> noise(0.0f, 0.001f);
	t_pose_blend b{};
	xrt_space_relation current = relation({0, 0, 0});
	double raw = 0, shown = 0;
	float last_raw = 0, last_shown = 0;
	timepoint_ns next = 0;
	for (timepoint_ns ts = 0; ts < 20000 * MS; ts += 2 * MS) {
		if (ts >= next) {
			auto sample = relation({noise(random), 0, 0});
			if (ts > 0) {
				t_pose_blend_update(&b, &current, &sample, ts);
			}
			current = sample;
			next += 41 * MS;
		}
		auto out = current;
		t_pose_blend_apply(&b, ts, &out);
		if (ts > 0) {
			raw += std::pow(current.pose.position.x - last_raw, 2);
			shown += std::pow(out.pose.position.x - last_shown, 2);
		}
		last_raw = current.pose.position.x;
		last_shown = out.pose.position.x;
	}
	CHECK(std::sqrt(shown) < 0.15 * std::sqrt(raw));
}
