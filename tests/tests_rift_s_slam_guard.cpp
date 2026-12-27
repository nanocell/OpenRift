// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_world_universe.hpp"
#include "rift_s/rift_s_slam_guard.h"
#include "rift_s/rift_s_room_votes.h"
#include "math/m_api.h"
#include "math/m_vec3.h"
#include <cmath>
#include <cstring>
#include <random>

static constexpr int64_t MS = 1000 * 1000;
static constexpr int64_t FRAME = 11 * MS; // ~90 Hz pose queries

static xrt_quat
yaw_quat(float rad)
{
	xrt_quat q;
	xrt_vec3 up = {0, 1, 0};
	math_quat_from_angle_vector(rad, &up, &q);
	return q;
}

static float
yaw_of(const xrt_quat &q)
{
	xrt_vec3 fwd = {0, 0, -1};
	xrt_vec3 out;
	math_quat_rotate_vec3(&q, &fwd, &out);
	return atan2f(-out.x, -out.z);
}

static float
dist(xrt_vec3 a, xrt_vec3 b)
{
	return m_vec3_len(m_vec3_sub(a, b));
}

struct Sim
{
	rift_s_slam_guard g;
	int64_t ts = 1000 * MS;
	xrt_quat fusion = {0, 0, 0, 1};
	xrt_vec3 no_pose = {0, 0, 0};
	int resets = 0;

	Sim()
	{
		rift_s_slam_guard_init(&g);
	}

	//! One pose query; returns whether SLAM was published.
	bool
	step(bool valid, xrt_pose slam, xrt_pose *out, rift_s_slam_guard_reason *reason = nullptr)
	{
		ts += FRAME;
		rift_s_slam_guard_reason r;
		bool used = rift_s_slam_guard_update(&g, valid, &slam, ts, &fusion, &no_pose, out, &r);
		if (rift_s_slam_guard_take_reset(&g, ts)) {
			resets++;
		}
		if (reason) {
			*reason = r;
		}
		return used;
	}

	//! Feed a still pose until SLAM is trusted; returns the number of queries it took.
	int
	settle(xrt_pose slam)
	{
		xrt_pose out;
		for (int i = 1; i < 500; i++) {
			if (step(true, slam, &out)) {
				return i;
			}
		}
		return -1;
	}
};

TEST_CASE("No SLAM pose yet: eye height above the floor")
{
	// The Rift S origin already carries 1.6 m, so the tracker frame position is 0.
	xrt_vec3 p = rift_s_slam_guard_no_pose_position(1.6f);
	CHECK(p.y + 1.6f == Catch::Approx(1.6f));
	// An origin without offset gets the full height.
	CHECK(rift_s_slam_guard_no_pose_position(0.0f).y == Catch::Approx(1.6f));

	Sim s;
	s.no_pose = {0, 1.6f, 0};
	xrt_pose out;
	CHECK_FALSE(s.step(false, xrt_pose{}, &out));
	CHECK(out.position.y == Catch::Approx(1.6f));
	CHECK(s.g.state == RIFT_S_SLAM_GUARD_ACQUIRING);
}

TEST_CASE("Startup: SLAM is trusted after a consistent second, aligned onto eye height")
{
	Sim s;
	xrt_pose head = {{0, 0, 0, 1}, {0.1f, 0.02f, -0.1f}};
	int n = s.settle(head);
	CHECK(n >= RIFT_S_SLAM_GUARD_STABLE_SAMPLES);
	CHECK(n * FRAME >= RIFT_S_SLAM_GUARD_STABLE_NS);
	xrt_pose out;
	REQUIRE(s.step(true, head, &out));
	CHECK(dist(out.position, s.no_pose) < 1e-5f);
	CHECK(s.resets == 0);
	CHECK(s.g.recoveries == 0);

	// Startup junk far away is never published.
	Sim junk;
	xrt_pose far = {{0, 0, 0, 1}, {1e7f, 0, 0}};
	for (int i = 0; i < 200; i++) {
		CHECK_FALSE(junk.step(true, far, &out));
	}
}

TEST_CASE("SLAM started on a desk: the head is still at eye height, so the floor stays put")
{
	// SteamVR keeps the Room Setup floor as a fixed height in the driver frame. SLAM that started
	// with the headset on a desk sees the worn headset 0.8 m above its origin; publishing that as is
	// would lift the frame by 0.8 m against the stored floor.
	Sim s;
	s.no_pose = rift_s_slam_guard_no_pose_position(1.6f); // eye height with the 1.6 m origin offset
	xrt_pose head = {yaw_quat(0.7f), {0.2f, 0.8f, -0.3f}};
	REQUIRE(s.settle(head) > 0);
	xrt_pose out;
	REQUIRE(s.step(true, head, &out));
	CHECK(out.position.y + 1.6f == Catch::Approx(1.6f).margin(1e-5));
	// Heading continues from the 3DoF orientation shown while acquiring.
	CHECK(yaw_of(out.orientation) == Catch::Approx(yaw_of(s.fusion)).margin(1e-4));

	// Standing up by 0.3 m is followed as SLAM motion, relative to eye height.
	for (int i = 0; i < 30; i++) {
		head.position.y += 0.01f;
		REQUIRE(s.step(true, head, &out));
	}
	CHECK(out.position.y + 1.6f == Catch::Approx(1.9f).margin(1e-4));
	CHECK(s.g.divergences == 0);
}

TEST_CASE("Walking and quick head motion stay on SLAM")
{
	Sim s;
	xrt_pose head = {{0, 0, 0, 1}, {0, 0, 0}};
	REQUIRE(s.settle(head) > 0);
	xrt_pose out;
	// 4 m/s for 1 s along X, then back.
	for (int i = 0; i < 180; i++) {
		head.position.x += (i < 90 ? 1 : -1) * 4.0f * FRAME / 1e9f;
		REQUIRE(s.step(true, head, &out));
	}
	// Repeated queries at the same time are fine.
	s.ts -= FRAME;
	CHECK(s.step(true, head, &out));
	CHECK(s.g.divergences == 0);
}

TEST_CASE("Idle-headset divergence: hold the last good pose, re-init, realign without a jump")
{
	Sim s;
	xrt_pose head = {{0, 0, 0, 1}, {0.3f, 0.05f, -0.2f}};
	REQUIRE(s.settle(head) > 0);
	xrt_pose out;
	REQUIRE(s.step(true, head, &out));
	const xrt_vec3 good = out.position;

	// The reported runaway: Basalt drifts off at 8 m/s towards (18,-16,19).
	xrt_vec3 target = {18, -16, 19};
	xrt_vec3 dir = m_vec3_normalize(m_vec3_sub(target, head.position));
	xrt_pose runaway = head;
	rift_s_slam_guard_reason reason;
	bool rejected = false;
	for (int i = 0; i < 400; i++) {
		runaway.position = m_vec3_add(runaway.position, m_vec3_mul_scalar(dir, 8.0f * FRAME / 1e9f));
		bool used = s.step(true, runaway, &out, &reason);
		if (!used) {
			if (!rejected) {
				CHECK(reason == RIFT_S_SLAM_GUARD_SPEED);
			}
			rejected = true;
		}
		CHECK(dist(out.position, good) < 0.1f); // never more than one accepted step away
		CHECK(out.position.y > -0.1f);          // never underground
	}
	REQUIRE(rejected);
	CHECK(s.g.state == RIFT_S_SLAM_GUARD_DIVERGED);
	CHECK(s.g.divergences == 1);
	// One immediate re-init, then retries at most every 2 s while still diverged.
	CHECK(s.resets >= 1);
	CHECK(s.resets <= 1 + (int)(400 * FRAME / RIFT_S_SLAM_GUARD_RESET_INTERVAL_NS));

	// Fallback: 3DoF orientation continued in the SLAM heading, position held.
	const xrt_vec3 held = out.position;
	s.fusion = yaw_quat(0.3f);
	s.step(true, runaway, &out);
	CHECK(dist(out.position, held) < 1e-6f);
	CHECK(yaw_of(out.orientation) == Catch::Approx(0.3f).margin(1e-3));

	// SLAM restarts at its new origin with an arbitrary heading; it must be consistent before use.
	xrt_pose fresh = {yaw_quat(-1.2f), {0, 0, 0}};
	int n = s.settle(fresh);
	REQUIRE(n > 0);
	CHECK(n >= RIFT_S_SLAM_GUARD_STABLE_SAMPLES);
	CHECK(s.g.recoveries == 1);
	REQUIRE(s.step(true, fresh, &out));
	CHECK(dist(out.position, held) < 1e-4f);                            // no jump back to the restart origin
	CHECK(yaw_of(out.orientation) == Catch::Approx(0.3f).margin(1e-3)); // no heading jump

	// Moving 0.5 m along the new SLAM X moves 0.5 m in the old frame, rotated by the alignment.
	for (int i = 0; i < 50; i++) {
		fresh.position.x += 0.01f;
		REQUIRE(s.step(true, fresh, &out));
	}
	CHECK(dist(out.position, held) == Catch::Approx(0.5f).margin(1e-3));
	CHECK(out.position.y == Catch::Approx(held.y).margin(1e-4));
}

TEST_CASE("Rejection rules: jump, distance cap and non-finite")
{
	xrt_pose out;
	rift_s_slam_guard_reason reason;
	{
		Sim s;
		xrt_pose head = {{0, 0, 0, 1}, {0, 0, 0}};
		REQUIRE(s.settle(head) > 0);
		head.position.z += 0.6f;
		CHECK_FALSE(s.step(true, head, &out, &reason));
		CHECK(reason == RIFT_S_SLAM_GUARD_JUMP);
		CHECK(s.resets == 1);
	}
	{
		// Slow drift (1 m/s) is not a speed outlier but stops at the 5 m cap.
		Sim s;
		xrt_pose head = {{0, 0, 0, 1}, {0, 0, 0}};
		REQUIRE(s.settle(head) > 0);
		bool used = true;
		while (used) {
			head.position.x += 1.0f * FRAME / 1e9f;
			used = s.step(true, head, &out, &reason);
			REQUIRE(m_vec3_len(out.position) <= RIFT_S_SLAM_GUARD_MAX_DISTANCE_M);
		}
		CHECK(reason == RIFT_S_SLAM_GUARD_TOO_FAR);
	}
	{
		// The reported slow sink: 1 m/s straight down stops 0.3 m under the nominal floor.
		Sim s;
		s.no_pose = rift_s_slam_guard_no_pose_position(1.6f); // floor at y = -1.6 in the tracker frame
		xrt_pose head = {{0, 0, 0, 1}, {0, 0, 0}};
		REQUIRE(s.settle(head) > 0);
		bool used = true;
		while (used) {
			head.position.y -= 1.0f * FRAME / 1e9f;
			used = s.step(true, head, &out, &reason);
		}
		CHECK(reason == RIFT_S_SLAM_GUARD_HEIGHT);
		CHECK(out.position.y >= -1.6f - RIFT_S_SLAM_GUARD_BELOW_FLOOR_M);
		// Crouching to the floor is still fine.
		Sim c;
		c.no_pose = s.no_pose;
		xrt_pose crouch = {{0, 0, 0, 1}, {0, 0, 0}};
		REQUIRE(c.settle(crouch) > 0);
		for (int i = 0; i < 150; i++) {
			crouch.position.y -= 1.0f * FRAME / 1e9f;
			REQUIRE(c.step(true, crouch, &out));
		}
	}
	{
		Sim s;
		xrt_pose head = {{0, 0, 0, 1}, {0, 0, 0}};
		REQUIRE(s.settle(head) > 0);
		head.position.x = NAN;
		CHECK_FALSE(s.step(true, head, &out, &reason));
		CHECK(reason == RIFT_S_SLAM_GUARD_NOT_FINITE);
		CHECK(std::isfinite(out.position.x));
	}
}

TEST_CASE("Lost SLAM pose and user-chosen 3DoF hold without a divergence")
{
	Sim s;
	xrt_pose head = {{0, 0, 0, 1}, {0.2f, 0, 0}};
	REQUIRE(s.settle(head) > 0);
	xrt_pose out;
	head.position.x += 0.01f;
	REQUIRE(s.step(true, head, &out));
	const xrt_vec3 shown = out.position;
	rift_s_slam_guard_reason reason;
	CHECK_FALSE(s.step(false, head, &out, &reason));
	CHECK(reason == RIFT_S_SLAM_GUARD_NO_POSE);
	CHECK(s.g.divergences == 0);
	CHECK(s.resets == 0);
	CHECK(dist(out.position, shown) < 1e-5f);

	Sim u;
	REQUIRE(u.settle(head) > 0);
	rift_s_slam_guard_suspend(&u.g);
	CHECK(u.g.state == RIFT_S_SLAM_GUARD_DIVERGED);
	CHECK(u.g.divergences == 0);
	CHECK_FALSE(rift_s_slam_guard_take_reset(&u.g, u.ts));
}

TEST_CASE("Feature gate: face-down or covered cameras hold, features back re-init")
{
	rift_s_slam_feature_gate gate = {};
	int64_t ts = 0;
	auto feed = [&](int count, int frames) {
		rift_s_slam_feature_event last = RIFT_S_SLAM_FEATURES_NO_CHANGE;
		for (int i = 0; i < frames; i++) {
			ts += 33 * MS;
			rift_s_slam_feature_event e = rift_s_slam_feature_gate_update(&gate, true, count, ts);
			if (e != RIFT_S_SLAM_FEATURES_NO_CHANGE) {
				last = e;
			}
		}
		return last;
	};
	CHECK(feed(150, 30) == RIFT_S_SLAM_FEATURES_NO_CHANGE);
	// A brief dip (a hand over the cameras for 0.3 s) is ignored.
	CHECK(feed(3, 9) == RIFT_S_SLAM_FEATURES_NO_CHANGE);
	CHECK(feed(150, 5) == RIFT_S_SLAM_FEATURES_NO_CHANGE);
	CHECK_FALSE(gate.lost);
	// Face down: lost after the dwell.
	CHECK(feed(2, 30) == RIFT_S_SLAM_FEATURES_LOST);
	CHECK(gate.lost);
	// Unknown counts and repeated timestamps change nothing.
	CHECK(rift_s_slam_feature_gate_update(&gate, false, 200, ts + 10 * MS * 1000) ==
	      RIFT_S_SLAM_FEATURES_NO_CHANGE);
	CHECK(rift_s_slam_feature_gate_update(&gate, true, 200, ts) == RIFT_S_SLAM_FEATURES_NO_CHANGE);
	// Picked up again.
	CHECK(feed(120, 30) == RIFT_S_SLAM_FEATURES_RETURNED);
	CHECK_FALSE(gate.lost);
}

TEST_CASE("Feature gate: initial features finish acquisition without restarting the backend")
{
	rift_s_slam_feature_gate gate = {};
	int64_t ts = MS;
	auto feed = [&](int count, int frames) {
		rift_s_slam_feature_event last = RIFT_S_SLAM_FEATURES_NO_CHANGE;
		for (int i = 0; i < frames; ++i) {
			ts += 33 * MS;
			auto event = rift_s_slam_feature_gate_update(&gate, true, count, ts);
			if (event != RIFT_S_SLAM_FEATURES_NO_CHANGE) last = event;
		}
		return last;
	};
	// Basalt can publish zero features for longer than the dwell during initialization.
	CHECK(feed(0, 30) == RIFT_S_SLAM_FEATURES_LOST);
	CHECK(gate.lost);
	CHECK(feed(80, 30) == RIFT_S_SLAM_FEATURES_NO_CHANGE);
	CHECK_FALSE(gate.lost);
	// Once initialized, a real loss and return must still request reinitialization.
	CHECK(feed(0, 30) == RIFT_S_SLAM_FEATURES_LOST);
	CHECK(feed(80, 30) == RIFT_S_SLAM_FEATURES_RETURNED);
	CHECK_FALSE(gate.lost);
}

TEST_CASE("Source guard ignores duplicate and historical timestamps")
{
	Sim s;
	xrt_pose raw = XRT_POSE_IDENTITY, out;
	REQUIRE(s.settle(raw) > 0);
	auto before = s.g;
	xrt_pose camera_query = raw;
	camera_query.position.x += 0.04f;
	rift_s_slam_guard_reason reason;
	CHECK(rift_s_slam_guard_update(&s.g, true, &camera_query, before.good_ns - 1000000,
	                               &s.fusion, &s.no_pose, &out, &reason));
	CHECK(s.g.good_ns == before.good_ns);
	CHECK(s.g.divergences == before.divergences);
	CHECK(dist(out.position, before.good.position) < 1e-6);
}

TEST_CASE("SLAM cannot publish invalid quaternions or a gravity flip")
{
	for (auto q : {xrt_quat{0, 0, 0, 0}, xrt_quat{1, 0, 0, 0}, xrt_quat{0, 0, 0, 2}}) {
		Sim s;
		xrt_pose raw = XRT_POSE_IDENTITY, out;
		REQUIRE(s.settle(raw) > 0);
		raw.orientation = q;
		rift_s_slam_guard_reason reason;
		CHECK_FALSE(s.step(true, raw, &out, &reason));
		CHECK(reason == RIFT_S_SLAM_GUARD_TILT);
		CHECK(out.orientation.w == Catch::Approx(1));
		CHECK(s.g.state == RIFT_S_SLAM_GUARD_DIVERGED);
	}
	// A physical upside-down head has the same IMU tilt and must remain valid.
	xrt_pose inverted = {{1, 0, 0, 0}, {0, 1, 0}};
	CHECK(rift_s_slam_guard_pose_usable(&inverted, &inverted.orientation));
}

TEST_CASE("Failed room localization keeps HMD tracking in an uncalibrated universe")
{
	Sim s;
	s.no_pose = {0, 1.6f, 0};
	s.g.require_relocalization = true;
	xrt_pose raw = {yaw_quat(-0.8f), {0.4f, 0.2f, -0.3f}}, out;
	REQUIRE(s.settle(raw) > 0);
	REQUIRE(s.g.world_valid);
	CHECK_FALSE(s.g.boundary_confirmed);
	CHECK(rift_s_world_universe("relocalizing", s.ts, s.ts) == 3);
	CHECK(s.g.resets == 0);
	xrt_vec3 first = s.g.good.position;
	for (unsigned i = 0; i < 200; ++i) {
		raw.position.x += 0.002f;
		REQUIRE(s.step(true, raw, &out));
	}
	CHECK(dist(first, out.position) == Catch::Approx(0.4f).margin(1e-5));
	CHECK_FALSE(s.g.boundary_confirmed);
	CHECK(rift_s_slam_guard_query(&s.g, &raw, s.ts, &s.fusion, &s.no_pose, &out));

	// A later room match switches directly to the saved coordinates before enabling bounds.
	xrt_pose world = {yaw_quat(0.6f), {-0.7f, 1.3f, 0.3f}};
	rift_s_slam_guard_set_world(&s.g, &world);
	REQUIRE(s.step(true, raw, &out));
	xrt_pose expected;
	math_pose_transform(&world, &raw, &expected);
	CHECK(dist(out.position, expected.position) < 1e-6);
	CHECK(yaw_of(out.orientation) == Catch::Approx(-0.2f).margin(1e-6));
	CHECK_FALSE(s.g.world_transition);
	CHECK(s.g.divergences == 0);
	CHECK(rift_s_world_universe("localized", s.ts, s.ts) == 2);

	// A backend reset loses the room binding, but cannot strand a stable replacement VIO.
	s.g.reset_pending = true;
	REQUIRE(rift_s_slam_guard_take_reset(&s.g, s.ts));
	rift_s_slam_guard_suspend(&s.g);
	raw = {yaw_quat(1.2f), {-0.3f, 0.1f, 0.2f}};
	REQUIRE(s.settle(raw) > 0);
	CHECK_FALSE(s.g.boundary_confirmed);
	CHECK(rift_s_world_universe("relocalizing", s.ts, s.ts) == 3);
	xrt_pose inverse, recovered;
	math_pose_invert(&raw, &inverse);
	math_pose_transform(&expected, &inverse, &recovered);
	rift_s_slam_guard_set_world(&s.g, &recovered);
	REQUIRE(s.step(true, raw, &out));
	CHECK(dist(out.position, expected.position) < 1e-6);
	CHECK_FALSE(s.g.world_transition);
}

TEST_CASE("Room calibration is enabled only by a fresh confirmed room or explicit setup")
{
	const int64_t now = 10000000000LL;
	CHECK(rift_s_world_universe("setup", now, now) == 2);
	CHECK(rift_s_world_universe("localized", now, now) == 2);
	for (auto status : {"", "unanchored", "relocalizing", "save_failed"})
		CHECK(rift_s_world_universe(status, now, now) == 3);
	CHECK(rift_s_world_universe("localized", 0, now) == 3);
	CHECK(rift_s_world_universe("localized", now + 1, now) == 3);
	CHECK(rift_s_world_universe("localized", now - 2000000001LL, now) == 3);
	CHECK(rift_s_world_universe("localized", now - 1, now, now) == 3);
	CHECK(rift_s_world_universe("localized", now, now + 1, now) == 2);

	Sim s;
	s.no_pose = {0, 1.6f, 0};
	xrt_pose raw = XRT_POSE_IDENTITY, out;
	REQUIRE(s.settle(raw) > 0);
	s.g.require_relocalization = true;
	CHECK(rift_s_slam_guard_query(&s.g, &raw, s.ts, &s.fusion, &s.no_pose, &out));
	REQUIRE(s.step(true, raw, &out));
	CHECK_FALSE(s.g.boundary_confirmed);
	xrt_pose saved{yaw_quat(0.4f), {-0.2f, 1.6f, 0.3f}};
	rift_s_slam_guard_set_world(&s.g, &saved);
	REQUIRE(s.step(true, raw, &out));
	CHECK(dist(out.position, saved.position) < 1e-6);
	CHECK(yaw_of(out.orientation) == Catch::Approx(0.4f).margin(1e-6));
	CHECK_FALSE(s.g.world_transition);
}

TEST_CASE("A bad predicted query cannot reset or displace the world")
{
	Sim s;
	xrt_pose raw = XRT_POSE_IDENTITY, out;
	REQUIRE(s.settle(raw) > 0);
	auto before = s.g;
	raw.position.x = 30;
	CHECK_FALSE(rift_s_slam_guard_query(&s.g, &raw, s.ts + 5 * MS, &s.fusion, &s.no_pose, &out));
	CHECK(s.g.resets == before.resets);
	CHECK(s.g.good_ns == before.good_ns);
	CHECK(dist(s.g.align.position, before.align.position) < 1e-6);
}

TEST_CASE("A backend with no startup poses requests recovery within two seconds")
{
	Sim s;
	xrt_pose out;
	for (int i = 0; i < 600; ++i)
		CHECK_FALSE(s.step(false, xrt_pose{}, &out));
	CHECK(s.resets >= 2);
	CHECK(s.resets <= 3);
	CHECK(dist(out.position, s.no_pose) < 1e-6f);
}

TEST_CASE("Persistent gravity failure retries recovery and retains the world pose")
{
	Sim s;
	xrt_pose head = {yaw_quat(.4f), {.3f, .05f, -.2f}}, out;
	REQUIRE(s.settle(head) > 0);
	const xrt_pose held = s.g.good;
	xrt_vec3 axis{1, 0, 0};
	math_quat_from_angle_vector(3.14159265f, &axis, &head.orientation);
	for (int i = 0; i < 600; ++i) {
		CHECK_FALSE(s.step(true, head, &out));
		CHECK(dist(out.position, held.position) < 1e-6f);
	}
	CHECK(s.resets >= 3);
	CHECK(s.resets <= 4);
	CHECK(s.settle({yaw_quat(-1), {0, 0, 0}}) > 0);
	CHECK(dist(s.g.good.position, held.position) < 1e-5f);
}

TEST_CASE("A fresh backend gets a full recovery interval without moving the world")
{
	Sim s;
	xrt_pose head = {yaw_quat(.4f), {.3f, .05f, -.2f}}, out;
	REQUIRE(s.settle(head) > 0);
	const xrt_pose held = s.g.good;
	rift_s_slam_guard_suspend(&s.g);
	for (int i = 0; i < 250; ++i)
		CHECK_FALSE(s.step(false, xrt_pose{}, &out));
	const int resets = s.resets;
	rift_s_slam_guard_backend_started(&s.g, s.ts);
	for (int i = 0; i < 180; ++i)
		CHECK_FALSE(s.step(false, xrt_pose{}, &out));
	CHECK(s.resets == resets);
	CHECK(dist(out.position, held.position) < 1e-6f);
	for (int i = 0; i < 10; ++i)
		CHECK_FALSE(s.step(false, xrt_pose{}, &out));
	CHECK(s.resets == resets + 1);
	CHECK(dist(out.position, held.position) < 1e-6f);
}

TEST_CASE("Saved bounds are revoked on suspend or source tracking loss")
{
	Sim s;
	xrt_pose raw = {yaw_quat(.2f), {.1f, .05f, -.2f}}, out;
	REQUIRE(s.settle(raw) > 0);
	xrt_pose saved = s.g.align;
	rift_s_slam_guard_set_world(&s.g, &saved);
	REQUIRE(s.g.boundary_confirmed);
	const xrt_pose held = s.g.good;
	SECTION("Short off-head interval") { rift_s_slam_guard_suspend(&s.g); }
	SECTION("Missing source pose") { CHECK_FALSE(s.step(false, raw, &out)); }
	CHECK_FALSE(s.g.boundary_confirmed);
	CHECK_FALSE(s.g.world_transition);
	CHECK(dist(s.g.good.position, held.position) < 1e-6f);
	REQUIRE(s.settle(raw) > 0);
	CHECK_FALSE(s.g.boundary_confirmed);
	rift_s_slam_guard_set_world(&s.g, &saved);
	CHECK(s.g.boundary_confirmed);
}

TEST_CASE("A fresh visual match detects saved boundary translation and yaw drift")
{
	Sim s;
	xrt_pose raw = {yaw_quat(.2f), {.1f, .05f, -.2f}};
	REQUIRE(s.settle(raw) > 0);
	const xrt_pose saved = s.g.align;
	rift_s_slam_guard_set_world(&s.g, &saved);
	REQUIRE(s.g.boundary_confirmed);
	xrt_pose candidate = saved;
	SECTION("Near alignment remains confirmed") {
		candidate.position.x += .03f;
		CHECK(rift_s_slam_guard_verify_world(&s.g, &candidate, 3));
		CHECK(s.g.boundary_confirmed);
	}
	SECTION("Translation drift hides bounds without moving the held pose") {
		candidate.position.x += .09f;
		CHECK_FALSE(rift_s_slam_guard_verify_world(&s.g, &candidate, 3));
		CHECK_FALSE(s.g.boundary_confirmed);
	}
	SECTION("Yaw drift hides bounds") {
		candidate.orientation = yaw_quat(yaw_of(saved.orientation) + .06f);
		CHECK_FALSE(rift_s_slam_guard_verify_world(&s.g, &candidate, 3));
		CHECK_FALSE(s.g.boundary_confirmed);
	}
	CHECK(dist(s.g.align.position, saved.position) < 1e-6f);
}

TEST_CASE("Admitted SteamVR room survives alternating matching status without universe flips")
{
	RiftSWorldUniverse selection;
	const int64_t start = 10000000000LL;
	uint64_t universe = selection.update("localized", start, start,
	    " generation=6 tracking=1 world_valid=1 standby=0 paused=0 restart=0", 3);
	REQUIRE(universe == 2);
	unsigned flips = 0;
	for (int i = 1; i <= 120; ++i) {
		auto now = start + i * 500 * MS;
		auto next = selection.update(i % 2 ? "relocalizing" : "localized", now, now,
		    "generation=6 tracking=1 world_valid=1 standby=0 paused=0 restart=0", universe);
		flips += next != universe;
		universe = next;
	}
	CHECK(flips == 0);
	// Matching failure alone does not prove another room, even after a minute.
	for (int i = 121; i <= 240; ++i) {
		auto now = start + i * 500 * MS;
		universe = selection.update("relocalizing", now, now,
		    "generation=6 tracking=1 world_valid=1 paused=0", universe);
		CHECK(universe == 2);
	}
}

TEST_CASE("SteamVR room hysteresis releases real tracking or coordinate-frame loss")
{
	RiftSWorldUniverse selection;
	const int64_t start = 10000000000LL;
	const auto tracked = "generation=6 tracking=1 world_valid=1 paused=0";
	REQUIRE(selection.update("localized", start, start, tracked, 3) == 2);
	SECTION("continuous tracking loss has a five second grace") {
		CHECK(selection.update("relocalizing", start + MS, start + MS,
		    "generation=6 tracking=0 world_valid=1", 2) == 2);
		CHECK(selection.update("relocalizing", start + 5000 * MS, start + 5000 * MS,
		    "generation=6 tracking=0 world_valid=1", 2) == 2);
		CHECK(selection.update("relocalizing", start + 5001 * MS, start + 5001 * MS,
		    "generation=6 tracking=0 world_valid=1", 2) == 3);
	}
	SECTION("a brief loss followed by tracked matching misses clears the timer") {
		CHECK(selection.update("relocalizing", start + MS, start + MS,
		    "tracking=0 world_valid=1", 2) == 2);
		CHECK(selection.update("relocalizing", start + 4000 * MS, start + 4000 * MS, tracked, 2) == 2);
		CHECK(selection.update("relocalizing", start + 6000 * MS, start + 6000 * MS,
		    "tracking=0 world_valid=1", 2) == 2);
	}
	SECTION("missing and stale status eventually release bounds") {
		CHECK(selection.update("", 0, start + MS, "", 2) == 2);
		CHECK(selection.update("", 0, start + 5001 * MS, "", 2) == 3);
		CHECK(selection.update("localized", start, start + 6000 * MS, tracked, 3) == 3);
	}
	SECTION("standby and replacement frames release immediately") {
		CHECK(selection.update("localized", start + MS, start + MS, "standby=1", 2) == 3);
		CHECK(selection.update("localized", start + MS, start + MS, "generation=7", 2) == 3);
		CHECK(selection.update("relocalizing", start + MS, start + MS, "world_valid=0", 2) == 3);
		CHECK(selection.update("relocalizing", start + MS, start + MS, "alignment_changed=1", 2) == 3);
	}
}

TEST_CASE("SteamVR room admission rejects a prior runtime's status")
{
	RiftSWorldUniverse selection;
	const int64_t start = 10000000000LL;
	CHECK(selection.update("localized", start - 1, start, "tracking=1 world_valid=1 paused=0", 3) == 3);
	CHECK(selection.update("relocalizing", start + MS, start + MS, "tracking=1 world_valid=1 paused=0", 3) == 3);
	CHECK(selection.update("localized", start + 2 * MS, start + 2 * MS, "tracking=1 world_valid=1 paused=0", 3) == 2);
}

TEST_CASE("One displaced alignment vote cannot revoke saved bounds")
{
	Sim s;
	xrt_pose raw = XRT_POSE_IDENTITY;
	REQUIRE(s.settle(raw) > 0);
	xrt_pose candidate = s.g.align;
	rift_s_slam_guard_set_world(&s.g, &candidate);
	candidate.position.x += .1f;
	for (uint32_t votes = 1; votes < 3; ++votes) {
		CHECK(rift_s_slam_guard_verify_world(&s.g, &candidate, votes));
		CHECK(s.g.boundary_confirmed);
	}
	CHECK_FALSE(rift_s_slam_guard_verify_world(&s.g, &candidate, 3));
	CHECK_FALSE(s.g.boundary_confirmed);
}

TEST_CASE("Three agreeing votes correct drift smoothly and keep the bounds")
{
	Sim s;
	xrt_pose raw = XRT_POSE_IDENTITY, out;
	REQUIRE(s.settle(raw) > 0);
	xrt_pose candidate = s.g.align;
	rift_s_slam_guard_set_world(&s.g, &candidate);
	const xrt_pose before = s.g.good;
	SECTION("Drift")
	{
		candidate.position.x += .1f;
		REQUIRE_FALSE(rift_s_slam_guard_verify_world(&s.g, &candidate, 3));
		float distance, angle;
		REQUIRE(rift_s_slam_guard_correction(&s.g, &candidate, &distance, &angle));
		CHECK(std::fabs(distance - .1f) < 1e-4f);
		CHECK(angle < 1e-2f);
		REQUIRE(rift_s_slam_guard_follow_world(&s.g, &candidate));
		CHECK(s.g.boundary_confirmed);
		CHECK(s.g.room_continuous);
		float largest = 0;
		xrt_vec3 last = before.position;
		for (int i = 0; i < 500; i++) {
			REQUIRE(s.step(true, raw, &out));
			largest = std::max(largest, dist(out.position, last));
			last = out.position;
		}
		CHECK(largest < .02f);
		CHECK(std::fabs(last.x - before.position.x - .1f) < 1e-3f);
		CHECK(rift_s_slam_guard_verify_world(&s.g, &candidate, 3));
	}
	SECTION("Another place is not drift")
	{
		candidate.position.x += GENERATE(.2f, .4f, 1.f);
		CHECK_FALSE(rift_s_slam_guard_follow_world(&s.g, &candidate));
		CHECK(dist(s.g.good.position, before.position) < 1e-6f);
	}
	SECTION("Another heading is not drift")
	{
		const float half = float(M_PI) / 180 * 8 / 2;
		candidate.orientation = {0, std::sin(half), 0, std::cos(half)};
		CHECK_FALSE(rift_s_slam_guard_follow_world(&s.g, &candidate));
	}
	SECTION("Nothing to follow without tracking")
	{
		candidate.position.x += .1f;
		rift_s_slam_guard_suspend(&s.g);
		CHECK_FALSE(rift_s_slam_guard_follow_world(&s.g, &candidate));
		CHECK_FALSE(s.g.boundary_confirmed);
	}
}

TEST_CASE("Noisy recognitions of the room correct drift slowly")
{
	Sim s;
	xrt_pose raw = XRT_POSE_IDENTITY, out;
	raw.position = {.8f, 0, -.6f};
	REQUIRE(s.settle(raw) > 0);
	const xrt_pose room = s.g.align;
	rift_s_slam_guard_set_world(&s.g, &room);
	const xrt_pose before = s.g.good;
	float distance, angle;
	bool moving = true;
	//! Votes 1.3 s apart around @p truth, 3 cm off to either side in turn, every fifth one 7 cm off.
	auto play = [&](const xrt_pose &truth, int votes, float *fastest) {
		int started = 0;
		bool settled = true;
		*fastest = 0;
		for (int v = 0; v < votes; v++) {
			xrt_pose vote = truth;
			vote.position.x += v % 5 == 4 ? .07f : v % 2 ? .03f : -.03f;
			started += rift_s_slam_guard_vote_world(&s.g, &vote, s.ts, &distance, &angle);
			for (int i = 0; i < 118; i++) {
				// The head nods at up to 60 degrees a second about its position.
				xrt_vec3 last = s.g.good.position;
				xrt_quat nod = moving ? yaw_quat(DEG_TO_RAD(20) * std::sin(s.ts / 1e9 * 3)) : xrt_quat{0, 0, 0, 1};
				raw.orientation = nod;
				s.fusion = nod;
				REQUIRE(s.step(true, raw, &out));
				*fastest = std::max(*fastest, dist(out.position, last) / (FRAME / 1e9f));
				settled &= rift_s_slam_guard_room_settled(&s.g);
			}
		}
		CHECK(settled); // The user would be told that the room is not found.
		return started;
	};
	float fastest;
	SECTION("Noise alone moves nothing far")
	{
		play(room, 60, &fastest);
		CHECK(dist(s.g.good.position, before.position) < .035f);
		CHECK(fastest < .006f);
	}
	SECTION("Drift is followed below the speed that shows")
	{
		xrt_pose truth = room;
		truth.position.z += .05f;
		CHECK(play(truth, 60, &fastest) > 0);
		CHECK(std::fabs(s.g.good.position.z - before.position.z - .05f) < .016f);
		CHECK(fastest < .006f);
		CHECK(s.g.boundary_confirmed);
	}
	SECTION("The world does not move in front of a head at rest, and catches up when it moves")
	{
		xrt_pose truth = room;
		truth.position.z += .05f;
		moving = false;
		CHECK(play(truth, 30, &fastest) > 0);
		CHECK(dist(s.g.good.position, before.position) < 1e-4f);
		moving = true;
		play(truth, 60, &fastest);
		CHECK(std::fabs(s.g.good.position.z - before.position.z - .05f) < .02f);
		CHECK(fastest < .006f);
	}
	SECTION("Trembling of the tracking does not count as movement")
	{
		// The slide of the head tracking in front of a table: 0.7 mm a sample, 5 samples long, and back at once.
		xrt_pose truth = room;
		truth.position.z += .05f;
		const xrt_vec3 rest = raw.position;
		for (int v = 0; v < 30; v++) {
			rift_s_slam_guard_vote_world(&s.g, &truth, s.ts, &distance, &angle);
			for (int i = 0; i < 39; i++) {
				raw.position.y = rest.y + (i % 21 < 5 ? .0007f * (i % 21) : 0);
				s.ts += 2 * FRAME; // 30 samples a second
				REQUIRE(s.step(true, raw, &out));
			}
		}
		CHECK(dist(out.position, before.position) < .008f);
	}
	SECTION("A turn is made about the head")
	{
		// The world turned by 2 degrees about the head, which is a metre from the SLAM origin.
		xrt_pose truth = room;
		xrt_quat turn = yaw_quat(DEG_TO_RAD(2));
		xrt_vec3 arm = m_vec3_sub(room.position, before.position);
		math_quat_rotate(&turn, &room.orientation, &truth.orientation);
		math_quat_rotate_vec3(&turn, &arm, &truth.position);
		truth.position = m_vec3_add(truth.position, before.position);
		CHECK(rift_s_slam_guard_verify_world(&s.g, &truth, 3));
		for (int v = 0; v < 30; v++) {
			rift_s_slam_guard_vote_world(&s.g, &truth, s.ts, &distance, &angle);
			for (int i = 0; i < 118; i++) {
				raw.orientation = s.fusion = yaw_quat(DEG_TO_RAD(20) * std::sin(s.ts / 1e9 * 3));
				REQUIRE(s.step(true, raw, &out));
			}
		}
		raw.orientation = s.fusion = {0, 0, 0, 1};
		REQUIRE(s.step(true, raw, &out));
		CHECK(std::fabs(yaw_of(out.orientation) - yaw_of(before.orientation) - DEG_TO_RAD(2)) < DEG_TO_RAD(.55));
		CHECK(dist(out.position, before.position) < .003f);
	}
	SECTION("A large correction is over before the user is told that the room is not found")
	{
		xrt_pose truth = room;
		truth.position.x += .14f;
		REQUIRE(rift_s_slam_guard_follow_world(&s.g, &truth));
		CHECK_FALSE(rift_s_slam_guard_room_settled(&s.g));
		for (int64_t end = s.ts + 4200000000LL; s.ts < end;) REQUIRE(s.step(true, raw, &out));
		CHECK(rift_s_slam_guard_room_settled(&s.g));
		CHECK(dist(out.position, before.position) > .139f);
	}
	SECTION("Votes from before a loss of tracking are forgotten")
	{
		for (int v = 0; v < 7; v++) rift_s_slam_guard_vote_world(&s.g, &room, s.ts, &distance, &angle);
		CHECK(s.g.world_vote_count == 7);
		rift_s_slam_guard_suspend(&s.g);
		CHECK(s.g.world_vote_count == 0);
		CHECK_FALSE(rift_s_slam_guard_vote_world(&s.g, &room, s.ts, &distance, &angle));
	}
}

TEST_CASE("SteamVR room admission needs complete live tracking metadata")
{
	const int64_t start = 10000000000LL;
	for (auto details : {"", "tracking=garbage world_valid=1 paused=0",
	    "tracking=2 world_valid=1 paused=0", "tracking=1 paused=0",
	    "tracking=1 world_valid=1", "tracking=1 world_valid=1 paused=1"}) {
		RiftSWorldUniverse selection;
		CHECK(selection.update("localized", start, start, details, 3) == 3);
	}
	RiftSWorldUniverse selection;
	CHECK(selection.update("setup", start, start, "tracking=1 world_valid=1 paused=0", 3) == 2);
	CHECK(selection.update("localized", start + MS, start + MS, "restart=1", 2) == 3);
}

TEST_CASE("Continuous room recovery also handles a replacement frame without an announced reset")
{
	Sim s;
	xrt_pose raw = XRT_POSE_IDENTITY, out;
	REQUIRE(s.settle(raw) > 0);
	xrt_pose room = XRT_POSE_IDENTITY;
	room.position = {.7f, .1f, -.5f};
	rift_s_slam_guard_set_world(&s.g, &room);
	REQUIRE(s.step(true, raw, &out));
	const xrt_pose held = out;
	CHECK_FALSE(s.step(false, raw, &out));
	raw.position = {-.2f, .1f, .2f};
	raw.orientation = yaw_quat(.7f);
	REQUIRE(s.settle(raw) > 0);
	CHECK(dist(s.g.good.position, held.position) < 1e-6f);
	CHECK(yaw_of(s.g.good.orientation) == Catch::Approx(yaw_of(held.orientation)).margin(1e-6));
	// Normal source updates use exactly the existing transform operations.
	for (int i = 0; i < 100; ++i) {
		raw.position.x += .001f;
		REQUIRE(s.step(true, raw, &out));
		xrt_pose expected;
		math_quat_rotate(&s.g.align.orientation, &raw.orientation, &expected.orientation);
		math_quat_normalize(&expected.orientation);
		math_quat_rotate_vec3(&s.g.align.orientation, &raw.position, &expected.position);
		expected.position = m_vec3_add(expected.position, s.g.align.position);
		CHECK(std::memcmp(&out, &expected, sizeof(out)) == 0);
	}
	SECTION("small room correction blends after loss")
	{
		room = s.g.align;
		room.position.x += .2f;
		rift_s_slam_guard_set_world(&s.g, &room);
		CHECK(s.g.world_transition);
		CHECK(rift_s_slam_guard_verify_world(&s.g, &room, 3));
	}
	SECTION("large confirmed correction may jump")
	{
		room = s.g.align;
		room.position.x += 1;
		rift_s_slam_guard_set_world(&s.g, &room);
		CHECK_FALSE(s.g.world_transition);
	}
}

TEST_CASE("Continuous native poses retain admitted calibration through long worn reset but not standby")
{
	RiftSWorldUniverse selector;
	constexpr int64_t start = 10000000000LL;
	REQUIRE(selector.update("localized", start, start, "tracking=1 world_valid=1 paused=0 generation=1", 3) == 2);
	CHECK(selector.update("relocalizing", start + MS, start + MS,
	                      "pose_continuous=1 generation=2 world_valid=0 restart=1 tracking=0", 2) == 2);
	CHECK(selector.update("relocalizing", start + 10000 * MS, start + 10000 * MS,
	                      "pose_continuous=1 generation=3 world_valid=0 tracking=0", 2) == 2);
	CHECK(selector.update("relocalizing", start + 10001 * MS, start + 10001 * MS, "pose_continuous=1 standby=1",
	                      2) == 3);
	CHECK(selector.update("relocalizing", start + 10002 * MS, start + 10002 * MS, "pose_continuous=1", 3) == 3);
}

TEST_CASE("The room stays in use while a rested headset waits to recognise it")
{
	RiftSWorldUniverse selector;
	constexpr int64_t start = 10000000000LL;
	REQUIRE(selector.update("localized", start, start, "tracking=1 world_valid=1 paused=0 generation=1", 3) == 2);
	// Long off-head, then awake with a new tracking session.
	int64_t t = start + MS;
	REQUIRE(selector.update("localized", t, t, "standby=1 paused=1 tracking=0 world_valid=1 room_wait=1 generation=1", 2) == 2);
	for (auto details : {"standby=1 paused=1 tracking=0 world_valid=1 room_wait=1 generation=1",
	                     "standby=1 paused=1 tracking=0 world_valid=1 room_wait=1 generation=1",
	                     "standby=0 restart=1 tracking=0 world_valid=0 room_wait=1 generation=2",
	                     "standby=0 tracking=1 world_valid=1 paused=0 room_wait=1 generation=2"}) {
		t += 60000 * MS;
		CHECK(selector.update("relocalizing", t, t, details, 2) == 2);
	}
	SECTION("Recognised")
	{
		CHECK(selector.update("localized", t + MS, t + MS,
		                      "tracking=1 world_valid=1 paused=0 room_wait=0 generation=2", 2) == 2);
	}
	SECTION("Not recognised in time")
	{
		CHECK(selector.update("relocalizing", t + MS, t + MS,
		                      "tracking=1 world_valid=1 paused=0 room_wait=0 alignment_changed=1 generation=2",
		                      2) == 3);
	}
	SECTION("It never brings the room in by itself")
	{
		CHECK(selector.update("relocalizing", t + MS, t + MS,
		                      "tracking=1 world_valid=1 paused=0 room_wait=1 generation=2", 3) == 3);
	}
}

TEST_CASE("The first recognition of the room tells how everything in the guessed frame has to move")
{
	Sim s;
	xrt_pose raw = {{0, 0, 0, 1}, {0.2f, 0.1f, 0}}, out;
	REQUIRE(s.settle(raw) > 0);
	REQUIRE(s.step(true, raw, &out));
	CHECK(s.g.room_shift.count == 0);
	const xrt_pose guessed = out;
	// A controller half a metre in front of the head.
	const xrt_vec3 arm = {0, -0.3f, -0.5f};
	auto seen_from = [&](const xrt_pose &head) {
		xrt_vec3 p;
		math_quat_rotate_vec3(&head.orientation, &arm, &p);
		return m_vec3_add(p, head.position);
	};
	const xrt_vec3 before = seen_from(guessed);
	xrt_pose world = {yaw_quat(DEG_TO_RAD(150)), {0.5f, 0.3f, -0.4f}};
	rift_s_slam_guard_set_world(&s.g, &world);
	REQUIRE(s.step(true, raw, &out));
	CHECK(s.g.room_shift.count == 1);
	CHECK_FALSE(s.g.room_shift.slow);
	CHECK(s.g.room_shift.frame_since_ns == 0);
	xrt_vec3 after;
	math_quat_rotate_vec3(&s.g.room_shift.pose.orientation, &before, &after);
	after = m_vec3_add(after, s.g.room_shift.pose.position);
	CHECK(dist(after, seen_from(out)) < 1e-4f);

	SECTION("A correction in steps adds up")
	{
		world.position.x += .2f;
		rift_s_slam_guard_set_world(&s.g, &world);
		REQUIRE(s.g.world_transition);
		for (int i = 0; i < 2000 && s.g.world_transition; i++)
			REQUIRE(s.step(true, raw, &out));
		REQUIRE(s.step(true, raw, &out));
		CHECK(s.g.room_shift.count > 10);
		math_quat_rotate_vec3(&s.g.room_shift.pose.orientation, &before, &after);
		after = m_vec3_add(after, s.g.room_shift.pose.position);
		CHECK(dist(after, seen_from(out)) < 1e-3f);
	}
	SECTION("After tracking was lost a new frame begins")
	{
		const int64_t good = s.g.good_ns;
		rift_s_slam_guard_suspend(&s.g);
		CHECK(s.g.room_shift.frame_since_ns == good);
		CHECK(s.g.room_shift.count == 1);
	}
}

TEST_CASE("SteamVR starts in the saved room and leaves it only when that is not recognised in time")
{
	RiftSWorldUniverse selector;
	int64_t t = 10000000000LL;
	for (auto details : {"standby=1 paused=1 tracking=0 world_valid=0 room_wait=1 room_first=1 generation=0",
	                     "standby=0 restart=1 tracking=0 world_valid=0 room_wait=1 room_first=1 generation=1",
	                     "standby=0 tracking=1 world_valid=1 paused=0 room_wait=1 room_first=1 generation=1"}) {
		CHECK(selector.update("relocalizing", t, t, details, t == 10000000000LL ? 3 : 2) == 2);
		t += 20000 * MS;
	}
	CHECK(selector.update("localized", t, t, "tracking=1 world_valid=1 paused=0 room_wait=0 room_first=0 generation=1", 2) == 2);
	CHECK(selector.update("relocalizing", t, t,
	                      "tracking=1 world_valid=1 paused=0 room_wait=0 room_first=0 alignment_changed=1 generation=1", 2) == 3);
	CHECK(selector.update("unanchored", t, t, "tracking=1 world_valid=1 paused=0 room_first=1 generation=1", 2) == 3);
}

TEST_CASE("SteamVR stays in the saved room for as long as the island is shown before it is recognised")
{
	RiftSWorldUniverse selector;
	const int64_t t = 10000000000LL;
	const char *guess = "standby=0 restart=0 tracking=1 world_valid=1 alignment_changed=1 pose_continuous=0 paused=0 room_wait=0 "
	                    "room_first=0 room_unseen=1 worn=1 generation=1";
	auto at = [&](const char *status, const char *details, uint64_t current, bool follows) {
		return selector.update(status, t, t, details, current, follows);
	};
	CHECK(at("relocalizing", guess, 2, true) == 2);
	// Head tracking starts again.
	CHECK(at("relocalizing", "restart=1 tracking=0 world_valid=0 alignment_changed=1 room_unseen=1 worn=1 generation=2", 2, true) == 2);
	// Nobody sees it, and the island may stand still.
	CHECK(at("relocalizing", "standby=1 tracking=0 alignment_changed=1 room_unseen=1 worn=0 generation=2", 2, false) == 2);
	CHECK(at("relocalizing", guess, 3, true) == 3);
	// A game.
	CHECK(at("relocalizing", guess, 2, false) == 3);
	// The room was known before and is lost.
	CHECK(at("relocalizing", "tracking=1 world_valid=1 alignment_changed=1 paused=0 room_unseen=0 worn=1 generation=1", 2, true) == 3);
	CHECK(at("unanchored", guess, 2, true) == 3);
}

TEST_CASE("A sample that comes late does not turn the view")
{
	Sim s;
	xrt_pose out, slam = {yaw_quat(0.3f), {0, 0, 0}};
	REQUIRE(s.settle(slam) > 0);
	// Over minutes the heading of the 3DoF fusion, which has no reference, drifts away from the one that is shown.
	float drift = 0;
	for (int i = 0; i < 200; i++) {
		drift += 0.01f;
		s.fusion = yaw_quat(drift);
		REQUIRE(s.step(true, slam, &out));
	}
	const float shown = yaw_of(out.orientation);
	xrt_pose held;
	auto turned = [&](float by) {
		const xrt_quat fusion = yaw_quat(drift + by);
		rift_s_slam_guard_fallback_pose(&s.g, &fusion, &s.no_pose, &held);
		return yaw_of(held.orientation) - shown;
	};
	// The driver asks for this without telling the guard.
	CHECK(turned(0) == Catch::Approx(0).margin(1e-3));
	CHECK(turned(0.2f) == Catch::Approx(0.2f).margin(1e-3));
	SECTION("Tracking starts again in the same heading")
	{
		rift_s_slam_guard_suspend(&s.g);
		s.g.good = held; // As the tracker does while it holds the head.
		REQUIRE(s.settle({yaw_quat(-1.0f), {0, 0, 0}}) > 0);
		CHECK(yaw_of(s.g.good.orientation) - shown == Catch::Approx(0).margin(1e-3));
	}
	SECTION("Also after the room has corrected the heading")
	{
		xrt_pose room = s.g.align;
		const xrt_quat turn = yaw_quat(0.8f);
		math_quat_rotate(&turn, &room.orientation, &room.orientation);
		rift_s_slam_guard_set_world(&s.g, &room);
		CHECK(turned(0) == Catch::Approx(0.8f).margin(1e-3));
	}
}

TEST_CASE("rift_s_room_votes")
{
	constexpr int64_t LOOK = 1600 * MS;
	const xrt_vec3 head = {0.3f, 0.1f, -0.2f};
	rift_s_room_votes v = {};
	uint32_t agree = 0, other = 0;
	int64_t now = 100000 * MS;
	const auto look = [&](float x, float z, float yaw_deg) {
		now += LOOK;
		const xrt_pose p = {yaw_quat(yaw_deg * 0.0174533f), {x, 1.6f, z}};
		return rift_s_room_votes_add(&v, &p, &head, now, &agree, &other);
	};

	SECTION("Right looks count with wrong ones in between")
	{
		CHECK_FALSE(look(0, 0, -100));
		CHECK_FALSE(look(1.5f, 0.4f, 20));
		CHECK_FALSE(look(0.01f, 0.01f, -99));
		CHECK_FALSE(look(-0.8f, 1.1f, 130));
		CHECK_FALSE(look(0.09f, 0, -97)); // Seen badly, which isn't another place.
		CHECK(look(-0.01f, 0.01f, -101));
		CHECK((agree == 3 && other == 1));
	}
	SECTION("Not while another place has nearly as many")
	{
		for (int i = 0; i < 6; i++) {
			CHECK_FALSE(look(i % 2 ? 1.0f : 0.0f, 0, 0));
		}
		CHECK((agree == 3 && other == 3));
	}
	SECTION("Old looks don't count")
	{
		CHECK_FALSE(look(0, 0, 0));
		CHECK_FALSE(look(0, 0, 0));
		now += RIFT_S_ROOM_VOTE_AGE_NS;
		CHECK_FALSE(look(0, 0, 0));
		CHECK(agree == 1);
	}
	SECTION("Wrong looks alone hardly ever agree")
	{
		std::mt19937 random(1);
		std::uniform_real_distribution<float> place(-1.5f, 1.5f), turn(-180, 180);
		int accepted = 0;
		for (int start = 0; start < 2000; start++) {
			v = {};
			for (int i = 0; i < 20; i++) {
				accepted += look(place(random), place(random), turn(random));
			}
		}
		CHECK(accepted == 0);
	}
}

TEST_CASE("rift_s_room_hint")
{
	rift_s_room_hint h = {};
	const xrt_pose first = {XRT_QUAT_IDENTITY, {1, 2, 3}}, better = {XRT_QUAT_IDENTITY, {1.1f, 2, 3}};
	CHECK_FALSE(rift_s_room_hint_wanted(&h, 0));
	const xrt_pose head = {yaw_quat(0.3f), {0.5f, 0.1f, -0.4f}};
	rift_s_room_hint_set(&h, &first, 7, &head, 5000 * MS);
	CHECK(rift_s_room_hint_wanted(&h, 7));
	CHECK_FALSE(rift_s_room_hint_wanted(&h, 8)); // Head tracking has started again since.
	for (int i = 1; i < RIFT_S_ROOM_HINT_TRIES; i++) {
		rift_s_room_hint_missed(&h);
	}
	CHECK(rift_s_room_hint_wanted(&h, 7));
	rift_s_room_hint_seen(&h, &better);
	CHECK(h.world_from_slam.position.x == 1.1f);

	// The same picture again says nothing new, however often. Also not after a better place was found.
	CHECK_FALSE(rift_s_room_hint_is_new_picture(&h, &head, 5000 * MS));
	CHECK_FALSE(rift_s_room_hint_is_new_picture(&h, &head, 5999 * MS));
	CHECK(rift_s_room_hint_is_new_picture(&h, &head, 6000 * MS));
	xrt_pose moved = head;
	moved.position.y += 0.09f;
	CHECK_FALSE(rift_s_room_hint_is_new_picture(&h, &moved, 5200 * MS));
	moved.position.y += 0.02f;
	CHECK(rift_s_room_hint_is_new_picture(&h, &moved, 5200 * MS));
	moved = head;
	moved.orientation = yaw_quat(0.3f + 9 * 0.0174533f);
	CHECK_FALSE(rift_s_room_hint_is_new_picture(&h, &moved, 5200 * MS));
	moved.orientation = yaw_quat(0.3f - 11 * 0.0174533f);
	CHECK(rift_s_room_hint_is_new_picture(&h, &moved, 5200 * MS));
	for (int i = 0; i < RIFT_S_ROOM_HINT_TRIES + 2; i++) {
		rift_s_room_hint_missed(&h);
	}
	CHECK_FALSE(rift_s_room_hint_wanted(&h, 7));
}
