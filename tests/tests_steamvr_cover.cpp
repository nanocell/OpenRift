// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_cover.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_world_status.hpp"

using namespace std::chrono_literals;

namespace {
struct Play
{
	RiftSCover cover;
	RiftSCover::Clock::time_point now{1000s};
	RiftSCover::Now state{};
	RiftSCover::Picture seen{};

	//! As the guard does, about every 20 ms.
	void
	run(std::chrono::milliseconds time)
	{
		for (const auto end = now + time; now < end;) {
			now += 20ms;
			const float before = seen.opacity;
			seen = cover.update(state, now);
			// Never a jump on the way out.
			CHECK(before - seen.opacity < 0.05f);
		}
	}
};
} // namespace

TEST_CASE("The cover is there before the headset is worn and leaves when room and island are")
{
	Play p;
	p.state = {true, true, false, false};
	p.run(60s);
	CHECK(p.seen.opacity == 1);
	p.state.worn = true;
	p.run(5s);
	CHECK(p.seen.opacity == 1);

	SECTION("The room, then the island")
	{
		p.state.waiting = p.state.first = false;
		p.run(3s);
		CHECK(p.seen.opacity == 1);
		p.state.scene_ready = true;
		p.run(600ms);
		CHECK(p.seen.opacity == 1);
		p.run(600ms);
		CHECK(p.seen.opacity > 0);
		CHECK(p.seen.opacity < 1);
		p.run(600ms);
		CHECK(p.seen.opacity == 0);
	}
	SECTION("The island was there already")
	{
		p.state = {false, false, true, true};
		p.run(1800ms);
		CHECK(p.seen.opacity == 0);
	}
	SECTION("The island never comes")
	{
		p.state.waiting = p.state.first = false;
		p.run(7900ms);
		CHECK(p.seen.opacity == 1);
		p.run(1200ms);
		CHECK(p.seen.opacity == 0);
	}
}

TEST_CASE("Put on again after a while, the cover does not wait for a scene")
{
	Play p;
	p.state = {false, false, true, true};
	p.run(10s);
	CHECK(p.seen.opacity == 0);
	p.state = {true, false, true, false};
	p.run(200ms);
	CHECK(p.seen.opacity == 1);
	p.run(1s);
	p.state.waiting = false;
	p.run(1800ms);
	CHECK(p.seen.opacity == 0);
	p.run(20s);
	CHECK(p.seen.opacity == 0);
}

TEST_CASE("The cover goes after a while even when the driver never stops waiting")
{
	Play p;
	p.state = {true, true, false, false};
	p.run(100s); // Nobody is there to see it.
	CHECK(p.seen.opacity == 1);
	p.state.worn = true;
	p.run(29s);
	CHECK(p.seen.opacity == 1);
	p.run(3s);
	CHECK(p.seen.opacity == 0);
	p.run(60s);
	CHECK(p.seen.opacity == 0);

	SECTION("Also when the sensor in the headset flickers")
	{
		p.state.waiting = false;
		p.run(1s);
		p.state.waiting = true;
		for (int i = 0; i < 32; i++) {
			p.state.worn = true;
			p.run(1s);
			p.state.worn = false;
			p.run(1s);
		}
		CHECK(p.seen.opacity == 0);
	}
	SECTION("The next wait is covered again")
	{
		p.state.waiting = false;
		p.run(1s);
		p.state = {true, false, true, true};
		p.run(1s);
		CHECK(p.seen.opacity == 1);
	}
}

TEST_CASE("The cover makes way for room setup at once")
{
	Play p;
	p.state = {true, true, true, false};
	p.run(3s);
	CHECK(p.seen.opacity == 1);
	p.state.in_setup = true;
	p.run(1s);
	CHECK(p.seen.opacity == 0);
}

TEST_CASE("The island waits for head tracking only, and everything else for the room")
{
	RiftSHeldView held;
	World world;
	world.state = "relocalizing";
	world.room_wait = world.room_first = world.room_unseen = true;
	CHECK(held.update(world, true));
	world.tracking = true;
	SECTION("Without something that follows")
	{
		CHECK(held.update(world, false));
	}
	SECTION("The island")
	{
		CHECK_FALSE(held.update(world, true));
		world.tracking = false; // Lost for a moment.
		CHECK_FALSE(held.update(world, true));
		world.tracking = true;
		SECTION("A game starts before the room is known")
		{
			CHECK(held.update(world, false));
		}
		SECTION("New values are tried out")
		{
			world.room_first = false;
			CHECK(held.update(world, true));
		}
		SECTION("The room is recognised")
		{
			world.room_wait = world.room_first = false;
			world.state = "localized";
			CHECK_FALSE(held.update(world, true));
			// Taken off and put on again: the head is held at its last place.
			world.room_wait = true;
			world.state = "relocalizing";
			CHECK(held.update(world, true));
		}
	}
	SECTION("The headset rests")
	{
		world.standby = true;
		CHECK(held.update(world, true));
	}
}
