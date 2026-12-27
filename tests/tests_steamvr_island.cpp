// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Tests for the moving island: when it runs, where its animals go and its model.
 */
#include "catch_amalgamated.hpp"
#include "island_follow.hpp"
#include "island_hand.hpp"
#include "island_life.hpp"
#include "island_sound.hpp"
#include "island_timing.hpp"
#include "island_walk.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_live.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>

namespace {

using std::chrono::milliseconds;
using std::chrono::seconds;

struct FakeProcess
{
	bool runs = false, draws = true, can_start = true;
	int starts = 0, finishes = 0, result = 0;

	bool
	start()
	{
		starts++;
		return runs = can_start;
	}
	bool
	running() const
	{
		return runs;
	}
	int
	code() const
	{
		return result;
	}
	bool
	pulse() const
	{
		return draws;
	}
	void
	finish()
	{
		finishes++;
		runs = false;
	}
	void
	end(int code)
	{
		runs = false;
		result = code;
	}
};

struct Bench
{
	FakeProcess process;
	RiftSLive<FakeProcess> live{process};
	std::chrono::steady_clock::time_point now{std::chrono::hours(1)};
	bool wanted = true, free = true, worn = true, dashboard = false;

	void
	pass(std::chrono::milliseconds time)
	{
		for (auto end = now + time; now < end; now += milliseconds(100))
			live.update(wanted, free && !process.runs, worn, dashboard, now, [](auto...) {});
	}
};

} // namespace

TEST_CASE("The moving island starts only when nothing else runs")
{
	Bench b;
	b.wanted = false;
	b.pass(seconds(20));
	CHECK(b.process.starts == 0);
	b.wanted = true;
	b.free = false; // A game.
	b.pass(seconds(20));
	CHECK(b.process.starts == 0);
	b.free = true;
	b.pass(seconds(2)); // Another game may follow at once.
	CHECK(b.process.starts == 0);
	b.pass(seconds(2));
	CHECK(b.process.starts == 1);
	b.pass(seconds(60));
	CHECK(b.process.starts == 1);
	CHECK(b.process.finishes == 0);
	b.wanted = false; // Room setup, or another theme.
	b.pass(milliseconds(200));
	CHECK(b.process.finishes == 1);
	b.wanted = true;
	b.pass(seconds(5));
	CHECK(b.process.starts == 2);
}

TEST_CASE("The moving island leaves a game that starts alone")
{
	Bench b;
	b.pass(seconds(4));
	REQUIRE(b.process.runs);
	b.process.end(3); // SteamVR closed it. The game shows up only some seconds later.
	b.pass(seconds(12));
	CHECK(b.process.starts == 1);
	b.free = false;
	b.pass(seconds(600));
	CHECK(b.process.starts == 1);
	b.free = true;
	b.pass(seconds(4));
	CHECK(b.process.starts == 2);
	for (int i = 0; i < 10; i++) { // As often as the user likes.
		b.process.end(3);
		b.pass(seconds(30));
	}
	CHECK(b.process.starts == 12);
}

TEST_CASE("The still island stays when the moving one fails")
{
	Bench b;
	SECTION("ends")
	{
		for (int i = 0; i < 10; i++) {
			b.pass(seconds(30));
			b.process.end(1);
		}
	}
	SECTION("hangs")
	{
		b.process.draws = false;
		b.pass(seconds(300));
		CHECK(b.process.finishes == 3);
	}
	SECTION("does not start")
	{
		b.process.can_start = false;
		b.pass(seconds(300));
	}
	CHECK(b.process.starts == 3);
	CHECK_FALSE(b.process.runs);
}

TEST_CASE("The moving island is ended when SteamVR waits for it in vain")
{
	Bench b;
	b.pass(seconds(4));
	REQUIRE(b.process.runs);
	auto close = [&](std::chrono::milliseconds time) {
		for (auto end = b.now + time; b.now < end; b.now += milliseconds(100))
			b.live.let_go(true, b.now, [](auto...) {});
	};
	close(milliseconds(1900));
	CHECK(b.process.finishes == 0);
	b.live.let_go(false, b.now, [](auto...) {}); // It stays after all, so the time starts again.
	close(milliseconds(1900));
	CHECK(b.process.finishes == 0);
	close(milliseconds(300));
	CHECK(b.process.finishes == 1);
	b.pass(seconds(14)); // The game is still on its way, and this was not a failure.
	CHECK(b.process.starts == 1);
	b.pass(seconds(5));
	CHECK(b.process.starts == 2);
}

TEST_CASE("The moving island waits for a game that loads")
{
	std::chrono::steady_clock::time_point now{std::chrono::hours(1)};
	RiftSLoading loading;
	auto after = [&](int time, uint32_t started, uint32_t scene) { return loading.update(started, scene, now += seconds(time)); };
	CHECK_FALSE(after(0, 0, 0));
	CHECK(after(1, 620980, 0));
	CHECK(after(60, 620980, 0));
	CHECK_FALSE(after(1, 620980, 11));
	CHECK_FALSE(after(600, 620980, 0)); // It has left SteamVR and is still closing.
	CHECK_FALSE(after(1, 620980, 11));
	CHECK(after(1, 450390, 11)); // The next one, while the one before is still there.
	CHECK(after(1, 450390, 0));
	CHECK_FALSE(after(1, 450390, 12));
	CHECK(after(1, 5, 0));
	CHECK_FALSE(after(1, 0, 0)); // Cancelled.
	CHECK(after(1, 431960, 0));
	CHECK_FALSE(after(91, 431960, 0)); // Not a game for the headset.
	CHECK_FALSE(after(600, 431960, 0));
}

TEST_CASE("The moving island stays closed while the user picks a game")
{
	Bench b;
	b.dashboard = true; // As when SteamVR starts.
	b.pass(seconds(4));
	REQUIRE(b.process.starts == 1);
	b.process.end(3); // Closed in the dashboard.
	b.pass(seconds(60));
	CHECK(b.process.starts == 1);
	b.dashboard = false;
	b.pass(seconds(2));
	CHECK(b.process.starts == 1);
	b.pass(seconds(2));
	CHECK(b.process.starts == 2);
}

TEST_CASE("No pictures are due while nobody wears the headset")
{
	Bench b;
	b.pass(seconds(4));
	b.process.draws = false;
	b.worn = false;
	b.pass(seconds(300));
	CHECK(b.process.finishes == 0);
	b.worn = true;
	b.pass(seconds(5));
	CHECK(b.process.finishes == 0);
	b.pass(seconds(5));
	CHECK(b.process.finishes == 1);
}

TEST_CASE("The animals stay where they belong")
{
	using namespace island;
	Surroundings around;
	around.shore.fill(8.5f);
	around.ground = [](float, float) { return 0.0f; };
	Animals animals;
	size_t most = 0;
	TurtleState last = turtle_at(0, around);
	const auto distance = [](Vec v) { return std::hypot(v.x, v.z); };
	// Two hours, and then ten minutes in small steps.
	for (int i = 0; i < 27200; i++) {
		const bool fine = i >= 7200;
		const double time = fine ? 100000 + (i - 7200) * 0.03 : i;
		const TurtleState turtle = turtle_at(time, around);
		if (i > 7200) {
			const Vec step = turtle.place - last.place;
			REQUIRE(dot(step, step) < 0.05f * 0.05f);
			REQUIRE(dot(turtle.ahead, last.ahead) > 0.99f);
		}
		last = turtle;
		// Clear of a play space and of the water.
		REQUIRE(distance(turtle.place) > 3.5f);
		REQUIRE(distance(turtle.place) < 5.5f);
		for (auto &list : animals)
			list.clear();
		live(time, around, animals);
		size_t count = 0;
		for (const auto &shape : animals) {
			count += shape.size();
			for (const Instance &one : shape)
				for (const auto &row : one.pose.m)
					for (float value : row)
						REQUIRE(std::isfinite(value));
		}
		most = std::max(most, count);
		for (const Instance &fish : animals[size_t(Shape::FishBody)]) {
			REQUIRE(distance(fish.pose.place()) > 8.0f);
			REQUIRE(fish.pose.place().y < 3);
		}
		for (const Instance &bird : animals[size_t(Shape::BirdBody)])
			REQUIRE(bird.pose.place().y > 3);
	}
	CHECK(most < 1024); // The room in the buffer of the graphics card.
	CHECK(animals[size_t(Shape::FishBody)].size() > 10);
	CHECK(animals[size_t(Shape::BirdBody)].size() > 5);
}

namespace {

island::Surroundings
round_island()
{
	island::Surroundings around;
	around.shore.fill(10.f);
	around.ground = [](float x, float z) { return std::hypot(x, z) < 9.5f ? 0.02f : -0.6f; };
	return around;
}

} // namespace

TEST_CASE("The flocks cross the sky and stay above the island and below the mountains' tops")
{
	using namespace island;
	const auto around = round_island();
	Animals animals;
	auto lead = [&](double time) {
		for (auto &list : animals)
			list.clear();
		live(time, around, animals);
		return animals[size_t(Shape::BirdBody)][6].pose.place(); // After the six that fly alone.
	};
	// Seen from the middle, it goes all the way round within a minute or so, at any time of the day.
	for (double begin : {0.0, 777.0, 40000.0}) {
		bool quarter[4] = {};
		for (int i = 0; i < 700; i++) {
			const Vec p = lead(begin + i * 0.1), q = lead(begin + i * 0.1 + 0.1);
			const float speed = std::sqrt(dot(q - p, q - p)) * 10;
			REQUIRE(speed > 5);
			REQUIRE(speed < 11);
			quarter[(p.x > 0) + 2 * (p.z > 0)] = true;
			for (const Instance &bird : animals[size_t(Shape::BirdBody)]) {
				REQUIRE(std::hypot(bird.pose.place().x, bird.pose.place().z) < 56); // The mountains begin there.
				REQUIRE(bird.pose.place().y < 26);
			}
		}
		CHECK((quarter[0] && quarter[1] && quarter[2] && quarter[3]));
	}
}

TEST_CASE("The turtle waits for company and likes to be petted")
{
	using namespace island;
	const auto around = round_island();
	Turtle turtle;
	Visitor visitor;
	Animals animals;
	std::vector<Heard> heard, all;
	double time = 0;
	bool stroking = false;
	auto pass = [&](double seconds) {
		for (const double end = time + seconds; time < end; time += 0.0125) {
			const auto now = turtle.state(around);
			visitor.hands[0].reset();
			if (stroking)
				visitor.hands[0] = now.place + Vec{0, 0.35f, 0} + now.ahead * (0.15f * float(std::sin(time * 5)));
			heard.clear();
			turtle.update(time, visitor, around, heard);
			all.insert(all.end(), heard.begin(), heard.end());
			for (auto &list : animals)
				list.clear();
			turtle.draw(time, visitor, around, animals);
			REQUIRE(animals[size_t(Shape::TurtleBody)].size() == 1);
			for (const auto &list : animals)
				for (const Instance &one : list)
					for (const auto &row : one.pose.m)
						for (float value : row)
							REQUIRE(std::isfinite(value));
			const Vec step = turtle.state(around).place - now.place;
			REQUIRE(dot(step, step) < 0.01f * 0.01f);
		}
	};
	auto count = [&](Noise noise) { return std::count_if(all.begin(), all.end(), [&](const Heard &h) { return h.noise == noise; }); };
	visitor.head = Vec{0, 1.7f, 0};
	pass(20);
	const Vec before = turtle.state(around).place;
	CHECK(count(Noise::Step) > 5);
	CHECK(count(Noise::Coo) == 0);

	SECTION("it goes on without anybody")
	{
		visitor.head.reset();
		pass(5);
		const Vec way = turtle.state(around).place - before;
		CHECK(dot(way, way) > 0.5f * 0.5f);
	}
	SECTION("it waits, but not for ever")
	{
		const auto now = turtle.state(around);
		visitor.head = now.place + Vec{0, 1.6f, 0} + normalized(cross(now.ahead, {0, 1, 0})) * 1.1f - now.ahead * 0.4f;
		pass(2);
		const Vec waits = turtle.state(around).place;
		pass(30);
		Vec way = turtle.state(around).place - waits;
		CHECK(dot(way, way) < 0.001f);
		pass(30);
		way = turtle.state(around).place - waits;
		CHECK(dot(way, way) > 0.3f);
		CHECK(turtle.happiness() == 0);
	}
	SECTION("it never walks into somebody")
	{
		const auto now = turtle.state(around);
		visitor.head = now.place + now.ahead * 0.9f + Vec{0, 1.6f, 0};
		pass(120);
		const Vec way = turtle.state(around).place - before;
		CHECK(dot(way, way) < 0.3f * 0.3f);
	}
	SECTION("petting")
	{
		const auto now = turtle.state(around);
		visitor.head = now.place + Vec{0, 1.2f, 0} + normalized(cross(now.ahead, {0, 1, 0})) * 0.9f;
		stroking = true;
		pass(2);
		CHECK(turtle.stroked[0] > 0.05f);
		CHECK(count(Noise::Coo) == 1);
		CHECK(animals[size_t(Shape::Heart)].size() >= 1);
		CHECK(count(Noise::Joy) == 0);
		pass(3);
		CHECK(count(Noise::Joy) == 1);
		CHECK(turtle.happiness() == 1);
		pass(20);
		CHECK(count(Noise::Joy) == 2);
		stroking = false;
		visitor.head = Vec{0, 1.7f, 0};
		pass(15);
		CHECK(turtle.happiness() == 0);
		CHECK(animals[size_t(Shape::Heart)].empty());
		const Vec way = turtle.state(around).place - before;
		CHECK(dot(way, way) > 0.1f);
	}
}

TEST_CASE("The user can go anywhere on the sand and the jetty, and nowhere else")
{
	using namespace island;
	const auto around = round_island();
	Walk walk(around);
	const Jetty jetty = jetty_of(around);
	const Vec far_away{50, 0, 50};
	CHECK(walk.landing({0, 0, 0}, around, far_away));
	CHECK(walk.landing({1, 0, 3}, around, far_away));
	CHECK_FALSE(walk.landing({1, 0, 3}, around, {1.3f, 0, 3})); // The turtle is there.
	CHECK_FALSE(walk.landing({0, 0, -9.8f}, around, far_away)); // Water.
	const Vec end = jetty.start + jetty.ahead * (jetty.length - 0.2f);
	REQUIRE(walk.landing(end, around, far_away));
	CHECK(walk.landing(end, around, far_away)->y == jetty.start.y);
	CHECK_FALSE(walk.landing(end + jetty.ahead, around, far_away));
	CHECK_FALSE(walk.landing(end + cross(jetty.ahead, {0, 1, 0}), around, far_away));
	for (const Obstacle &o : obstacles_of(around))
		CHECK_FALSE(walk.landing(o.place, around, far_away));

	Input in;
	in.head = moved({0.4f, 1.7f, 0.3f});
	in.hands[1] = moved({0.5f, 1.2f, 0});
	int jumps = 0;
	auto pass = [&](int frames) {
		for (int i = 0; i < frames; i++)
			jumps += walk.update(in, 0.0125f, around, far_away);
	};
	auto start = [&] {
		pass(5);
		in.forward[1] = 1;
		pass(40);
	};
	start();
	CHECK(walk.aims());
	Animals animals;
	walk.draw(1, animals);
	CHECK(animals[size_t(Shape::Bead)].size() > 5);
	CHECK(animals[size_t(Shape::Ring)].size() == 1);
	CHECK(jumps == 0);

	SECTION("letting go jumps, once")
	{
		in.forward[1] = 0;
		pass(4);
		CHECK(walk.brightness() < 0.8f);
		pass(60);
		CHECK(jumps == 1);
		CHECK(walk.brightness() == 1);
		const Vec eye = (walk.pose() * *in.head).place();
		CHECK(eye.x == Catch::Approx(0.5f).margin(0.05)); // Under the head, wherever that is in the room.
		CHECK(eye.z < -2);
		CHECK(eye.y == Catch::Approx(1.72f).margin(0.01));
	}
	SECTION("a menu ends it, and a stick that is held then does nothing")
	{
		in.allowed = false;
		pass(3);
		CHECK_FALSE(walk.aims());
		in.allowed = true;
		pass(50);
		CHECK_FALSE(walk.aims());
		in.forward[1] = 0;
		pass(50);
		CHECK(jumps == 0);
	}
	SECTION("a lost controller ends it")
	{
		in.hands[1].reset();
		in.forward[1] = 0;
		pass(50);
		CHECK(jumps == 0);
	}
	SECTION("nothing happens where nobody can stand")
	{
		in.hands[1] = moved({0.5f, 1.2f, 0}) * turned_x(1.5f); // Up, over the water or at one's own feet.
		in.hands[1] = moved({0, 1.2f, -8.5f});
		pass(5);
		in.forward[1] = 0;
		pass(50);
		CHECK(jumps == 0);
		CHECK(walk.pose().place().x == 0);
	}
}

TEST_CASE("The sticks turn the user on the spot, also after a jump")
{
	using namespace island;
	const auto around = round_island();
	Walk walk(around);
	Input in;
	in.head = moved({0.8f, 1.7f, -0.6f}) * turned_y(0.3f); // Not in the room's middle.
	in.hands[1] = moved({0.9f, 1.2f, -0.9f});
	auto pass = [&](int frames) {
		for (int i = 0; i < frames; i++)
			walk.update(in, 0.0125f, around, {50, 0, 50});
	};
	auto eye = [&] { return (walk.pose() * *in.head).place(); };
	auto push = [&](float side, int hand = 1) {
		in.side[hand] = side;
		pass(60);
		in.side[hand] = 0;
		pass(5);
	};
	auto near = [](Vec a, Vec b) { return std::sqrt(dot(a - b, a - b)) < 1e-3f; };
	pass(5);
	const Vec before = eye();
	auto ahead = [&] { return (walk.pose() * moved({0, 0, -1})).place() - walk.pose().place(); };

	push(1); // To the right, so that what was ahead on the right is now ahead. Once, however long it is held.
	CHECK(near(eye(), before));
	CHECK(near(ahead(), {std::sqrt(0.5f), 0, -std::sqrt(0.5f)}));
	push(-1, 0);
	CHECK(near(ahead(), {0, 0, -1}));
	for (int i = 0; i < 8; i++)
		push(-1);
	CHECK(near(ahead(), {0, 0, -1}));
	CHECK(near(eye(), before));
	push(0.5f);
	CHECK(near(ahead(), {0, 0, -1}));

	SECTION("a jump goes where the turned hand points, and a turn after it stays there")
	{
		push(1);
		push(1); // Ahead is now +x.
		in.forward[1] = 1;
		in.side[1] = 0.4f; // Aiming is never quite straight.
		pass(40);
		CHECK(walk.aims());
		in.forward[1] = 0;
		in.side[1] = 0;
		pass(60);
		const Vec there = eye();
		CHECK(there.x > before.x + 2);
		CHECK(std::fabs(there.z - before.z) < 0.5f);
		CHECK(near(ahead(), {1, 0, 0}));
		push(1);
		CHECK(near(eye(), there));
		CHECK(near(ahead(), {std::sqrt(0.5f), 0, std::sqrt(0.5f)}));
	}
	SECTION("the stick that aims does not turn")
	{
		in.forward[1] = 1;
		pass(20);
		in.forward[1] = 0.5f;
		in.side[1] = 0.9f;
		pass(20);
		CHECK(walk.aims());
		CHECK(near(ahead(), {0, 0, -1}));
	}
	SECTION("nothing turns in a menu, nor when it closes with the stick held")
	{
		in.allowed = false;
		in.side[1] = 1;
		pass(20);
		in.allowed = true;
		pass(20);
		CHECK(near(ahead(), {0, 0, -1}));
	}
	SECTION("a head without a place turns nothing")
	{
		in.head.reset();
		in.side[1] = 1;
		pass(20);
		CHECK(near(ahead(), {0, 0, -1}));
	}
}

TEST_CASE("A controller is held from when it is picked up until it lies still")
{
	using namespace island;
	Holding holding;
	double time = 0;
	unsigned seed = 1;
	const Pose table = moved({0.3f, 0.7f, -0.4f}) * turned_y(0.5f);
	auto wobble = [&](float size) { return size * (float((seed = seed * 1103515245u + 12345u) >> 16 & 0x7fff) / 16384.f - 1); };
	auto pass = [&](double seconds, const std::function<std::optional<Pose>(double)> &where, bool touched) {
		bool held = false;
		for (double t = 0; t < seconds; t += 0.0125, time += 0.0125)
			held = holding.update(where(t), touched, time, 0.0125);
		return held;
	};
	// As the cameras see a controller that lies: the place wobbles by a centimetre, and everything drifts slowly.
	double lain = 0;
	auto lies = [&](double) -> std::optional<Pose> {
		lain += 0.0125;
		return moved({wobble(0.008f) + 0.0002f * float(lain), wobble(0.008f), wobble(0.008f)}) * table * turned_y(wobble(0.004f) + 0.0001f * float(lain));
	};
	auto in_hand = [&](double t) -> std::optional<Pose> { return table * moved({0, 0.2f, 0}) * turned_x(0.06f * float(std::sin(t * 2))); };
	auto lost = [](double) -> std::optional<Pose> { return {}; };
	CHECK_FALSE(pass(120, lies, false));

	SECTION("nobody picks it up when the room is recognised")
	{
		const Pose jump = moved({0.4f, -0.2f, 0.3f}) * turned_y(2);
		holding.follow(jump);
		CHECK_FALSE(pass(5, [&](double t) -> std::optional<Pose> { return jump * *lies(t); }, false));
	}
	SECTION("a finger tells at once")
	{
		CHECK_FALSE(pass(0.05, lies, true)); // Only a flicker.
		CHECK_FALSE(pass(1, lies, false));
		CHECK(pass(0.15, lies, true));
		CHECK(pass(10, lies, true));
		CHECK(pass(2, lies, false));
		CHECK_FALSE(pass(2, lies, false));
	}
	SECTION("lifted at the ring, without a finger on anything")
	{
		CHECK(pass(0.5, [&](double t) { return moved({0, 0.5f * float(t), 0}) * table; }, false));
		CHECK(pass(60, in_hand, false));
		CHECK_FALSE(pass(5, lies, false));
	}
	SECTION("turned")
	{
		CHECK(pass(0.5, [&](double t) { return table * turned_z(float(t)); }, false));
	}
	SECTION("something that lies on the trigger is no finger for ever")
	{
		CHECK(pass(20, lies, true));
		CHECK_FALSE(pass(10, lies, true));
		CHECK_FALSE(pass(60, lies, true));
		CHECK_FALSE(pass(1, lies, false));
		CHECK(pass(0.2, lies, true));
	}
	SECTION("out of sight nothing changes, but fingers count")
	{
		CHECK_FALSE(pass(10, lost, false));
		CHECK(pass(1, lost, true));
		CHECK(pass(30, lost, false));
		CHECK(pass(1, in_hand, false));
	}
}

TEST_CASE("The hands are each other's mirror image, and the fingers follow")
{
	using namespace island;
	auto drawn = [](int hand, const Grasp &grasp) {
		Hand glove;
		Animals out;
		const Pose model = moved({hand == 0 ? -0.2f : 0.2f, 1, 0});
		for (int i = 0; i < 100; i++)
			glove.update(model * turned_x(0.2f * float(i % 2)), grasp, i * 0.0125, 0.0125);
		REQUIRE(glove.is_held());
		glove.draw(model, hand, out);
		REQUIRE(out[size_t(Shape::Palm)].size() == 1);
		REQUIRE(out[size_t(Shape::Finger)].size() == 15);
		return out[size_t(Shape::Finger)];
	};
	const auto tip = [](const Instance &bone) { return (bone.pose * moved({0, 0, -1})).place(); };
	auto apart = [](Vec a, Vec b) { return std::sqrt(dot(a - b, a - b)); };
	const Grasp open, trigger{1, 0, true, false}, grip{0, 1, false, false}, thumb{0, 0, false, true};
	const auto rest = drawn(1, open);
	for (const Grasp &grasp : {open, trigger, grip, thumb}) {
		const auto left = drawn(0, grasp), right = drawn(1, grasp);
		for (size_t i = 0; i < 15; i++) {
			const Vec l = tip(left[i]), r = tip(right[i]);
			CHECK(apart({-l.x, l.y, l.z}, r) < 1e-4f);
			CHECK(apart(r, {0.2f, 1, 0.1f}) < 0.2f);
		}
		CHECK((apart(tip(right[2]), tip(rest[2])) > 0.03f) == (grasp.trigger > 0));
		CHECK((apart(tip(right[5]), tip(rest[5])) > 0.03f) == (grasp.grip > 0));
		CHECK((apart(tip(right[14]), tip(rest[14])) > 0.03f) == grasp.thumb);
	}
	// The palms look at each other, and the fingers point away from the user and a little down.
	const Pose palm = palm_of(1);
	CHECK(palm.m[0][0] == Catch::Approx(1));
	CHECK(-palm.m[2][2] < 0);
	Hand unused;
	Animals none;
	unused.update(Pose{}, open, 0, 0.0125);
	unused.draw(Pose{}, 1, none);
	CHECK(none[size_t(Shape::Palm)].empty()); // The controller is still seen.
}

TEST_CASE("The island sounds, on the right side, and is silent when it is switched off")
{
	using namespace island;
	const auto around = round_island();
	Soundscape sounds(around);
	std::vector<float> out(480 * 2);
	auto loudness = [&](const Pose &head, float volume, int blocks, float (&side)[2]) {
		float most = 0;
		side[0] = side[1] = 0;
		for (int i = 0; i < blocks; i++) {
			sounds.render(out.data(), 480, head, volume);
			for (int k = 0; k < 960; k++) {
				REQUIRE(std::isfinite(out[size_t(k)]));
				most = std::max(most, std::fabs(out[size_t(k)]));
				side[k % 2] += out[size_t(k)] * out[size_t(k)];
			}
		}
		return most;
	};
	const Pose head = moved({0, 1.7f, 0});
	float side[2], quiet[2];
	CHECK(loudness(head, 0, 20, side) == 0);
	CHECK(loudness(head, 1, 1000, side) > 0.005f);
	CHECK(side[0] / side[1] == Catch::Approx(1).margin(0.6));
	loudness(head, 1, 100, quiet);
	for (float x : {3.f, -3.f}) {
		sounds.play({Noise::Splash, {x, 0.5f, 0}, 1, 0});
		CHECK(loudness(head, 1, 60, side) < 1.0f);
		CHECK((side[1] > 1.5f * side[0]) == (x > 0));
		CHECK((side[0] > 1.5f * side[1]) == (x < 0));
		loudness(head, 1, 100, quiet);
	}
	for (int i = 0; i < int(Noise::Count); i++)
		for (uint32_t k = 0; k < 8; k++)
			sounds.play({Noise(i), {0, 1, -0.2f}, 1, k});
	CHECK(loudness(head, 1, 300, side) < 4.f);
	loudness(head, 0, 20, side);
	CHECK(loudness(head, 0, 5, side) == 0);
}

TEST_CASE("Nothing is heard before the cover is gone")
{
	island::Entrance entrance;
	auto pass = [&](bool covered, double seconds) {
		float last = 0;
		for (double t = 0; t < seconds; t += 0.0125) {
			const float now = entrance.update(covered, 0.0125);
			REQUIRE(((now == 0) || now - last < 0.01f || t == 0));
			last = now;
		}
		return last;
	};
	CHECK(pass(true, 20) == 0);
	CHECK(pass(false, 2.9) == 0);
	CHECK(pass(false, 1.5) == Catch::Approx(0.5f).margin(0.05));
	CHECK(pass(false, 3) == 1);
	CHECK(pass(true, 1) == 0);    // The cover comes back.
	CHECK(pass(true, 42) == 1);   // The room is never recognised.
}

TEST_CASE("Birds, fish and waves are heard now and then, whatever the length of a picture")
{
	using namespace island;
	const auto around = round_island();
	size_t counts[2][size_t(Noise::Count)] = {};
	for (int way = 0; way < 2; way++) {
		std::vector<Heard> heard;
		const double step = way ? 0.0125 : 0.05;
		for (double t = 0; t < 600; t += step)
			listen(t, t + step, around, heard);
		for (const Heard &h : heard)
			counts[way][size_t(h.noise)]++;
	}
	for (Noise noise : {Noise::Gull, Noise::Song, Noise::Splash, Noise::Lap}) {
		CHECK(counts[0][size_t(noise)] > 40);
		CHECK(counts[0][size_t(noise)] < 1400);
		CHECK(std::abs(int(counts[0][size_t(noise)]) - int(counts[1][size_t(noise)])) <= 2);
	}
	std::vector<Heard> heard;
	listen(100, 5000, around, heard); // After a long pause not all at once.
	CHECK(heard.size() < 8);
}

TEST_CASE("The model of the moving island is complete")
{
	std::ifstream file(ISLAND_MOTION, std::ios::binary);
	REQUIRE(file);
	const std::vector<char> bytes{std::istreambuf_iterator<char>(file), {}};
	REQUIRE(bytes.size() > 1040);
	CHECK(memcmp(bytes.data(), "RIFTISL1", 8) == 0);
	uint32_t counts[2];
	memcpy(counts, &bytes[8], sizeof(counts));
	CHECK(counts[0] % 3 == 0);
	CHECK(counts[1] % 3 == 0);
	CHECK(bytes.size() == 8 + 8 + 256 * 4 + (size_t(counts[0]) + counts[1]) * 48);
	std::vector<float> values((bytes.size() - 16) / 4);
	memcpy(values.data(), &bytes[16], values.size() * 4);
	CHECK(std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v) && std::abs(v) < 1000; }));
}

TEST_CASE("When the room is recognised, the island moves along in the same picture and nothing jumps")
{
	using namespace island;
	const auto around = round_island();
	// Which picture gets the new place first: that of the head or that of a hand.
	const int hand_later = GENERATE(-2, 0, 1, 3);
	const Pose jump = moved({0.4f, -0.3f, -0.35f}) * turned_y(GENERATE(2.6f, 0.1f, -1.2f));
	Walk walk(around);
	Follow follow;
	auto head_at = [](int i) { return moved({0.2f + 0.01f * float(i), 1.6f, 0.3f}) * turned_y(1.1f + 0.02f * float(i)) * turned_x(-0.2f); };
	auto hand_at = [](int i) { return moved({0.5f, 1.1f, 0.1f - 0.015f * float(i)}) * turned_x(0.03f * float(i)); };
	walk.begin(head_at(0));
	const Vec stands = (walk.pose() * head_at(0)).place(), looks = (walk.pose() * head_at(0) * moved({0, 0, -1})).place() - stands;
	CHECK(stands.x == Catch::Approx(0).margin(1e-4));
	CHECK(stands.z == Catch::Approx(0).margin(1e-4));
	CHECK(looks.x == Catch::Approx(0).margin(1e-4));
	CHECK(looks.z < -0.9f);
	const Pose start = walk.pose();
	int moves = 0;
	for (int i = 0; i < 40; i++) {
		std::optional<Pose> poses[Follow::kDevices] = {head_at(i), hand_at(i), {}};
		if (i >= 20)
			poses[0] = jump * *poses[0];
		if (i >= 20 + hand_later)
			poses[1] = jump * *poses[1];
		if (const auto by = follow.update(i == 17 ? std::optional<Pose>(jump) : std::nullopt, poses, 0.0125)) {
			walk.follow(*by);
			moves++;
			CHECK(i == 20);
		}
		const Pose expected[2] = {start * head_at(i), start * hand_at(i)};
		for (int d = 0; d < 2; d++) {
			const Pose seen = walk.pose() * *poses[d];
			for (int a = 0; a < 3; a++)
				for (int b = 0; b < 4; b++)
					REQUIRE(seen.m[a][b] == Catch::Approx(expected[d].m[a][b]).margin(1e-3));
		}
	}
	CHECK(moves == 1);
}

TEST_CASE("The island does not move along with what never comes")
{
	using namespace island;
	Follow follow;
	const Pose jump = moved({0.5f, 0, 0}) * turned_y(1);
	auto pass = [&](const Pose &head, const std::optional<Pose> &hand, bool announce) {
		std::optional<Pose> poses[Follow::kDevices] = {head, hand, {}};
		const bool moves = follow.update(announce ? std::optional<Pose>(jump) : std::nullopt, poses, 0.0125).has_value();
		CHECK((hand && std::fabs(poses[1]->m[0][3] - hand->m[0][3]) < 1e-5f) == hand.has_value());
		return moves;
	};
	const Pose head = moved({0, 1.7f, 0});
	SECTION("The head stays, and something else moves it later")
	{
		CHECK_FALSE(pass(head, {}, false));
		CHECK_FALSE(pass(head, {}, true));
		for (int i = 0; i < 100; i++)
			REQUIRE_FALSE(pass(head, {}, false));
		CHECK_FALSE(pass(jump * head, {}, false));
	}
	SECTION("The first pose at all")
	{
		CHECK_FALSE(pass(head, {}, true));
		CHECK_FALSE(pass(jump * head, {}, false));
	}
	SECTION("A hand that lies where it was keeps its place in the picture for half a second only")
	{
		const Pose hand = moved({0.3f, 1, -0.4f});
		CHECK_FALSE(pass(head, hand, false));
		CHECK_FALSE(pass(head, hand, true));
		std::optional<Pose> poses[Follow::kDevices] = {jump * head, hand, {}};
		REQUIRE(follow.update({}, poses, 0.0125));
		CHECK(std::fabs(poses[1]->m[0][3] - (jump * hand).m[0][3]) < 1e-5f);
		for (int i = 0; i < 45; i++) {
			std::optional<Pose> again[Follow::kDevices] = {jump * head, hand, {}};
			follow.update({}, again, 0.0125);
			poses[1] = again[1];
		}
		CHECK(std::fabs(poses[1]->m[0][3] - hand.m[0][3]) < 1e-5f);
	}
}

TEST_CASE("A jump on the island ends a wrong height")
{
	using namespace island;
	const auto around = round_island();
	Walk walk(around);
	const Pose head = moved({0, 1.6f, 0});
	walk.begin(head);
	const Pose jump = moved({0.3f, -0.4f, 0});
	walk.follow(jump);
	Input in;
	in.head = jump * head;
	in.hands[0] = jump * moved({0, 1.3f, -0.3f}) * turned_x(-0.3f);
	CHECK((walk.pose() * *in.head).place().y == Catch::Approx(1.6f).margin(1e-4));
	const Vec far_away{50, 0, 50};
	bool arrived = false;
	for (int i = 0; i < 100; i++) {
		in.forward[0] = i > 5 && i < 30 ? 1.f : 0.f;
		arrived |= walk.update(in, 0.0125f, around, far_away);
	}
	REQUIRE(arrived);
	const Vec at = (walk.pose() * *in.head).place();
	CHECK(at.y - around.ground(at.x, at.z) == Catch::Approx(1.2f).margin(1e-3));
}

TEST_CASE("Pictures that came late are found and explained")
{
	using namespace island;
	Pictures pictures(12.5f);
	const Picture *slow = nullptr;
	int told = 0;
	std::string text;
	auto show = [&](Picture picture, Shown shown, float graphics) {
		const uint64_t number = pictures.add(picture);
		Picture *kept = pictures.find(number);
		REQUIRE(kept);
		kept->known = true, kept->shown = shown, kept->graphics = graphics;
		if ((slow = pictures.judge()))
			told++, text = slow->describe();
	};
	Picture good;
	good.steps = {11.5f, 0.1f, 0.2f, 0.3f, 0.2f};
	for (int i = 0; i < 100; i++)
		show(good, {}, 2);
	CHECK(told == 0);
	CHECK_FALSE(pictures.find(20));

	SECTION("SteamVR showed it twice")
	{
		show(good, {2, 0, false, true, 3.5f, 14, 1}, 2);
		for (int i = 0; i < 20; i++)
			show(good, {}, 2);
		CHECK(told == 1);
		CHECK(text.find("slow picture 100,") == 0);
		CHECK(text.find("shown 2 times") != std::string::npos);
		CHECK(text.find("graphics card late") != std::string::npos);
		CHECK(pictures.whole.repeated == 1);
	}
	SECTION("the island was slow itself")
	{
		Picture bad = good;
		bad.steps[size_t(Step::Move)] = 9;
		show(bad, {}, 2);
		for (int i = 0; i < 20; i++)
			show(good, {}, 2);
		CHECK(told == 1);
		CHECK(text.find("most of it moving 9.0 ms") != std::string::npos);
		CHECK(pictures.whole.own > 9);
	}
	SECTION("many in a minute fill a few lines only")
	{
		for (int i = 0; i < 100; i++)
			show(good, {}, 11);
		CHECK(told == Pictures::kLinesPerMinute);
		Pictures::Sum sum;
		CHECK_FALSE(pictures.minute_over(59, sum));
		REQUIRE(pictures.minute_over(60, sum));
		CHECK(sum.slow == 92);
		CHECK(sum.graphics == 11);
		for (int i = 0; i < 20; i++)
			show(good, {}, 11);
		CHECK(told == 2 * Pictures::kLinesPerMinute);
	}
}
