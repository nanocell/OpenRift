// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Tests for pairing controllers and drawing a boundary without the Oculus software.
 */
#include "catch_amalgamated.hpp"
#include "rift_s_pairing.hpp"
#include "rift_s_room_space.hpp"

#include <deque>

using namespace rift_s;
using pairing::Bytes;
using pairing::Controller;
using room::operator-;
using room::operator*;

namespace {
struct Fake : pairing::Transport
{
	std::deque<Bytes> reads;
	std::vector<Bytes> writes;
	bool fail_write = false;

	Bytes
	get(uint8_t report) override
	{
		REQUIRE_FALSE(reads.empty());
		auto data = reads.front();
		reads.pop_front();
		REQUIRE(data[0] == report);
		return data;
	}
	void
	set(const Bytes &data) override
	{
		writes.push_back(data);
		if (fail_write)
			throw pairing::Error("USB disconnected");
	}
};

Bytes
list(uint8_t report, const std::vector<Controller> &entries)
{
	Bytes data{report};
	if (report != 0x11)
		data.push_back(1);
	data.push_back(uint8_t(entries.size()));
	for (const auto &entry : entries) {
		pairing::append_le(data, entry.id);
		pairing::append_le(data, entry.kind);
		data.insert(data.end(), 15, 0);
		data.push_back(entry.corrupt);
	}
	// Windows always hands over the full length of the longest report.
	data.resize(200, 0);
	return data;
}

std::vector<int>
commands(const Fake &fake)
{
	std::vector<int> out;
	for (const auto &w : fake.writes)
		out.push_back(w[0]);
	return out;
}
} // namespace

TEST_CASE("Controller lists are checked")
{
	for (const Bytes &data : {Bytes{}, Bytes{0x0c, 0}, Bytes{0x0c, 0, 5}, Bytes{0x0c, 0, 1}, Bytes{0x11, 0, 0}})
		CHECK_THROWS_AS(pairing::parse_list(data, 0x0c), pairing::Error);
	auto parsed = pairing::parse_list(list(0x11, {{42, pairing::kLeft, false}}), 0x11);
	REQUIRE(parsed.size() == 1);
	CHECK(parsed[0] == Controller{42, pairing::kLeft, false});
}

TEST_CASE("A radio command waits for a new sequence and checks its result")
{
	Fake fake;
	fake.reads = {{11, 255, 0, 0, 0, 0, 0}, {11, 0, 0, 3, 0, 0, 0}};
	pairing::Radio radio(fake);
	CHECK_THROWS_WITH(radio.command({10, 1}), Catch::Matchers::ContainsSubstring("rejected"));
	CHECK(fake.writes == std::vector<Bytes>{{10, 1}});
}

TEST_CASE("A failed write is never repeated")
{
	Fake fake;
	fake.reads = {{11, 1, 0, 0, 0, 0, 0}};
	fake.fail_write = true;
	pairing::Radio radio(fake);
	CHECK_THROWS(radio.command({10, 1}));
	CHECK(fake.writes.size() == 1);
}

TEST_CASE("Pairing keeps the existing controllers and verifies the new one")
{
	const Controller old{3, pairing::kRight, false}, added{0x12345678abcdef01, pairing::kLeft, false};
	Fake fake;
	fake.reads = {list(0x11, {old}), list(0x0c, {added})};
	for (uint8_t i = 0; i < 4; i++) {
		fake.reads.push_back({11, i, 0, 0, 0, 0, 0});
		fake.reads.push_back({11, uint8_t(i + 1), 0, 0, 0, 0, 0});
	}
	fake.reads.push_back(list(0x11, {old, added}));
	pairing::Radio radio(fake);
	radio.pair(added);
	CHECK(fake.reads.empty());
	REQUIRE(commands(fake) == std::vector<int>{0x0d, 0x0f, 0x13, 0x0e});
	CHECK(fake.writes[0] == Bytes{0x0d, 0x01, 0xef, 0xcd, 0xab, 0x78, 0x56, 0x34, 0x12, 0xa0, 0x0f});
	CHECK(fake.writes[1] == Bytes{0x0f, 0x01, 0x11, 0x00, 0x13});
	REQUIRE(fake.writes[2].size() == 61);
	CHECK(fake.writes[2][9] == 0x15);
	CHECK(fake.writes[2][10] == 0);
	CHECK(fake.writes[2][11] == 0xe8);
	CHECK(fake.writes[2][12] == 0x03);
	CHECK(fake.writes[3] == Bytes{0x0e, 0x01});
}

TEST_CASE("A full pairing list is left alone")
{
	Fake fake;
	fake.reads = {list(0x11, {{1, pairing::kLeft}, {2, pairing::kLeft}, {3, pairing::kLeft}, {4, pairing::kLeft}})};
	pairing::Radio radio(fake);
	CHECK_THROWS_WITH(radio.pair({5, pairing::kLeft}), Catch::Matchers::ContainsSubstring("full"));
	CHECK(fake.writes.empty());
}

TEST_CASE("A rejected pairing still disconnects and does not restart the controller")
{
	const Controller added{42, pairing::kRight, false};
	Fake fake;
	fake.reads = {list(0x11, {}),       list(0x0c, {added}),    {11, 0, 0, 0, 0, 0, 0}, {11, 1, 0, 0, 0, 0, 0},
	              {11, 1, 0, 0, 0, 0, 0}, {11, 2, 0, 1, 0, 0, 0}, {11, 2, 0, 0, 0, 0, 0}, {11, 3, 0, 0, 0, 0, 0}};
	pairing::Radio radio(fake);
	CHECK_THROWS_WITH(radio.pair(added), Catch::Matchers::ContainsSubstring("rejected"));
	CHECK(commands(fake) == std::vector<int>{0x0d, 0x0f, 0x0e});
	CHECK(fake.reads.empty());
}

namespace {
room::Outline
rectangle_walk(double w, double d, double yaw, room::Point center, double overlap)
{
	room::Outline out;
	const double total = 2 * (w + d) + overlap;
	for (double t = 0; t < total; t += 0.03) {
		double u = std::fmod(t, 2 * (w + d));
		room::Point p;
		if (u < w)
			p = {-w / 2 + u, -d / 2};
		else if (u < w + d)
			p = {w / 2, -d / 2 + (u - w)};
		else if (u < 2 * w + d)
			p = {w / 2 - (u - w - d), d / 2};
		else
			p = {-w / 2, d / 2 - (u - 2 * w - d)};
		// Player frame to room, the inverse of what largest_play_area does.
		out.push_back({std::cos(yaw) * p.x + std::sin(yaw) * p.z + center.x,
		               -std::sin(yaw) * p.x + std::cos(yaw) * p.z + center.z});
	}
	return out;
}
room::Canvas
painted(const std::vector<room::Outline> &strokes)
{
	room::Canvas canvas;
	for (const auto &stroke : strokes) {
		for (auto p : stroke)
			canvas.draw(p);
		canvas.finish();
	}
	return canvas;
}
} // namespace

TEST_CASE("A painted rectangle becomes a boundary with a play area that faces forward")
{
	for (double yaw : {0.0, 0.5236, -1.2, 3.0}) {
		for (double overlap : {-0.1, 0.0, 0.4}) {
			CAPTURE(yaw, overlap);
			auto outline = painted({rectangle_walk(3, 2, yaw, {1.5, -0.7}, overlap)}).outline();
			REQUIRE(outline);
			CHECK(outline->size() <= 12);
			CHECK_FALSE(room::crosses_itself(*outline));
			CHECK(room::signed_area(*outline) == Catch::Approx(6).margin(0.2));
			auto area = room::largest_play_area(*outline, yaw);
			CHECK(area.width == Catch::Approx(3).margin(0.2));
			CHECK(area.depth == Catch::Approx(2).margin(0.2));
			CHECK(room::distance(area.center, {1.5, -0.7}) < 0.12);
		}
	}
}

TEST_CASE("Strokes add up to one space, in any direction")
{
	auto first = rectangle_walk(2, 2, 0, {0, 0}, 0), second = rectangle_walk(2, 1, 0, {1.5, 0.5}, 0);
	std::reverse(second.begin(), second.end());
	auto outline = painted({first, second}).outline();
	REQUIRE(outline);
	CHECK(room::signed_area(*outline) == Catch::Approx(5.5).margin(0.2));
	CHECK(room::inside(*outline, {2.3, 0.5}));
	CHECK_FALSE(room::inside(*outline, {2.3, -0.5}));

	// Apart from the rest, so only the larger part counts.
	auto apart = painted({first, rectangle_walk(1, 1, 0, {3, 3}, 0)}).outline();
	REQUIRE(apart);
	CHECK(room::signed_area(*apart) == Catch::Approx(4).margin(0.15));
}

TEST_CASE("A line that crosses itself still gives a proper boundary")
{
	room::Outline eight;
	for (double t = 0; t < 6.28; t += 0.05)
		eight.push_back({2 * std::sin(t), 2 * std::sin(t) * std::cos(t)});
	auto outline = painted({eight}).outline();
	REQUIRE(outline);
	CHECK_FALSE(room::crosses_itself(*outline));
	CHECK(room::signed_area(*outline) > 1);

	// Scribbles of all kinds.
	unsigned seed = 1;
	auto next = [&] { return (seed = seed * 1103515245 + 12345) / 65536 % 1000 / 250.0 - 2; };
	for (int i = 0; i < 40; i++) {
		CAPTURE(i);
		room::Outline scribble;
		for (int k = 0; k < 9; k++)
			scribble.push_back({next(), next()});
		if (auto drawn = painted({scribble}).outline()) {
			CHECK_FALSE(room::crosses_itself(*drawn));
			CHECK(room::signed_area(*drawn) > 0.4);
			CHECK(drawn->size() < 500);
		}
	}
}

TEST_CASE("The play area stays inside an L-shaped room")
{
	const room::Outline drawn{{0, 0}, {4, 0}, {4, 2}, {2, 2}, {2, 4}, {0, 4}};
	auto area = room::largest_play_area(drawn, 0);
	CHECK(area.width * area.depth == Catch::Approx(8).margin(0.3));
	for (double sx : {-0.499, 0.499})
		for (double sz : {-0.499, 0.499})
			CHECK(room::inside(drawn, {area.center.x + sx * area.width, area.center.z + sz * area.depth}));
}

TEST_CASE("Useless drawings are refused")
{
	CHECK_FALSE(room::Canvas().outline());
	CHECK_FALSE(painted({{{0, 0}, {1, 0}, {2, 0}}}).outline());
	CHECK_FALSE(painted({rectangle_walk(0.5, 0.5, 0, {}, 0)}).outline());
	room::Canvas canvas;
	canvas.draw({NAN, 0});
	CHECK(canvas.stroke.empty());
	CHECK_FALSE(canvas.finish());
	// Beyond the sheet the drawing ends at its edge.
	auto large = painted({rectangle_walk(30, 30, 0, {}, 0)}).outline();
	REQUIRE(large);
	CHECK(room::signed_area(*large) == Catch::Approx(101).margin(3));
}

TEST_CASE("The pointer meets the dialog and the floor")
{
	const auto dialog = room::upright(0.4, {1, 1.5, -2});
	const room::Vec eye{0.5, 1.6, 0}, target = dialog.out({0.2, -0.1, 0});
	auto hit = room::meet({eye, room::unit(target - eye)}, dialog);
	REQUIRE(hit);
	CHECK(hit->x == Catch::Approx(0.2).margin(1e-9));
	CHECK(hit->y == Catch::Approx(-0.1).margin(1e-9));
	// Nothing from behind, or away from it.
	CHECK_FALSE(room::meet({eye, room::unit(eye - target)}, dialog));
	CHECK_FALSE(room::meet({dialog.out({0, 0, -1}), dialog.z}, dialog));

	auto floor = room::meet_floor({{1, 1.2, 1}, room::unit(room::Vec{0.5, -1.2, -2})}, 0);
	REQUIRE(floor);
	CHECK(floor->x == Catch::Approx(1.5));
	CHECK(floor->z == Catch::Approx(-1));
	CHECK_FALSE(room::meet_floor({{1, 1.2, 1}, {0, 0.1, -1}}, 0));
	CHECK_FALSE(room::meet_floor({{1, 1.2, 1}, room::unit(room::Vec{0, -0.01, -1})}, 0));
}

TEST_CASE("The grid lies flat and its arrow points forward")
{
	for (double yaw : {0.0, 0.7, -2.0}) {
		const auto grid = room::lying(yaw, {3, 4}, -1.5);
		CHECK(grid.z[1] == Catch::Approx(1));
		const auto up = room::cross(grid.x, grid.y);
		CHECK(up[1] == Catch::Approx(1));
		// What faces yaw looks along the grid's upper edge.
		const auto head = room::upright(yaw, {});
		CHECK(room::dot(grid.y, head.z * -1) == Catch::Approx(1));
		CHECK(room::yaw_of(head).value() == Catch::Approx(yaw));
	}
	const room::Ray ray{{0, 1, 0}, room::unit(room::Vec{0.3, -0.5, -1})};
	const auto beam = room::beam(ray, 2, {0.2, 1.7, 0.1});
	CHECK(room::dot(beam.x, ray.along) == Catch::Approx(1));
	CHECK(room::dot(beam.z, room::Vec{0.2, 1.7, 0.1} - beam.at) > 0);
	CHECK(room::dot(room::cross(beam.x, beam.y), beam.z) == Catch::Approx(1));
}

TEST_CASE("The floor goes down with a controller, not with a wrong pose")
{
	room::FloorFinder finder;
	finder.raise(0.8);
	double t = 0;
	for (int i = 0; i < 100; i++, t += 0.01)
		finder.touch(1, t, i == 50 ? -3.0 : 1.0 - i * 0.01);
	CHECK(finder.known);
	CHECK(finder.floor > 0);
	CHECK(finder.floor < 0.25);
	for (int i = 0; i < 60; i++, t += 0.01)
		finder.touch(1, t, 0.02);
	CHECK(finder.floor == Catch::Approx(0.02));
	for (int i = 0; i < 60; i++, t += 0.01)
		finder.touch(1, t, 0.9); // Lifted again.
	CHECK(finder.floor == Catch::Approx(0.02));
	finder.raise(0.7);
	CHECK_FALSE(finder.known);
	for (int i = 0; i < 60; i++, t += 0.01)
		finder.touch(0, t, i % 10 ? std::optional<double>(0.1) : std::nullopt);
	CHECK_FALSE(finder.known); // Seen too briefly each time.
}

TEST_CASE("The dialog follows a turned head and then rests")
{
	room::Follower follower;
	CHECK(follower.update(room::upright(0, {0, 1.6, 0}), 0.01, 1.5, 0.1));
	CHECK(follower.place.at[2] == Catch::Approx(-1.5));
	for (int i = 0; i < 100; i++)
		follower.update(room::upright(0, {0, 1.6, 0}), 0.01, 1.5, 0.1);
	CHECK_FALSE(follower.update(room::upright(0.3, {0.1, 1.6, 0}), 0.01, 1.5, 0.1));
	for (int i = 0; i < 300; i++)
		follower.update(room::upright(1.6, {0, 1.6, 0}), 0.01, 1.5, 0.1);
	CHECK(follower.yaw == Catch::Approx(1.6).margin(0.04));
	CHECK(follower.place.at[0] == Catch::Approx(-1.5 * std::sin(1.6)).margin(0.06));
	CHECK_FALSE(follower.update(room::upright(1.6, {0, 1.6, 0}), 0.01, 1.5, 0.1));
}

TEST_CASE("A picture gets the head pose of its own time")
{
	room::PoseHistory heads;
	for (int i = 0; i <= 10; i++)
		heads.add(1000000000LL + i * 10000000LL, room::upright(i * 0.02, {i * 0.01, 1.6, 0}));
	auto head = heads.at(1045000000LL);
	REQUIRE(head);
	CHECK(head->at[0] == Catch::Approx(0.045));
	CHECK(room::yaw_of(*head).value() == Catch::Approx(0.09).margin(1e-4));
	CHECK_FALSE(heads.at(999000000LL));
	CHECK_FALSE(heads.at(1101000000LL));
}
