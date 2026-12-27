// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Lets the user go to other places on the island and the jetty: stick forward, aim, let go. To the side turns.
 *
 * Only the island moves around the user. SteamVR's room, floor and boundary are never touched, and a new start begins
 * in the middle again. When the driver finds out where the room is, the island moves along and the user sees nothing of
 * it, see island_follow.hpp. A wrong height that came with that is gone after the next jump.
 */
#pragma once

#include "island_life.hpp"

namespace island {

//! What the user does, in the room's coordinates.
struct Input
{
	std::optional<Pose> head, hands[2];
	float forward[2] = {}; //!< The sticks, 1 is forward.
	float side[2] = {};    //!< The sticks, 1 is right.
	bool allowed = true;   //!< No menu is open that uses the controllers.
};

class Walk
{
	static constexpr float kSpeed = 8.6f, kGravity = 9.8f; //!< Of the line, metres and seconds. Reaches about 8 m.
	static constexpr float kFade = 0.09f;
	static constexpr float kTurn = kPi / 4; //!< At once, because a slow turn makes some people sick.

	Jetty jetty;
	std::vector<Obstacle> obstacles;
	Vec base;           //!< Where the middle of the room's floor is on the island.
	float angle = 0;    //!< How far the room is turned on the island, to the left. Around the user, not the room's middle.
	int aiming = -1;    //!< The hand, or -1.
	bool ready[2] = {}; //!< The stick was in its middle since the last jump.
	bool side_ready[2] = {}; //!< The same for turning.
	std::vector<Vec> line;
	std::optional<Vec> target, going;
	float light = 1;

	//! Puts the user's head above @p place, wherever it is in the room.
	void
	stand_at(Vec place, Vec head)
	{
		const Vec from_middle = (turned_y(angle) * moved({head.x, 0, head.z})).place();
		base = place - from_middle;
	}
	//! One turn for each push, with either hand.
	void
	turn(const Input &in)
	{
		for (int i = 0; i < 2; i++) {
			const float side = std::fabs(in.side[i]);
			if (!in.allowed || aiming == i)
				side_ready[i] = false;
			else if (side < 0.3f)
				side_ready[i] = true;
			// Not when the stick is pushed forward or back.
			if (!side_ready[i] || side < 0.7f || side < 1.5f * std::fabs(in.forward[i]) || !in.head)
				continue;
			side_ready[i] = false;
			const Vec head = in.head->place(), at = (pose() * moved({head.x, 0, head.z})).place();
			angle = std::remainder(angle - std::copysign(kTurn, in.side[i]), 2 * kPi);
			stand_at(at, head);
		}
	}
	//! How high the ground is, water where there is no other.
	float
	floor_at(Vec p, const Surroundings &around) const
	{
		if (on_jetty(p, 0.15f))
			return jetty.start.y;
		return std::fmax(around.ground(p.x, p.z), kWater);
	}
	bool
	on_jetty(Vec p, float margin) const
	{
		const Vec from = p - jetty.start;
		const float along = from.x * jetty.ahead.x + from.z * jetty.ahead.z, beside = from.x * jetty.ahead.z - from.z * jetty.ahead.x;
		return along > -margin && along < jetty.length + margin && std::fabs(beside) < jetty.half_width + margin;
	}

public:
	explicit Walk(const Surroundings &around) : jetty(jetty_of(around)), obstacles(obstacles_of(around)) {}

	//! Where one would stand after a jump to @p p, or nothing if nobody can stand there.
	std::optional<Vec>
	landing(Vec p, const Surroundings &around, Vec turtle) const
	{
		const Vec to_turtle{p.x - turtle.x, 0, p.z - turtle.z};
		if (dot(to_turtle, to_turtle) < 0.75f * 0.75f)
			return {};
		if (on_jetty(p, 0))
			return Vec{p.x, jetty.start.y, p.z};
		const float y = around.ground(p.x, p.z);
		if (y < kWater + 0.10f || std::hypot(p.x, p.z) > around.shore_at(std::atan2(-p.z, p.x)))
			return {};
		for (const Obstacle &o : obstacles)
			if (std::hypot(p.x - o.place.x, p.z - o.place.z) < o.radius)
				return {};
		return Vec{p.x, y, p.z};
	}

	//! Puts the user in the middle, with the sea ahead, wherever the head is and looks. For a start in an unknown room.
	void
	begin(const Pose &head)
	{
		angle = -std::atan2(head.m[0][2], head.m[2][2]);
		stand_at({0, 0, 0}, head.place());
	}
	//! The room's coordinates have changed: what was at p is at @p jump * p now. Only turns around y.
	void
	follow(const Pose &jump)
	{
		const Pose now = pose() * inverse(jump);
		angle = std::atan2(now.m[0][2], now.m[0][0]);
		base = now.place();
	}

	//! From the room to the island.
	Pose
	pose() const
	{
		return moved(base) * turned_y(angle);
	}
	//! To the left, -pi to pi.
	float
	turned() const
	{
		return angle;
	}
	//! 0 for a moment while the user changes places, otherwise 1.
	float
	brightness() const
	{
		return light;
	}
	bool
	aims() const
	{
		return aiming >= 0;
	}

	//! @p seconds since the last time. Returns true when the user has just arrived somewhere.
	bool
	update(const Input &in, float seconds, const Surroundings &around, Vec turtle)
	{
		line.clear();
		target.reset();
		light = std::fmin(1.f, std::fmax(0.f, light + (going ? -1 : 1) * std::fmin(seconds, 0.03f) / kFade));
		for (int i = 0; i < 2; i++) {
			if (!in.allowed)
				ready[i] = false; // A stick that is held when a menu closes does nothing.
			else if (std::fabs(in.forward[i]) < 0.3f && aiming != i)
				ready[i] = true;
		}
		turn(in);
		bool arrived = false;
		if (going && light <= 0) {
			if (in.head) {
				stand_at(*going, in.head->place());
				arrived = true;
			}
			going.reset();
		}
		if (aiming < 0 && in.allowed && !going)
			for (int i = 0; i < 2; i++)
				if (ready[i] && in.hands[i] && in.forward[i] > 0.7f)
					aiming = i, ready[i] = false;
		if (aiming < 0)
			return arrived;
		if (!in.allowed || !in.hands[aiming] || !in.head) {
			aiming = -1;
			return arrived;
		}

		const Pose hand = pose() * *in.hands[aiming];
		Vec p = hand.place();
		Vec speed = Vec{-hand.m[0][2], -hand.m[1][2], -hand.m[2][2]} * kSpeed;
		for (int i = 0; i < 160; i++) {
			line.push_back(p);
			const Vec q = p + speed * 0.02f;
			speed.y -= kGravity * 0.02f;
			const float height = floor_at(q, around);
			if (q.y <= height && p.y >= height - 0.3f) {
				line.push_back({q.x, height, q.z});
				target = landing(q, around, turtle);
				break;
			}
			p = q;
		}
		if (in.forward[aiming] < 0.35f) {
			going = target;
			aiming = -1;
			line.clear();
			target.reset();
		}
		return arrived;
	}

	void
	draw(double time, Animals &out) const
	{
		const float good[3] = {0.35f, 1.5f, 1.6f}, bad[3] = {1.4f, 0.25f, 0.15f};
		auto put = [&](Shape shape, const Pose &pose, float alpha) {
			Instance i;
			i.pose = pose;
			i.alpha = alpha;
			for (int k = 0; k < 3; k++)
				i.color[k] = target ? good[k] : bad[k];
			out[size_t(shape)].push_back(i);
		};
		// Beads that run along the line.
		constexpr float kApart = 0.22f;
		float next = float(std::fmod(time * 0.9, double(kApart)));
		for (size_t i = 0; i + 1 < line.size(); i++) {
			const Vec along = line[i + 1] - line[i];
			const float length = std::sqrt(dot(along, along));
			for (; next < length; next += kApart)
				put(Shape::Bead, moved(line[i] + along * (next / length)), 1);
			next -= length;
		}
		if (!target)
			return;
		const float size = 0.34f + 0.03f * float(std::sin(std::fmod(time * 5, 6.283185307179586)));
		put(Shape::Ring, moved(*target + Vec{0, 0.05f, 0}) * scaled(size, 1, size), 0.95f);
		put(Shape::Spot, moved(*target + Vec{0, 0.04f, 0}) * scaled(size * 0.82f, 1, size * 0.82f), 0.45f);
	}
};

} // namespace island
