// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Where things are during room setup: the pointer, the dialog, the floor and the cameras' picture.
 */
#pragma once

#include "rift_s_room_geometry.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <limits>

namespace rift_s::room {

using Vec = std::array<double, 3>;

inline Vec
operator+(Vec a, Vec b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline Vec
operator-(Vec a, Vec b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline Vec
operator*(Vec a, double f)
{
	return {a[0] * f, a[1] * f, a[2] * f};
}
inline double
dot(Vec a, Vec b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline Vec
cross(Vec a, Vec b)
{
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline Vec
unit(Vec a)
{
	const double length = std::sqrt(dot(a, a));
	return length > 0 ? a * (1 / length) : a;
}

//! A position and three axes. As in SteamVR: x right, y up, z backwards, and overlays are seen from +z.
struct Frame
{
	Vec x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1}, at{0, 0, 0};

	Vec
	turn(Vec v) const
	{
		return x * v[0] + y * v[1] + z * v[2];
	}
	Vec
	out(Vec v) const
	{
		return turn(v) + at;
	}
	Vec
	turn_in(Vec v) const
	{
		return {dot(x, v), dot(y, v), dot(z, v)};
	}
	Vec
	in(Vec v) const
	{
		return turn_in(v - at);
	}
};

inline Frame
operator*(const Frame &a, const Frame &b)
{
	return {a.turn(b.x), a.turn(b.y), a.turn(b.z), a.out(b.at)};
}

//! Upright, turned to the left from -z by @p yaw.
inline Frame
upright(double yaw, Vec at)
{
	const double c = std::cos(yaw), s = std::sin(yaw);
	return {{c, 0, -s}, {0, 1, 0}, {s, 0, c}, at};
}

//! Lies on the floor with its upper edge towards @p yaw.
inline Frame
lying(double yaw, Point p, double height)
{
	const Frame u = upright(yaw, {p.x, height, p.z});
	return {u.x, u.z * -1, u.y, u.at};
}

//! Where the head faces. Nothing when it looks straight up or down.
inline std::optional<double>
yaw_of(const Frame &head)
{
	if (std::hypot(head.z[0], head.z[2]) < 0.5)
		return std::nullopt;
	return std::atan2(head.z[0], head.z[2]);
}

inline double
turn_between(double a, double b)
{
	return std::remainder(b - a, 2 * 3.14159265358979323846);
}

struct Ray
{
	Vec from, along;
};

//! How far along the ray a surface is met, in its own coordinates in metres. Only from the side it is seen from.
struct Hit
{
	double distance, x, y;
};
inline std::optional<Hit>
meet(const Ray &ray, const Frame &surface)
{
	const Vec from = surface.in(ray.from), along = surface.turn_in(ray.along);
	if (from[2] <= 0 || along[2] >= -1e-6)
		return std::nullopt;
	const double t = -from[2] / along[2];
	return Hit{t, from[0] + t * along[0], from[1] + t * along[1]};
}

inline std::optional<Point>
meet_floor(const Ray &ray, double floor, double reach = 6)
{
	const auto hit = meet(ray, lying(0, {}, floor));
	if (!hit || hit->distance > reach)
		return std::nullopt;
	return Point{hit->x, -hit->y};
}

//! A beam of a given length along a ray, turned so that @p eye sees its full width.
inline Frame
beam(const Ray &ray, double length, Vec eye)
{
	const Vec along = unit(ray.along), middle = ray.from + along * (length / 2);
	Vec up = cross(eye - middle, along);
	if (dot(up, up) < 1e-9)
		up = cross(Vec{0, 1, 0}, along);
	up = unit(up);
	return {along, up, cross(along, up), middle};
}

//! The dialog stays where it is until the head has turned or moved away from it, then it follows gently.
class Follower
{
	bool moving = true, placed = false;

public:
	Frame place;
	double yaw = 0;

	//! Returns whether it has moved.
	bool
	update(const Frame &head, double seconds, double ahead, double lower)
	{
		const auto facing = yaw_of(head);
		if (!facing)
			return false;
		const Vec target = head.at + upright(*facing, {}).z * -ahead + Vec{0, -lower, 0};
		const Vec off = target - place.at;
		const double turned = std::abs(turn_between(yaw, *facing)), distance = std::sqrt(dot(off, off));
		if (!placed) {
			placed = true;
			yaw = *facing;
			place = upright(yaw, target);
			return true;
		}
		if (turned > 0.6 || distance > 0.9)
			moving = true;
		else if (turned < 0.03 && distance < 0.04)
			moving = false;
		if (!moving)
			return false;
		const double part = 1 - std::exp(-seconds / 0.2);
		yaw += turn_between(yaw, *facing) * part;
		place = upright(yaw, place.at + off * part);
		return true;
	}
};

/*!
 * The floor goes down with a controller that is put on it. A height counts when the controller stayed at or below
 * it for a moment, so that a single wrong pose cannot sink the floor.
 */
class FloorFinder
{
	struct Sample
	{
		double seconds, height;
	};
	std::deque<Sample> samples[2];

public:
	double floor = 0;
	bool known = false; //!< From the previous setup, or touched.

	void
	raise(double height)
	{
		floor = height;
		known = false;
		for (auto &s : samples)
			s.clear();
	}
	//! @p height is the lowest point of the controller. Nothing while it is out of sight.
	void
	touch(int hand, double seconds, std::optional<double> height)
	{
		auto &s = samples[hand & 1];
		if (!height || (!s.empty() && seconds - s.back().seconds > 0.1))
			s.clear();
		if (!height)
			return;
		s.push_back({seconds, *height});
		while (seconds - s.front().seconds > 0.2)
			s.pop_front();
		if (s.size() < 5 || seconds - s.front().seconds < 0.15)
			return;
		double highest = s.front().height;
		for (const auto &one : s)
			highest = std::max(highest, one.height);
		if (highest < floor) {
			floor = highest;
			known = true;
		}
	}
};

//! Head poses of the last moments, to put a picture where its camera was.
class PoseHistory
{
	struct Entry
	{
		int64_t ns;
		Frame head;
	};
	std::deque<Entry> entries;

public:
	void
	add(int64_t ns, const Frame &head)
	{
		if (!entries.empty() && ns <= entries.back().ns)
			return;
		entries.push_back({ns, head});
		while (ns - entries.front().ns > 500000000)
			entries.pop_front();
	}
	std::optional<Frame>
	at(int64_t ns) const
	{
		for (size_t i = 1; i < entries.size(); i++) {
			const auto &a = entries[i - 1], &b = entries[i];
			if (ns < a.ns || ns > b.ns || b.ns - a.ns > 100000000)
				continue;
			const double t = double(ns - a.ns) / double(b.ns - a.ns);
			Frame f;
			f.at = a.head.at * (1 - t) + b.head.at * t;
			f.z = unit(a.head.z * (1 - t) + b.head.z * t);
			f.x = unit(cross(a.head.y * (1 - t) + b.head.y * t, f.z));
			f.y = cross(f.z, f.x);
			return f;
		}
		return std::nullopt;
	}
};

} // namespace rift_s::room
