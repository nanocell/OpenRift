// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Where the island's animals are at any time: a turtle on the beach, fish around it and gulls above.
 *
 * Fish and birds follow from the time alone, so nothing builds up and nothing can run away. So does the turtle's path,
 * but its own clock stops while somebody is with it.
 */
#pragma once

#include "island_math.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace island {

constexpr float kWater = -0.32f;

enum class Shape
{
	TurtleBody,
	TurtleHead,
	FrontFlipper, //!< Of the right side, mirrored for the left.
	BackFlipper,
	FishBody,
	FishTail,
	BirdBody,
	InnerWing, //!< Of the right side.
	OuterWing,
	EyeLid, //!< Both eyes closed.
	Heart,  //!< Upright, about as wide as a hand.
	Palm,   //!< Of the user's right hand, in a glove.
	Finger, //!< One of its bones, from the origin to -z, both thick and long 1.
	Drop,
	Bead,   //!< Of the line that shows where a jump goes.
	Ring,   //!< Of foam, where a fish went through the water.
	Spot,   //!< A light disc, where a jump goes.
	Shadow, //!< A soft disc.
	Count,
};

//! One drawn shape. The layout is that of the shader.
struct Instance
{
	Pose pose;
	float color[3] = {1, 1, 1}; //!< Multiplied with the shape's own.
	float under = 0;            //!< How much the water hides it, 0 to 1.
	float alpha = 1;
	float unused[3] = {};
};

struct Surroundings
{
	std::array<float, 256> shore = {};             //!< Radius where sand and water meet, anticlockwise from the right.
	std::function<float(float x, float z)> ground; //!< Height of the sand.

	float
	shore_at(float angle) const
	{
		float at = angle / (2 * kPi) * 256;
		at -= std::floor(at / 256) * 256;
		const int i = int(at) & 255;
		const float t = at - std::floor(at);
		return shore[i] * (1 - t) + shore[(i + 1) & 255] * t;
	}
};

//! The landing stage, level, as wide as people can walk on.
struct Jetty
{
	Vec start, ahead; //!< Its middle at the beach, and the way to its far end.
	float length = 0, half_width = 0;
};
Jetty
jetty_of(const Surroundings &around);

//! Something on the sand that nobody can stand in.
struct Obstacle
{
	Vec place;
	float radius;
};
std::vector<Obstacle>
obstacles_of(const Surroundings &around);

//! What can be heard once, at a place.
enum class Noise
{
	Gull,
	Song,   //!< Of a small bird in the trees.
	Splash,
	Lap,    //!< A little wave at the posts of the jetty.
	Step,   //!< Of the turtle in the sand.
	Coo,    //!< The turtle likes that.
	Joy,    //!< The turtle likes that very much.
	Jump,   //!< The user went somewhere else.
	Count,
};
struct Heard
{
	Noise noise;
	Vec at;
	float strength = 1;
	uint32_t seed = 0;
};

using Animals = std::array<std::vector<Instance>, size_t(Shape::Count)>;

//! The path of the turtle, as an angle around the island's middle. Outside the usual play space, inside the palms.
struct TurtleState
{
	Vec place;
	Vec ahead;
	float walked = 0; //!< Metres since the start.
	float resting = 0; //!< 1 while it looks at the user.
};
TurtleState
turtle_at(double time, const Surroundings &around);

//! The user, in the island's coordinates. Nothing where SteamVR does not know it.
struct Visitor
{
	std::optional<Vec> head, hands[2];
};

//! The turtle and what it thinks of the user. It waits for company, and likes to be petted.
class Turtle
{
	struct FlyingHeart
	{
		double born = -100;
		Vec from;
		uint32_t seed = 0;
	};
	double clock = 0, last = 0, since_company = 0, dance = -100, cooed = -100, hearted = -100;
	float pace = 1, joy = 0, look_side = 0, look_up = 0, lean = 0;
	bool bored = false, begun = false;
	std::optional<Vec> hands_before[2];
	std::array<FlyingHeart, 12> hearts;
	uint32_t next_heart = 0;

	void
	send_heart(double time, Vec from);

public:
	float stroked[2] = {}; //!< How fast each hand strokes it, in metres a second. Zero when it does not.

	TurtleState
	state(const Surroundings &around) const
	{
		return turtle_at(clock, around);
	}
	//! 0 to 1, rises while it is petted.
	float
	happiness() const
	{
		return joy;
	}
	void
	update(double time, const Visitor &visitor, const Surroundings &around, std::vector<Heard> &heard);
	void
	draw(double time, const Visitor &visitor, const Surroundings &around, Animals &out) const;
};

//! Fish and birds, at a time in seconds. Adds to what is there.
void
live(double time, const Surroundings &around, Animals &out);

//! What fish, birds and waves let hear between two times.
void
listen(double from, double to, const Surroundings &around, std::vector<Heard> &heard);

struct ShapeCorner
{
	Vec place;
	float color[3];
};
//! Triangles of a shape.
std::vector<ShapeCorner>
make_shape(Shape shape);

} // namespace island
