// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  A controller that somebody holds looks like a hand. One that lies somewhere looks like a controller.
 *
 * The hand's own coordinates: the middle of the palm at the origin, fingers towards -z, thumb side up, y. The palm of
 * the right hand looks to the left, -x. The left hand is its mirror image.
 */
#pragma once

#include "island_life.hpp"

namespace island {

//! What the controller feels.
struct Grasp
{
	float trigger = 0, grip = 0; //!< 0 to 1.
	bool index = false;          //!< A finger touches the trigger.
	bool thumb = false;          //!< The thumb touches a button or the stick.

	bool
	any() const
	{
		return index || thumb || trigger > 0.1f || grip > 0.1f;
	}
};

//! From the controller's model, as SteamVR places it, to the palm. The numbers are those of rift_s_touch_grip_to_model.
inline Pose
palm_of(int hand)
{
	return moved({hand == 0 ? 0.007f : -0.007f, -0.00183f, 0.10195f}) * turned_x((20.6f - 90) * kPi / 180);
}

/*!
 * Whether somebody holds a controller. Fingers on it tell at once, and so does a movement. It is put down when no
 * finger is on it and it lies still, or when it lies so still for long that something else than a finger touches it.
 * How it is turned tells more than its place, because the place wobbles a little even when it lies.
 */
class Holding
{
	static constexpr double kTouch = 0.08, kStill = 3, kStillTouched = 25, kRenew = 2;

	Pose before;          //!< Where it was when it last moved, or lay.
	double since = 0;     //!< Since when it is there.
	double touching = 0;  //!< For how long.
	double free = 0;      //!< For how long no finger was on it.
	bool known = false, ignore_touch = false, held = false;

	static bool
	differs(const Pose &a, const Pose &b, float angle, float distance)
	{
		float trace = 0;
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++)
				trace += a.m[i][j] * b.m[i][j];
		const Vec way = a.place() - b.place();
		return trace < 1 + 2 * std::cos(angle) || dot(way, way) > distance * distance;
	}

public:
	//! The coordinates have changed, see Walk::follow. That is no movement of the hand.
	void
	follow(const Pose &jump)
	{
		before = jump * before;
	}
	bool
	update(const std::optional<Pose> &pose, bool touched, double time, double seconds)
	{
		touching = touched ? touching + seconds : 0;
		free = touched ? 0 : free + seconds;
		if (!touched)
			ignore_touch = false;
		if (!pose) { // Out of sight, for example behind the back. Nothing is known about movement.
			known = false;
			held |= touching > kTouch && !ignore_touch;
			return held;
		}
		if (!known) {
			known = true;
			before = *pose, since = time;
		}
		if (held) {
			if (differs(*pose, before, 1.5f * kPi / 180, 0.03f))
				before = *pose, since = time;
			else if (time - since > (free > kStill ? kStill : kStillTouched)) {
				held = false;
				ignore_touch = touched;
				before = *pose, since = time;
			}
			return held;
		}
		if ((touching > kTouch && !ignore_touch) || differs(*pose, before, 10 * kPi / 180, 0.10f)) {
			held = true;
			before = *pose, since = time;
		} else if (time - since > kRenew) {
			before = *pose, since = time; // A slow drift is no movement.
		}
		return held;
	}
};

class Hand
{
	Holding holding;
	float curl[4] = {0.3f, 0.3f, 0.3f, 0.3f}; //!< From the index to the little finger.
	float thumb = 0, size = 0;
	bool held = false;

public:
	bool
	is_held() const
	{
		return held;
	}
	void
	follow(const Pose &jump)
	{
		holding.follow(jump);
	}
	//! @p model is the controller's pose in the room.
	void
	update(const std::optional<Pose> &model, const Grasp &grasp, double time, double seconds)
	{
		held = holding.update(model, grasp.any(), time, seconds);
		const float step = 1 - std::exp(-float(std::fmin(seconds, 0.1)) * 18);
		const float trigger = std::fmin(1.f, std::fmax(0.f, grasp.trigger)), grip = std::fmin(1.f, std::fmax(0.f, grasp.grip));
		for (int i = 0; i < 4; i++) {
			// Nobody can hold a controller with flat fingers, but an open hand is nicer to pet with.
			const float to = i == 0 ? (grasp.index || trigger > 0.1f ? 0.38f + 0.45f * trigger : 0.06f) : 0.16f + 0.03f * float(i) + 0.72f * grip;
			curl[i] += (to - curl[i]) * step;
		}
		thumb += ((grasp.thumb ? 1.f : 0.f) - thumb) * step;
		size = held ? std::fmin(1.f, size + float(seconds) / 0.12f) : 0;
	}
	//! Where it touches things: the inside of the fingers.
	static Vec
	touch(const Pose &model, int hand)
	{
		return (model * palm_of(hand) * moved({hand == 0 ? 0.012f : -0.012f, 0, -0.06f})).place();
	}
	//! @p model is the controller's pose on the island.
	void
	draw(const Pose &model, int hand, Animals &out) const
	{
		if (!held)
			return;
		const float grown = 0.6f + 0.4f * smooth(0, 1, size);
		const Pose palm = model * palm_of(hand) * scaled(hand == 0 ? -grown : grown, grown, grown);
		auto put = [&](Shape shape, const Pose &pose) {
			Instance i;
			i.pose = pose;
			out[size_t(shape)].push_back(i);
		};
		auto bone = [&](Pose &joint, float thick, float length) {
			put(Shape::Finger, joint * scaled(thick, thick, length));
			joint = joint * moved({0, 0, -length});
		};
		put(Shape::Palm, palm);
		struct Finger
		{
			Vec knuckle;
			float spread, thick, length[3];
		};
		static constexpr Finger kFingers[4] = {{{0.024f, 0.031f, -0.036f}, 0.06f, 0.0102f, {0.041f, 0.026f, 0.020f}},
		                                       {{0.027f, 0.010f, -0.041f}, 0.01f, 0.0106f, {0.044f, 0.029f, 0.021f}},
		                                       {{0.026f, -0.011f, -0.038f}, -0.04f, 0.0101f, {0.041f, 0.027f, 0.020f}},
		                                       {{0.022f, -0.030f, -0.031f}, -0.09f, 0.0088f, {0.032f, 0.020f, 0.017f}}};
		for (int i = 0; i < 4; i++) {
			const Finger &f = kFingers[i];
			const float c = curl[i];
			Pose joint = palm * moved(f.knuckle) * turned_x(f.spread * (1 - 0.7f * c)) * turned_y(0.05f + 1.25f * c);
			bone(joint, f.thick, f.length[0]);
			joint = joint * turned_y(0.06f + 1.60f * c);
			bone(joint, f.thick * 0.93f, f.length[1]);
			joint = joint * turned_y(0.04f + 0.95f * c);
			bone(joint, f.thick * 0.85f, f.length[2]);
		}
		// The thumb lies over the controller, or stands up.
		const Vec up{-0.10f, 0.86f, -0.50f}, over{-0.62f, 0.42f, -0.66f};
		const Vec along = up * (1 - thumb) + over * thumb;
		Pose joint = palm * facing({0.015f, 0.018f, 0.014f}, along, {0, 0, 1});
		bone(joint, 0.0155f, 0.042f);
		joint = joint * turned_x(0.15f + 0.20f * thumb);
		bone(joint, 0.0118f, 0.027f);
		joint = joint * turned_x(-0.10f - 0.35f * thumb);
		bone(joint, 0.0106f, 0.020f);
	}
};

} // namespace island
