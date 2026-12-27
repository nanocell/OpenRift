// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The simple room that the cameras' picture is painted on, and where a camera sees each point of it.
 *
 * SteamVR can only show flat pictures. One of them at a fixed distance puts everything that is not at that distance in
 * the wrong place, and that place moves with the head. So the picture is painted on the real floor, on walls around
 * the user and on a ceiling. All of these stay where they are. What the cameras see of the floor then lies on the
 * floor, in both eyes and from anywhere.
 */
#pragma once

#include "rift_s_room_space.hpp"

#include "xrt/xrt_camera.h"

#include <vector>

namespace rift_s::room {

struct Panel
{
	enum Kind
	{
		Wall,
		Floor,
		Ceiling,
	};
	Kind kind = Wall;
	Frame place;
	double width = 0, height = 0; //!< In metres.
	int pixels_x = 0, pixels_y = 0; //!< For one eye.
};

constexpr int kWalls = 8;
constexpr double kWallDistance = 3;      //!< From the middle of the room to the middle of a wall.
constexpr double kCeilingHeight = 2.6;
constexpr double kFloorWidth = 10.24;   //!< The grid and the painted space go on behind the walls.
constexpr double kPanelOverlap = 0.01;   //!< Walls go on behind the floor, the ceiling and each other.

//! The walls first, because what comes later covers what came before.
inline std::vector<Panel>
room_panels(Point centre, double yaw, double floor)
{
	const double step = 2 * 3.14159265358979323846 / kWalls;
	const double side = 2 * kWallDistance * std::tan(step / 2);
	const double across = 2 * kWallDistance / std::cos(step / 2);
	std::vector<Panel> panels;
	for (int i = 0; i < kWalls; i++) {
		const Frame turned = upright(yaw + i * step, {centre.x, floor + kCeilingHeight / 2, centre.z});
		Panel wall;
		wall.place = turned;
		wall.place.at = turned.out({0, 0, -kWallDistance});
		wall.width = side + 2 * kPanelOverlap;
		wall.height = kCeilingHeight + 2 * kPanelOverlap;
		wall.pixels_x = wall.pixels_y = 640;
		panels.push_back(wall);
	}
	Panel ceiling;
	ceiling.kind = Panel::Ceiling;
	const Frame up = upright(yaw, {centre.x, floor + kCeilingHeight, centre.z});
	ceiling.place = {up.x, up.z, up.y * -1, up.at};
	ceiling.width = ceiling.height = across;
	ceiling.pixels_x = ceiling.pixels_y = 1024;
	panels.push_back(ceiling);
	Panel ground = ceiling;
	ground.kind = Panel::Floor;
	ground.place = lying(yaw, centre, floor);
	ground.width = ground.height = kFloorWidth;
	ground.pixels_x = ground.pixels_y = 2048;
	panels.push_back(ground);
	return panels;
}

//! Where a sensor is in the head: x right, y down and z forward in its picture.
inline Frame
head_from_sensor(const xrt_camera_fisheye &c)
{
	const float *m = c.head_from_sensor;
	return {{m[0], m[4], m[8]}, {m[1], m[5], m[9]}, {m[2], m[6], m[10]}, {m[3], m[7], m[11]}};
}

//! The angle from the middle of the lens up to which its formula makes sense, at most 86 degrees.
inline double
widest_angle(const xrt_camera_fisheye &c)
{
	double before = 0;
	for (double theta = 0.01; theta < 1.5; theta += 0.01) {
		const double t2 = theta * theta;
		double radial = c.k[5];
		for (int i = 4; i >= 0; i--)
			radial = radial * t2 + c.k[i];
		const double now = theta * (radial * t2 + 1);
		if (now <= before)
			return theta - 0.01;
		before = now;
	}
	return 1.5;
}

//! The pixel where a sensor sees a point that is given in the sensor's own axes. The shader does the same.
inline std::optional<std::array<double, 2>>
sensor_pixel(const xrt_camera_fisheye &c, double widest, Vec p)
{
	if (p[2] <= 0)
		return std::nullopt;
	const double flat = std::hypot(p[0], p[1]), theta = std::atan2(flat, p[2]);
	if (theta > widest)
		return std::nullopt;
	const double scale = flat > 1e-9 ? theta / flat : 0, u = p[0] * scale, v = p[1] * scale, t2 = theta * theta;
	double radial = c.k[5];
	for (int i = 4; i >= 0; i--)
		radial = radial * t2 + c.k[i];
	radial = radial * t2 + 1;
	return std::array<double, 2>{
	    c.fx * (u * radial + 2 * c.p1 * u * v + c.p2 * (t2 + 2 * u * u)) + c.cx,
	    c.fy * (v * radial + 2 * c.p2 * u * v + c.p1 * (t2 + 2 * v * v)) + c.cy,
	};
}

//! Whether any part of the panel is in the picture of a sensor at @p sensor.
inline bool
in_picture(const Panel &panel, const xrt_camera_fisheye &c, double widest, const Frame &sensor, int width, int height)
{
	constexpr int steps = 16;
	for (int j = 0; j <= steps; j++)
		for (int i = 0; i <= steps; i++) {
			const Vec p = panel.place.out({(double(i) / steps - 0.5) * panel.width, (double(j) / steps - 0.5) * panel.height, 0});
			const auto at = sensor_pixel(c, widest, sensor.in(p));
			if (at && (*at)[0] >= 0 && (*at)[1] >= 0 && (*at)[0] < width && (*at)[1] < height)
				return true;
		}
	return false;
}

} // namespace rift_s::room
