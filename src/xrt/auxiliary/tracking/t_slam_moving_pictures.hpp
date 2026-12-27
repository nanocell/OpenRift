// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Finds what moves by itself in the room, such as a screen that shows what the headset shows.
 *
 * Head tracking takes every point that it follows for a part of the room. A monitor with the VR View is full of points
 * and its picture moves with every movement of the head, always in the same way, so it pulls the head along: in one
 * recording a quarter of the points of a front camera were on it.
 *
 * Two cameras that see a point at the same time say where it is without asking head tracking. If that place moves along
 * a second while most other points stand still, it moves by itself. Several of those close together are an area, which is
 * then masked in all cameras, as controllers are. A flat one is a screen and stays masked for half an hour, also when its picture stands still, anything
 * else, such as a person, only for some seconds.
 * @ingroup aux_tracking
 */
#pragma once

#include "tracking/t_tracking.h"
#include "tracking/t_vit_loader.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

namespace xrt::auxiliary::tracking::slam {

class MovingPictures
{
public:
	struct Area
	{
		Eigen::Vector3d middle;
		Eigen::Matrix3d axes;           //!< Columns, the first through the area, the last along its longest side
		Eigen::Vector3d low, high;      //!< Along the axes, from the middle
		bool flat;
		int64_t until_ns;
	};
	struct Rect
	{
		float x, y, w, h;
	};

	void
	calibration(const t_slam_calibration &c, bool exact_lenses);

	//! A pose with its points. In the frame of the tracker.
	void
	picture(int64_t ts, const xrt_space_relation &pose, const openrift_slam_point *points, uint32_t count);

	//! What to mask in a picture taken at @p ts. Does nothing about it when that would leave too little of the picture.
	std::optional<Rect>
	mask(int64_t ts, uint32_t camera);

	//! Tracking started again, so the places mean nothing any more.
	void
	clear();

	std::optional<Area>
	area();

private:
	struct Lens
	{
		double fx, fy, cx, cy, k[8];
		int width, height;
		Eigen::Matrix3d turn; //!< From the camera to the motion sensor
		Eigen::Vector3d place;

		Eigen::Vector2d
		distort(const Eigen::Vector2d &at) const;
		Eigen::Vector3d
		direction(double x, double y) const;
	};
	struct Track
	{
		int64_t start_ns, last_ns;
		Eigen::Vector3d start, last, sum;
		int count;
		Eigen::Vector3d head; //!< Where it was seen from at the start
	};
	struct Place
	{
		int64_t ts;
		Eigen::Vector3d at;
		double moved;
	};

	void
	judge(const Track &track, int64_t ts);
	void
	find(int64_t ts);

	std::mutex mutex;
	std::vector<Lens> lenses;
	std::unordered_map<uint32_t, Track> tracks;
	std::deque<Place> moving, still;
	std::vector<Place> new_moving; //!< Judged since the last look
	size_t new_still{};
	int64_t last_find_ns{};
	std::optional<Area> found;

	int64_t pose_ns{};
	Eigen::Quaterniond pose_q;
	Eigen::Vector3d pose_p, speed, turning;
};

} // namespace xrt::auxiliary::tracking::slam
