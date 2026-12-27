// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The cameras' picture in room setup, lying on the floor and standing on walls around the user, and the grid.
 */
#pragma once

#include "rift_s_room_painter.hpp"
#include "rift_s_room_view.hpp"

struct rifts_passthrough_shm;

namespace rift_s::room {

class CameraView
{
	Picture backdrop;
	Painter painter;
	Graphics &graphics;
	std::vector<Panel> panels;
	std::vector<std::unique_ptr<Picture>> pictures;
	Point centre{0, 0};
	double floor = 0;
	bool placed = false;
	bool moving = false; //!< The panels have new places that SteamVR does not know yet.

	void *mapping = nullptr;
	rifts_passthrough_shm *share = nullptr;
	uint64_t last_sequence = 0;
	int64_t last_shown_ns = 0, next_try_ns = 0;
	std::vector<uint8_t> raw[2];
	std::optional<Frame> taken_from; //!< Where the head was for the picture that is loaded.
	std::optional<Frame> grid;       //!< Also while it is hidden.
	std::optional<Point> canvas;
	bool grid_shown = false;
	bool changed = false; //!< The grid or the canvas, since the floor was drawn.
	Vec drawn_from{};     //!< Where the head was then.
	bool pattern = false, dark = false;
	int64_t dark_since_ns = os_monotonic_get_ns(); //!< When there was a picture last.

	void
	watch(int64_t now);

	bool
	open();
	//! A new picture with a known place.
	bool
	fetch(const PoseHistory &heads, int64_t now);
	void
	place(Point middle, double yaw, double height);
	//! @p only_floor leaves the other pictures as they are.
	void
	draw(const Frame &head, bool only_floor = false);

public:
	int frames = 0;

	//! There has been no picture for some seconds, so the user cannot see the room.
	bool
	blind() const
	{
		return dark && !pattern;
	}

	CameraView(vr::IVROverlay *overlay, Graphics &graphics);
	~CameraView();
	//! Half-metre checks in place of the cameras' picture, for a check that may be looked at by others. They have to
	//! be square and to meet the lines of the grid.
	void
	show_pattern(Point middle, double yaw, double height);
	void
	place_grid(Point middle, double yaw, double height);
	//! The grid and the canvas. They are there without a picture of the cameras too.
	void
	show_grid(bool on);
	//! The painted space and the line that is being drawn, or null for none.
	void
	show_canvas(const Canvas *painted);
	//! Of the floor, or -1 when nothing can be drawn.
	int
	error() const
	{
		return painter.problem.empty() ? pictures.back()->error() : -1;
	}
	//! @p height is that of the grid. The picture of the floor is painted there.
	void
	update(const PoseHistory &heads, const Frame &head, double height);
};

} // namespace rift_s::room
