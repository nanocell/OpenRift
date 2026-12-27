// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The cameras' picture in room setup, lying on the floor and standing on walls around the user, and the grid.
 */
#include "rift_s_room_cameras.hpp"

#include "../../state_trackers/steamvr_drv/rifts_passthrough_shm.h"

#include <cstring>

namespace rift_s::room {

CameraView::CameraView(vr::IVROverlay *overlay, Graphics &g)
    : backdrop(overlay, g, "backdrop", 99), painter(g.device, g.context), graphics(g)
{
	// Hides the usual surroundings where the cameras do not reach.
	std::vector<uint8_t> dark(8 * 8 * 4);
	for (size_t i = 0; i < dark.size(); i += 4) {
		const uint8_t colour[4] = {14, 17, 22, 255};
		memcpy(&dark[i], colour, 4);
	}
	backdrop.paint(dark, 8, 8);
	backdrop.size(80);
	Frame behind;
	behind.at = {0, 0, -8};
	backdrop.place_on(vr::k_unTrackedDeviceIndex_Hmd, behind);
	backdrop.show(true);

	panels = room_panels(centre, 0, floor);
	for (size_t i = 0; i < panels.size(); i++) {
		const auto &panel = panels[i];
		const std::string name = panel.kind == Panel::Floor     ? "camera floor"
		                         : panel.kind == Panel::Ceiling ? "camera ceiling"
		                                                        : "camera wall " + std::to_string(i + 1);
		pictures.push_back(std::make_unique<Picture>(overlay, g, name, panel.kind == Panel::Wall ? 100 : 101));
		pictures.back()->flag(vr::VROverlayFlags_SideBySide_Parallel);
		// SteamVR already takes half of a side-by-side picture as its width, so square pixels are 1 here.
		pictures.back()->texel_aspect((panel.width / panel.pixels_x) / (panel.height / panel.pixels_y));
		pictures.back()->size(panel.width);
	}
	if (!painter.problem.empty())
		note("cameras: %s", painter.problem.c_str());
}

CameraView::~CameraView()
{
	if (share) {
		__atomic_store_n(&share->sensor_client_active, 0u, __ATOMIC_RELEASE);
		UnmapViewOfFile(share);
	}
	if (mapping)
		CloseHandle(mapping);
}

bool
CameraView::open()
{
	const int64_t now = os_monotonic_get_ns();
	if (share)
		return true;
	if (now < next_try_ns)
		return false;
	next_try_ns = now + 1000000000;
	mapping = OpenFileMappingW(FILE_MAP_ALL_ACCESS, FALSE, RIFTS_PASSTHROUGH_MAPPING_NAME);
	if (!mapping) {
		note("cameras: the driver offers no picture, error %lu", GetLastError());
		return false;
	}
	// An older driver has a smaller one, and then this fails.
	share = static_cast<rifts_passthrough_shm *>(MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(*share)));
	if (share && share->magic == RIFTS_PASSTHROUGH_MAGIC &&
	    __atomic_load_n(&share->sensor_magic, __ATOMIC_ACQUIRE) == RIFTS_SENSOR_MAGIC) {
		xrt_camera_fisheye sensors[2];
		static_assert(sizeof(sensors) == sizeof(share->sensors));
		memcpy(sensors, share->sensors, sizeof(sensors));
		painter.set_sensors(sensors);
		for (int i = 0; i < 2; i++) {
			const auto &c = sensors[i];
			const float *m = c.head_from_sensor;
			note("camera %d: f %.3f %.3f, c %.3f %.3f, k %.6f %.6f %.6f %.6f %.6f %.6f, p %.6f %.6f, up to %.0f degrees", i,
			     c.fx, c.fy, c.cx, c.cy, c.k[0], c.k[1], c.k[2], c.k[3], c.k[4], c.k[5], c.p1, c.p2,
			     painter.widest[i] * 180 / 3.14159265358979323846);
			note("camera %d: in the head %.5f %.5f %.5f %.5f | %.5f %.5f %.5f %.5f | %.5f %.5f %.5f %.5f", i, m[0], m[1],
			     m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11]);
		}
		return true;
	}
	note("cameras: the driver does not offer the sensors' pictures");
	if (share)
		UnmapViewOfFile(share);
	share = nullptr;
	CloseHandle(mapping);
	mapping = nullptr;
	return false;
}

void
CameraView::place(Point middle, double yaw, double height)
{
	centre = middle;
	floor = height;
	placed = true;
	panels = room_panels(centre, yaw, floor);
	moving = true;
}

void
CameraView::draw(const Frame &head, bool only_floor)
{
	std::vector<Picture *> drawn;
	for (size_t i = only_floor ? panels.size() - 1 : 0; i < panels.size(); i++) {
		const auto &panel = panels[i];
		Layers layers;
		layers.room = pattern                                              ? Layers::Checks
		              : taken_from && painter.reaches(panel, *taken_from) ? Layers::Cameras
		                                                                  : Layers::Nothing;
		if (panel.kind == Panel::Floor && grid_shown) {
			layers.grid = grid;
			layers.canvas = canvas;
		}
		if ((layers.room != Layers::Nothing || layers.grid || layers.canvas) &&
		    painter.draw(pictures[i]->canvas(2 * panel.pixels_x, panel.pixels_y), panel, head, layers))
			drawn.push_back(pictures[i].get());
		else
			pictures[i]->show(false);
	}
	changed = false;
	drawn_from = head.at;
	if (graphics.context)
		graphics.context->Flush();
	// Together with the pictures that were drawn for the new places. Otherwise the grid would jump for a moment.
	for (size_t i = 0; moving && i < panels.size(); i++)
		pictures[i]->place(panels[i].place);
	moving = false;
	for (auto *picture : drawn) {
		picture->present();
		picture->show(true);
	}
}

void
CameraView::place_grid(Point middle, double yaw, double height)
{
	grid = lying(yaw, middle, height);
	changed = true;
}

void
CameraView::show_grid(bool on)
{
	changed = changed || on != grid_shown;
	grid_shown = on;
}

void
CameraView::show_canvas(const Canvas *painted)
{
	changed = changed || painted || canvas;
	canvas.reset();
	if (painted && painter.load(*painted))
		canvas = painted->middle();
}

void
CameraView::show_pattern(Point middle, double yaw, double height)
{
	if (pattern)
		return;
	pattern = true;
	place(middle, yaw, height);
	draw(upright(yaw, {middle.x, height + 1.6, middle.z}));
}

bool
CameraView::fetch(const PoseHistory &heads, int64_t now)
{
	const uint64_t sequence = __atomic_load_n(&share->sensor_sequence, __ATOMIC_ACQUIRE);
	if (sequence == last_sequence || sequence == 0 || (sequence & 1))
		return false;
	const uint32_t width = share->sensor_width, height = share->sensor_height;
	if (width < 2 || height < 2 || width > RIFTS_SENSOR_WIDTH || height > RIFTS_SENSOR_HEIGHT)
		return false;
	const int64_t taken = int64_t(share->sensor_timestamp_ns);
	const auto head = heads.at(taken);
	if (!head) {
		// Not measured yet, or too old. A picture in the wrong place is worse than a late one.
		if (now - taken > 250000000)
			last_sequence = sequence;
		return false;
	}
	for (int i = 0; i < 2; i++)
		raw[i].assign(share->sensor_pixels[i], share->sensor_pixels[i] + size_t(width) * height);
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
	if (__atomic_load_n(&share->sensor_sequence, __ATOMIC_RELAXED) != sequence)
		return false;
	last_sequence = sequence;
	if (!painter.load(raw[0].data(), raw[1].data(), int(width), int(height)))
		return false;
	taken_from = head;
	last_shown_ns = now;
	if (frames++ == 0)
		note("cameras: first picture, %u x %u, %.0f ms old", width, height, (now - taken) / 1e6);
	return true;
}

void
CameraView::watch(int64_t now)
{
	if (taken_from || pattern)
		dark_since_ns = now;
	const bool is_dark = now - dark_since_ns > 3000000000;
	if (is_dark != dark)
		note("cameras: %s%s%s", is_dark ? "no picture for 3 s" : "the picture is back", painter.problem.empty() ? "" : ", ",
		     painter.problem.c_str());
	dark = is_dark;
}

void
CameraView::update(const PoseHistory &heads, const Frame &head, double height)
{
	const int64_t now = os_monotonic_get_ns();
	watch(now);
	if (pattern) {
		if (changed)
			draw(upright(0, {centre.x, floor + 1.6, centre.z}), true);
		return;
	}
	bool fresh = false;
	if (open()) {
		// The driver only hands pictures out while someone asks for them.
		__atomic_store_n(&share->sensor_client_active, uint32_t(now / 1000000) | 1, __ATOMIC_RELEASE);
		fresh = fetch(heads, now);
	}
	if (taken_from && now - last_shown_ns > 400000000) {
		taken_from.reset();
		fresh = true; // So that the old one goes away.
	}
	// The room stays where it is while the user stays near its middle.
	const Point here{head.at[0], head.at[2]};
	const bool away = !placed || distance(here, centre) > 0.8;
	const bool moved = away || height != floor;
	if (moved)
		place(away ? here : centre, 0, height);
	const Vec way = head.at - drawn_from;
	if (fresh || moved)
		draw(taken_from ? *taken_from : head);
	else if (changed || (!taken_from && grid_shown && dot(way, way) > 0.0025))
		draw(taken_from ? *taken_from : head, true);
}

} // namespace rift_s::room
