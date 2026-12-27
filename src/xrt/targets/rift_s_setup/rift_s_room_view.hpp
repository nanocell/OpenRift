// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What room setup shows in the headset: pictures, a dialog and a pointer.
 *
 * Everything is a SteamVR overlay, placed in tracking coordinates.
 */
#pragma once

#include "rift_s_room_space.hpp"

#include "os/os_time.h" // windows.h
#include "openvr.h"

#include <cstdarg>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

struct ID3D11Device;
struct ID3D11DeviceContext;
struct ID3D11Texture2D;

namespace rift_s::room {

//! Names the log and the overlays, which no two programs may share. To be set before anything else here is used.
extern const char *program;
//! Continue the log of this program instead of starting a new one. To be set as early.
extern bool keep_log;

//! Into the log of this program, rift-s-room.log by default.
void
note(const char *format, ...);

vr::HmdMatrix34_t
matrix(const Frame &frame);
Frame
frame(const vr::HmdMatrix34_t &m);

class Graphics
{
public:
	ID3D11Device *device = nullptr;
	ID3D11DeviceContext *context = nullptr;

	explicit Graphics(vr::IVRSystem *system);
	~Graphics();
};

//! One overlay with its picture.
class Picture
{
	vr::IVROverlay *overlay;
	Graphics &graphics;
	std::string name;
	vr::VROverlayHandle_t handle = vr::k_ulOverlayHandleInvalid;
	ID3D11Texture2D *texture = nullptr;
	int texture_width = 0, texture_height = 0;
	bool visible = false;
	int last_error = 0, picture_error = 0, show_error = 0;

	void
	check(const char *what, int error);

public:
	Picture(vr::IVROverlay *o, Graphics &g, const std::string &key, uint32_t order);
	~Picture();

	//! Four bytes a pixel: red, green, blue, opacity. The first row is the upper one.
	void
	paint(const std::vector<uint8_t> &rgba, int width, int height);
	//! A texture to draw into with the graphics card. The colours are multiplied by the opacity here too.
	ID3D11Texture2D *
	canvas(int width, int height);
	//! Shows what was drawn into the canvas.
	void
	present();
	void
	size(double metres);
	void
	place(const Frame &raw);
	void
	place_on(vr::TrackedDeviceIndex_t device, const Frame &local);
	void
	show(bool on);
	void
	alpha(double a);
	void
	texel_aspect(double aspect);
	void
	flag(vr::VROverlayFlags f);
	int
	error() const
	{
		return last_error;
	}
	//! Whether SteamVR took the latest picture and shows it. An error that is over does not count.
	bool
	seen() const
	{
		return handle != vr::k_ulOverlayHandleInvalid && visible && picture_error == 0 && show_error == 0;
	}

	bool
	painted() const
	{
		return picture_error == 0;
	}

	//! Lets SteamVR point at this picture. While it is shown, SteamVR keeps the game from getting any input.
	void
	take_pointer(int width, int height);
	//! What SteamVR did with that pointer. Returns false when there is nothing new.
	bool
	next_event(vr::VREvent_t &event);
};

//! What the left eye sees, as a picture file. Calls @p go_on while it waits for SteamVR, until that returns false.
bool
save_view(vr::IVRCompositor *compositor, Graphics &graphics, const std::filesystem::path &path,
          const std::function<bool()> &go_on);

struct Button
{
	std::string text;
	bool enabled = true;
};

struct Dialog
{
	std::string title, text;
	std::vector<Button> buttons;
	int hover = -1;

	bool
	operator==(const Dialog &o) const;
};

class DialogView
{
	static constexpr int kWidth = 1024, kHeight = 600;
	static constexpr double kMetres = 0.95;

	Picture picture;
	HDC dc = nullptr;
	HBITMAP bitmap = nullptr;
	HGDIOBJ previous = nullptr;
	uint8_t *pixels = nullptr;
	Dialog shown;
	bool drawn = false;

	static RECT
	button_area(size_t index, size_t count);

public:
	Follower follower;

	DialogView(vr::IVROverlay *overlay, Graphics &graphics);
	~DialogView();

	void
	show(const Dialog &dialog);
	void
	follow(const Frame &head, double seconds);
	void
	fade(bool out);
	//! Where the ray meets the dialog, as the distance along the ray.
	std::optional<double>
	meet(const Ray &ray) const;
	//! The button that the ray points at, or -1.
	int
	button_at(const Ray &ray, const Dialog &dialog) const;
	int
	error() const
	{
		return picture.error();
	}
};

class PointerView
{
	Picture line, dot;

public:
	PointerView(vr::IVROverlay *overlay, Graphics &graphics);
	//! From @p controller, whose pose is @p hand, along @p ray. @p on_floor turns the dot flat.
	//! Without @p with_line only the dot is shown, for when SteamVR draws a line itself.
	void
	show(uint32_t controller, const Frame &hand, const Ray &ray, Vec eye, double length, bool hit, bool on_floor,
	     bool with_line = true);
	void
	hide();
};

} // namespace rift_s::room
