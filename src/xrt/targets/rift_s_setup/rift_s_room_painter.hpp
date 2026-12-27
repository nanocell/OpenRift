// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Paints what the cameras see on the panels of the room, with the graphics card.
 */
#pragma once

#include "rift_s_room_panels.hpp"

#include <d3d11.h>
#include <wrl/client.h>

#include <string>

namespace rift_s::room {

//! What is painted on a panel, from the lowest layer to the highest.
struct Layers
{
	enum Room
	{
		Nothing,
		Cameras,
		Checks, //!< Half-metre checks in place of the cameras' picture.
	};
	Room room = Cameras;
	std::optional<Frame> grid;   //!< Its middle: x right, y forward. Only for the floor.
	std::optional<Point> canvas; //!< The middle of the canvas that was loaded. Only for the floor.
};

class Painter
{
	template <typename T> using Com = Microsoft::WRL::ComPtr<T>;

	ID3D11Device *device;
	ID3D11DeviceContext *context;
	Com<ID3D11VertexShader> cover;
	Com<ID3D11PixelShader> paint;
	Com<ID3D11Buffer> constants;
	Com<ID3D11SamplerState> smooth;
	Com<ID3D11RasterizerState> both_sides;
	Com<ID3D11Texture2D> pictures[2];
	Com<ID3D11ShaderResourceView> views[2];
	int width = 0, height = 0;
	Com<ID3D11Texture2D> cells;
	Com<ID3D11ShaderResourceView> cells_view;

public:
	xrt_camera_fisheye sensors[2] = {};
	double widest[2] = {};
	std::string problem; //!< Empty when everything works.

	Painter(ID3D11Device *d, ID3D11DeviceContext *c);

	void
	set_sensors(const xrt_camera_fisheye (&s)[2]);
	//! One byte a pixel, rows without gaps.
	bool
	load(const uint8_t *left, const uint8_t *right, int w, int h);
	//! The painted space and the line that is being drawn.
	bool
	load(const Canvas &canvas);
	//! Whether the cameras see any of this panel from here.
	bool
	reaches(const Panel &panel, const Frame &head) const;
	/*!
	 * Paints both eyes' pictures of the panel, side by side. Each eye gets what the camera on its side sees, and the
	 * other camera's picture where that one ends. What no camera sees stays transparent.
	 *
	 * The floor also gets the grid and the painted space. They are in the same picture, because SteamVR draws two
	 * pictures at the same place in a different order from one moment to the next.
	 *
	 * @param head  Where the head was when the cameras took the picture. The lines are smoothed for a view from there.
	 */
	bool
	draw(ID3D11Texture2D *target, const Panel &panel, const Frame &head, const Layers &layers = {});
};

} // namespace rift_s::room
