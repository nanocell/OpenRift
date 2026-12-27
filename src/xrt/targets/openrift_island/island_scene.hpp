// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws the moving island with Direct3D 11.
 */
#pragma once

#include "island_life.hpp"

#include <d3d11.h>
#include <wrl/client.h>

#include <filesystem>
#include <memory>
#include <vector>

namespace island {

using Microsoft::WRL::ComPtr;

//! Throws std::runtime_error, saying @p what, when a Direct3D call has failed.
void
check(HRESULT result, const char *what);

//! What one eye is drawn into, with smooth edges.
struct Target
{
	unsigned width = 0, height = 0;
	ComPtr<ID3D11Texture2D> smooth, depth, finished; //!< finished has the picture after finish().
	ComPtr<ID3D11RenderTargetView> color_view;
	ComPtr<ID3D11DepthStencilView> depth_view;

	Target(ID3D11Device *device, unsigned w, unsigned h);
	void
	begin(ID3D11DeviceContext *context);
	void
	finish(ID3D11DeviceContext *context);
};

//! A controller, or anything else that SteamVR has a model for.
struct Model
{
	struct Corner
	{
		float place[3], normal[3], at[2];
	};
	ComPtr<ID3D11Buffer> corners, indices;
	ComPtr<ID3D11ShaderResourceView> texture;
	unsigned count = 0;
};

class Scene
{
	struct Impl;
	std::unique_ptr<Impl> impl;

public:
	//! @p folder has island.motion and island.png.
	Scene(ID3D11Device *device, const std::filesystem::path &folder);
	~Scene();

	const Surroundings &
	surroundings() const;

	//! Moves everything to a time in seconds. Once for both eyes. @p brightness from 0 to 1 is for all colours.
	void
	move(ID3D11DeviceContext *context, double time, const Animals &animals, float brightness = 1);

	//! Draws into the target that is set. @p eye is where the viewer is.
	void
	draw(ID3D11DeviceContext *context, const Projection &view, Vec eye);

	//! The edges of all triangles, strong up to @p from metres away and gone at @p to. For OpenRift's logo.
	struct Wires
	{
		float from, to, strength, width; //!< Metres, metres, 0 to 1, pixels.
	};
	//! After draw(), with the same view.
	void
	draw_wires(ID3D11DeviceContext *context, const Projection &view, Vec eye, const Wires &wires);

	std::unique_ptr<Model>
	make_model(const Model::Corner *corners, unsigned corner_count, const uint16_t *indices, unsigned index_count,
	           const D3D11_TEXTURE2D_DESC &texture, const D3D11_SUBRESOURCE_DATA &pixels);
	//! After draw(), with the same view.
	void
	draw_model(ID3D11DeviceContext *context, const Model &model, const Pose &pose);
};

} // namespace island
