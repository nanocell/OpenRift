// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Paints what the cameras see on the panels of the room, with the graphics card.
 */
#include "rift_s_room_painter.hpp"

#include <d3dcompiler.h>

#include <cstring>

namespace rift_s::room {

namespace {

constexpr double kPixelAngle = 1.0 / 800; //!< What a pixel of the headset covers, in radians.

//! As in the shader.
struct Constants
{
	float sensor_from_panel[2][3][4]; //!< For (x, y, 1, 0) on the panel.
	float lens[2][4];                 //!< fx, fy, cx, cy
	float bend[2][8];                 //!< k1 to k6, p1, p2
	float panel[4];                   //!< Width and height in metres, pixels of one eye.
	float picture[4];                 //!< Size of a sensor's picture, and the widest angle of both lenses.
	float form[4];                    //!< Distance of the walls that end the floor or 0, corner angle, checks, cameras.
	float grid[2][4];                 //!< For (x, y, 1, 0) on the panel: right and forward on the grid.
	float canvas[2][4];               //!< The same for the place in the canvas, from 0 to 1.
	float eye[4];                     //!< Above which point of the panel, how high, angle of a pixel of the headset.
	float lines[4];                   //!< Whether there is a grid, whether there is a canvas.
};
static_assert(sizeof(Constants) % 16 == 0);

const char kShader[] = R"(
cbuffer Constants : register(b0)
{
	float4 sensor_from_panel[6];
	float4 lens[2];
	float4 bend[4];
	float4 panel;
	float4 picture;
	float4 form;
	float4 grid[2];
	float4 canvas[2];
	float4 eye;
	float4 lines;
};
Texture2D<float> left : register(t0);
Texture2D<float> right : register(t1);
Texture2D<float4> cells : register(t2);
SamplerState smooth : register(s0);

float4 cover(uint i : SV_VertexID) : SV_Position
{
	return float4(i == 1 ? 3 : -1, i == 2 ? 3 : -1, 0, 1);
}

// The brightness, and how much this camera can say about it: 1 inside its picture, falling to 0 at the edge.
float2 look(int c, float2 at)
{
	float3 p = float3(dot(sensor_from_panel[c * 3].xyz, float3(at, 1)), dot(sensor_from_panel[c * 3 + 1].xyz, float3(at, 1)),
	                  dot(sensor_from_panel[c * 3 + 2].xyz, float3(at, 1)));
	float away = length(p.xy), theta = atan2(away, p.z), t2 = theta * theta;
	float2 uv = away > 1e-6 ? p.xy * (theta / away) : float2(0, 0);
	float4 a = bend[c * 2], b = bend[c * 2 + 1];
	float radial = 1 + t2 * (a.x + t2 * (a.y + t2 * (a.z + t2 * (a.w + t2 * (b.x + t2 * b.y)))));
	float2 bent = uv * radial + 2 * b.zw * uv.x * uv.y + b.wz * (t2 + 2 * uv * uv);
	float2 pixel = bent * lens[c].xy + lens[c].zw;
	float2 inside = min(pixel, picture.xy - 1 - pixel);
	float sure = p.z > 0 ? saturate(min(inside.x, inside.y) / 24) * saturate((picture[2 + c] - theta) / 0.05) : 0;
	float2 place = (pixel + 0.5) / picture.xy;
	return float2(c == 0 ? left.SampleLevel(smooth, place, 0) : right.SampleLevel(smooth, place, 0), sure);
}

// How much of a stretch of this length around the point is on lines of this width. A line that is thinner than a pixel
// gets fainter instead of coming and going.
float2 on_lines(float2 at, float step, float thick, float2 stretch)
{
	float2 off = abs(at - step * round(at / step));
	return saturate((min(off + stretch / 2, thick / 2) - max(off - stretch / 2, -thick / 2)) / stretch);
}

float both(float2 a)
{
	return max(a.x, a.y);
}

// Lines every metre, fainter ones every half and still fainter ones every quarter, and an arrow that points forward.
float4 grid_at(float2 at)
{
	float3 there = float3(at, 1);
	float2 place = float2(dot(grid[0].xyz, there), dot(grid[1].xyz, there)); // Right, forward.
	// How much of the floor a pixel of the headset covers, away from the eye and across.
	float2 way = at - eye.xy;
	float flat = length(way), far2 = flat * flat + eye.z * eye.z;
	way = flat > 1e-4 ? way / flat : float2(0, 1);
	way = float2(dot(grid[0].xy, way), dot(grid[1].xy, way));
	float away = far2 / eye.z * eye.w, across = sqrt(far2) * eye.w;
	float2 stretch = max(sqrt(away * away * way * way + across * across * way.yx * way.yx), panel.x / panel.z);

	float a = max(0.6 * both(on_lines(place, 1, 0.010, stretch)),
	              max(0.35 * both(on_lines(place, 0.5, 0.006, stretch)), 0.25 * both(on_lines(place, 0.25, 0.006, stretch))));
	float2 edge = panel.xy / 2 - abs(at);
	a *= saturate((6 - length(place)) / 2.5) * saturate(min(edge.x, edge.y) / 0.5);
	// The arrow, from half a metre to a metre and a half ahead.
	float side = abs(place.x);
	float shaft = saturate((0.045 - side) / stretch.x + 0.5) * saturate((place.y - 0.45) / stretch.y + 0.5) *
	              saturate((1.15 - place.y) / stretch.y + 0.5);
	float head = saturate(((1.5 - place.y) * 0.6 - side) / stretch.x + 0.5) * saturate((place.y - 1.1) / stretch.y + 0.5);
	float arrow = max(shaft, head);
	float3 colour = lerp(float3(80, 215, 255), float3(255, 205, 60), arrow) / 255;
	a = lerp(a, 0.6, arrow);
	return float4(colour * a, a);
}

float4 over(float4 above, float4 below)
{
	return above + below * (1 - above.a);
}

// What there is without lines: the cameras' picture or the checks.
float4 room(int side, float2 at)
{
	float shown = 1;
	if (form.x > 0) {
		// The floor ends at the walls. Their distance in the direction of this point:
		float turn = atan2(at.x, at.y);
		turn -= form.y * round(turn / form.y);
		shown = saturate((form.x - length(at) * cos(turn)) * panel.z / panel.x + 0.5);
	}
	if (shown <= 0 || form.z + form.w <= 0)
		return 0;
	if (form.z > 0) {
		float2 field = floor(at / 0.5);
		float grey = frac((field.x + field.y) / 2) > 0.25 ? 0.62 : 0.3;
		return float4(grey, grey, grey, 1) * shown;
	}
	float2 own = look(side, at), other = look(1 - side, at);
	float rest = (1 - own.y) * other.y;
	float grey = own.x * own.y + other.x * rest;
	return float4(grey, grey, grey, own.y + rest) * shown;
}

float4 paint(float4 position : SV_Position) : SV_Target
{
	int side = position.x < panel.z ? 0 : 1;
	float2 part = float2(position.x - side * panel.z, position.y) / panel.zw;
	float2 at = float2(part.x - 0.5, 0.5 - part.y) * panel.xy;
	float4 result = room(side, at);
	if (lines.x > 0)
		result = over(grid_at(at), result);
	if (lines.y > 0) {
		float2 place = float2(dot(canvas[0].xyz, float3(at, 1)), dot(canvas[1].xyz, float3(at, 1)));
		if (all(place > 0) && all(place < 1))
			result = over(cells.SampleLevel(smooth, place, 0), result);
	}
	return result;
}
)";

} // namespace

Painter::Painter(ID3D11Device *d, ID3D11DeviceContext *c) : device(d), context(c)
{
	if (!device || !context) {
		problem = "no graphics card";
		return;
	}
	auto compile = [&](const char *entry, const char *kind) {
		Com<ID3DBlob> code, errors;
		const HRESULT result = D3DCompile(kShader, sizeof(kShader) - 1, "room", nullptr, nullptr, entry, kind,
		                                  D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &code, &errors);
		if (FAILED(result) && problem.empty())
			problem = std::string(entry) + ": " + (errors ? static_cast<const char *>(errors->GetBufferPointer()) : "failed");
		return SUCCEEDED(result) ? code : nullptr;
	};
	auto check = [&](HRESULT result, const char *what) {
		if (FAILED(result) && problem.empty())
			problem = what;
	};
	const auto vertex = compile("cover", "vs_5_0"), pixel = compile("paint", "ps_5_0");
	if (!vertex || !pixel)
		return;
	check(device->CreateVertexShader(vertex->GetBufferPointer(), vertex->GetBufferSize(), nullptr, &cover), "vertex shader");
	check(device->CreatePixelShader(pixel->GetBufferPointer(), pixel->GetBufferSize(), nullptr, &paint), "pixel shader");
	D3D11_BUFFER_DESC about = {};
	about.ByteWidth = sizeof(Constants);
	about.Usage = D3D11_USAGE_DEFAULT;
	about.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
	check(device->CreateBuffer(&about, nullptr, &constants), "constants");
	D3D11_SAMPLER_DESC sampler = {};
	sampler.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
	sampler.AddressU = sampler.AddressV = sampler.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
	sampler.MaxLOD = D3D11_FLOAT32_MAX;
	check(device->CreateSamplerState(&sampler, &smooth), "sampler");
	D3D11_RASTERIZER_DESC raster = {};
	raster.FillMode = D3D11_FILL_SOLID;
	raster.CullMode = D3D11_CULL_NONE;
	raster.DepthClipEnable = TRUE;
	check(device->CreateRasterizerState(&raster, &both_sides), "rasterizer");
}

void
Painter::set_sensors(const xrt_camera_fisheye (&s)[2])
{
	for (int i = 0; i < 2; i++) {
		sensors[i] = s[i];
		widest[i] = widest_angle(s[i]);
	}
}

bool
Painter::load(const uint8_t *left, const uint8_t *right, int w, int h)
{
	if (!problem.empty())
		return false;
	for (int i = 0; i < 2; i++) {
		if (!pictures[i] || w != width || h != height) {
			D3D11_TEXTURE2D_DESC about = {};
			about.Width = UINT(w);
			about.Height = UINT(h);
			about.MipLevels = about.ArraySize = about.SampleDesc.Count = 1;
			about.Format = DXGI_FORMAT_R8_UNORM;
			about.Usage = D3D11_USAGE_DEFAULT;
			about.BindFlags = D3D11_BIND_SHADER_RESOURCE;
			if (FAILED(device->CreateTexture2D(&about, nullptr, pictures[i].ReleaseAndGetAddressOf())) ||
			    FAILED(device->CreateShaderResourceView(pictures[i].Get(), nullptr, views[i].ReleaseAndGetAddressOf()))) {
				problem = "no texture for the cameras";
				return false;
			}
		}
		context->UpdateSubresource(pictures[i].Get(), 0, nullptr, i == 0 ? left : right, UINT(w), 0);
	}
	width = w;
	height = h;
	return true;
}

bool
Painter::load(const Canvas &canvas)
{
	if (!problem.empty())
		return false;
	constexpr int size = Canvas::kSize;
	const auto &painted = canvas.cells();
	std::vector<uint8_t> rgba(size_t(size) * size * 4);
	auto put = [&](size_t i, int r, int g, int b, double a) {
		// Multiplied by the opacity.
		const int values[4] = {r, g, b, 255};
		for (size_t k = 0; k < 4; k++)
			rgba[i * 4 + k] = uint8_t(std::lround(values[k] * a));
	};
	for (int z = 0; z < size; z++)
		for (int x = 0; x < size; x++) {
			const size_t i = size_t(z) * size + x;
			if (!painted[i])
				continue;
			bool edge = x < 2 || z < 2 || x >= size - 2 || z >= size - 2;
			for (int k = 1; k <= 2 && !edge; k++)
				edge = !painted[i - k] || !painted[i + k] || !painted[i - size_t(k) * size] || !painted[i + size_t(k) * size];
			put(i, edge ? 255 : 60, edge ? 255 : 170, 255, edge ? 0.9 : 0.2);
		}
	const auto &line = canvas.stroke;
	for (size_t i = 0; i < line.size(); i++) {
		const Point a = line[i], b = line[std::min(i + 1, line.size() - 1)];
		const int steps = 1 + int(distance(a, b) / Canvas::kCell);
		for (int s = 0; s <= steps; s++) {
			const double t = double(s) / steps;
			const int at = canvas.cell({a.x + (b.x - a.x) * t, a.z + (b.z - a.z) * t});
			if (at < 0)
				continue;
			const int cx = at % size, cz = at / size;
			for (int z = std::max(0, cz - 1); z <= std::min(size - 1, cz + 1); z++)
				for (int x = std::max(0, cx - 1); x <= std::min(size - 1, cx + 1); x++)
					put(size_t(z) * size + x, 255, 205, 60, 1);
		}
	}
	if (!cells_view) {
		D3D11_TEXTURE2D_DESC about = {};
		about.Width = about.Height = UINT(size);
		about.MipLevels = about.ArraySize = about.SampleDesc.Count = 1;
		about.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
		about.Usage = D3D11_USAGE_DEFAULT;
		about.BindFlags = D3D11_BIND_SHADER_RESOURCE;
		if (FAILED(device->CreateTexture2D(&about, nullptr, &cells)) ||
		    FAILED(device->CreateShaderResourceView(cells.Get(), nullptr, &cells_view))) {
			problem = "no texture for the painted space";
			return false;
		}
	}
	context->UpdateSubresource(cells.Get(), 0, nullptr, rgba.data(), UINT(size) * 4, 0);
	return true;
}

bool
Painter::reaches(const Panel &panel, const Frame &head) const
{
	for (int i = 0; i < 2; i++)
		if (in_picture(panel, sensors[i], widest[i], head * head_from_sensor(sensors[i]), width, height))
			return true;
	return false;
}

bool
Painter::draw(ID3D11Texture2D *target, const Panel &panel, const Frame &head, const Layers &layers)
{
	if (!problem.empty() || !target || (layers.room == Layers::Cameras && !views[1]) || (layers.canvas && !cells_view))
		return false;
	Constants now = {};
	for (int c = 0; c < 2; c++) {
		const auto &sensor = sensors[c];
		const Frame there = head * head_from_sensor(sensor);
		const Vec x = there.turn_in(panel.place.x), y = there.turn_in(panel.place.y), at = there.in(panel.place.at);
		for (int row = 0; row < 3; row++) {
			now.sensor_from_panel[c][row][0] = float(x[row]);
			now.sensor_from_panel[c][row][1] = float(y[row]);
			now.sensor_from_panel[c][row][2] = float(at[row]);
		}
		const float lens[4] = {sensor.fx, sensor.fy, sensor.cx, sensor.cy};
		memcpy(now.lens[c], lens, sizeof(lens));
		memcpy(now.bend[c], sensor.k, sizeof(sensor.k));
		now.bend[c][6] = sensor.p1;
		now.bend[c][7] = sensor.p2;
		now.picture[2 + c] = float(widest[c]);
	}
	now.panel[0] = float(panel.width);
	now.panel[1] = float(panel.height);
	now.panel[2] = float(panel.pixels_x);
	now.panel[3] = float(panel.pixels_y);
	now.picture[0] = float(width);
	now.picture[1] = float(height);
	now.form[0] = panel.kind == Panel::Wall ? 0.f : float(kWallDistance);
	now.form[1] = float(2 * 3.14159265358979323846 / kWalls);
	now.form[2] = layers.room == Layers::Checks ? 1.f : 0.f;
	now.form[3] = layers.room == Layers::Cameras ? 1.f : 0.f;
	auto lead = [&](float (&rows)[2][4], const Frame &to, double scale, double flip, double shift) {
		const Vec x = to.turn_in(panel.place.x), y = to.turn_in(panel.place.y), at = to.in(panel.place.at);
		for (size_t row = 0; row < 2; row++) {
			const double s = row == 0 ? scale : scale * flip;
			rows[row][0] = float(x[row] * s);
			rows[row][1] = float(y[row] * s);
			rows[row][2] = float(at[row] * s + shift);
		}
	};
	if (layers.grid) {
		lead(now.grid, *layers.grid, 1, 1, 0);
		now.lines[0] = 1;
	}
	if (layers.canvas) {
		lead(now.canvas, lying(0, *layers.canvas, panel.place.at[1]), 1 / (Canvas::kSize * Canvas::kCell), -1, 0.5);
		now.lines[1] = 1;
	}
	const Vec eye = panel.place.in(head.at);
	now.eye[0] = float(eye[0]);
	now.eye[1] = float(eye[1]);
	now.eye[2] = float(std::max(std::abs(eye[2]), 0.3));
	now.eye[3] = float(kPixelAngle);

	Com<ID3D11RenderTargetView> view;
	if (FAILED(device->CreateRenderTargetView(target, nullptr, &view))) {
		problem = "cannot draw into the overlay's texture";
		return false;
	}
	context->UpdateSubresource(constants.Get(), 0, nullptr, &now, 0, 0);
	const D3D11_VIEWPORT whole = {0, 0, float(2 * panel.pixels_x), float(panel.pixels_y), 0, 1};
	ID3D11RenderTargetView *targets[] = {view.Get()};
	ID3D11ShaderResourceView *sources[] = {views[0].Get(), views[1].Get(), cells_view.Get()};
	context->ClearState();
	context->OMSetRenderTargets(1, targets, nullptr);
	context->RSSetViewports(1, &whole);
	context->RSSetState(both_sides.Get());
	context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
	context->VSSetShader(cover.Get(), nullptr, 0);
	context->PSSetShader(paint.Get(), nullptr, 0);
	context->PSSetConstantBuffers(0, 1, constants.GetAddressOf());
	context->PSSetShaderResources(0, 3, sources);
	context->PSSetSamplers(0, 1, smooth.GetAddressOf());
	context->Draw(3, 0);
	context->ClearState();
	return true;
}

} // namespace rift_s::room
