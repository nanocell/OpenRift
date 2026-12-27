// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws the moving island with Direct3D 11.
 *
 * The island itself comes from scripts/render_island.py with its light and shadows in the texture. Trees, water,
 * boats and clouds are moved by the vertex shader. The animals are lit here, by the same sun.
 */
#include "island_scene.hpp"

#include <d3dcompiler.h>
#include <wincodec.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>

namespace island {

namespace {

const char kShaders[] = R"(
cbuffer Frame : register(b0)
{
	row_major float4x4 view;
	float4 eye; // and the time
	float4 light; // How bright everything is.
	float4 wires; // Where the lines begin to fade and are gone, in metres from the eye, how strong and how wide in pixels.
};
cbuffer Thing : register(b1)
{
	row_major float3x4 thing;
};
// For the lines between the corners, every corner tells which of the three it is.
#ifdef WIRES
#define WIRE_CORNER float3 corner : CORNER;
#define WIRE_INPUT , uint number : SV_VertexID
#define WIRE_SET o.corner = float3(number % 3 == 0, number % 3 == 1, number % 3 == 2);
#else
#define WIRE_CORNER
#define WIRE_INPUT
#define WIRE_SET
#endif
Texture2D picture : register(t0);
SamplerState linear_sampler : register(s0);

static const float3 kSun = normalize(float3(-0.80, 0.62, 0.42));
static const float3 kSunLight = float3(1.0, 0.85, 0.60) * 0.86;
static const float3 kSkyLight = float3(0.457, 0.672, 0.855) * 0.62;
static const float3 kHaze = float3(0.624, 0.791, 0.855);
static const float3 kDeep = float3(0.03, 0.36, 0.43);

float3 sky(float up)
{
	return lerp(kHaze, float3(0.105, 0.367, 0.658), saturate(up * 1.4));
}

struct Corner
{
	float3 place : PLACE;
	float2 at : AT;
	float3 tint : TINT; // Without a texture the colour, otherwise a phase in x.
	float4 motion : MOTION;
};
struct Drawn
{
	float4 position : SV_Position;
	float3 world : WORLD;
	float2 at : AT;
	nointerpolation float3 tint : TINT;
	float clear : CLEAR;
	WIRE_CORNER
};

float hash(float2 p)
{
	return frac(sin(dot(floor(p * 50 + 0.5), float2(0.129898, 0.78233))) * 43758.547);
}

Drawn vs_island(Corner c WIRE_INPUT)
{
	float time = eye.w;
	float3 p = c.place;
	int kind = (int)(c.motion.x + 0.5);
	Drawn o;
	o.clear = 1;
	if (kind == 1) { // Trees and grass in the wind, which comes in gusts from the left.
		float phase = c.motion.z;
		float gust = 0.65 + 0.35 * sin(time * 0.23 + phase * 0.4);
		float bend = c.motion.y * gust * (0.55 + 0.75 * sin(time * 1.05 - phase) + 0.25 * sin(time * 2.3 - phase * 1.7));
		p.x += bend;
		p.z += 0.35 * c.motion.y * gust * sin(time * 0.8 - phase * 1.3);
		p.y += c.motion.w * gust * (0.8 * sin(time * 1.9 + c.tint.x) + 0.4 * sin(time * 3.7 + c.tint.x * 1.9));
	} else if (kind == 2) { // Water: every corner bobs, and a slow swell runs towards the beach.
		float r = length(p.xz), own = hash(p.xz) * 6.2832;
		float bob = sin(time * (0.75 + 0.5 * hash(p.zx + 7)) + own);
		float swell = sin(r * (r < 16 ? 0.9 : 0.35) + time * 0.9 + 2 * sin(atan2(p.z, p.x) * 2));
		p.y += c.motion.y * (0.85 * bob + 0.75 * swell);
		o.clear = c.motion.z;
	} else if (kind == 3) { // Clouds drift slowly.
		float a = 0.07 * sin(time * 0.012), s = sin(a), k = cos(a);
		p.xz = float2(k * p.x + s * p.z, -s * p.x + k * p.z);
	} else if (kind == 4) { // Boats: a roll, a pitch and up and down.
		float t = time + c.motion.z;
		p.x += c.motion.y * sin(t * 0.9);
		p.z += 0.5 * c.motion.y * sin(t * 0.7 + 1);
		p.y += c.motion.w * sin(t * 1.1);
	}
	o.position = mul(view, float4(p, 1));
	o.world = p;
	o.at = c.at;
	o.tint = c.tint;
	WIRE_SET
	return o;
}

float4 ps_island(Drawn i) : SV_Target
{
	float3 baked = picture.SampleLevel(linear_sampler, max(i.at, 0), 0).rgb;
	return float4((i.at.x < 0 ? i.tint : baked) * light.x, 1);
}

float3 flat_normal(float3 world)
{
	float3 n = normalize(cross(ddx(world), ddy(world)));
	return dot(n, eye.xyz - world) < 0 ? -n : n;
}

float4 ps_water(Drawn i) : SV_Target
{
	float3 baked = picture.SampleLevel(linear_sampler, i.at, 0).rgb;
	float3 n = flat_normal(i.world);
	n = n.y < 0 ? -n : n;
	float3 to_eye = normalize(eye.xyz - i.world);
	float away = smoothstep(30, 92, length(i.world.xz));
	// The texture has the light on level water. Slopes towards the sun get more.
	float3 c = baked * clamp(1 + 2.2 * (dot(n, kSun) - kSun.y) * (1 - away), 0.6, 1.5);
	float mirror = 0.02 + 0.98 * pow(1 - saturate(dot(n, to_eye)), 5);
	float3 back = reflect(-to_eye, n);
	c = lerp(c, sky(abs(back.y)), mirror * 0.38 * (1 - away));
	c += kSunLight * pow(saturate(dot(back, kSun)), 90) * 0.9 * (1 - away);
	return float4(c * light.x, saturate(max(i.clear, mirror * 0.8)));
}

struct Placed
{
	float3 place : PLACE;
	float3 color : COLOR;
	float4 row0 : ROW0;
	float4 row1 : ROW1;
	float4 row2 : ROW2;
	float4 tint : TINT;
	float4 more : MORE;
};
struct Animal
{
	float4 position : SV_Position;
	float3 world : WORLD;
	nointerpolation float3 color : COLOR;
	nointerpolation float2 more : MORE;
	WIRE_CORNER
};

Animal vs_animal(Placed c WIRE_INPUT)
{
	Animal o;
	float4 p = float4(c.place, 1);
	o.world = float3(dot(c.row0, p), dot(c.row1, p), dot(c.row2, p));
	o.position = mul(view, float4(o.world, 1));
	o.color = c.color * c.tint.rgb;
	o.more = float2(c.tint.a, c.more.x);
	WIRE_SET
	return o;
}

float4 ps_animal(Animal i) : SV_Target
{
	float3 n = flat_normal(i.world);
	float3 c = i.color * (kSunLight * saturate(dot(n, kSun)) + kSkyLight * (0.75 + 0.35 * n.y));
	c = lerp(c, kDeep, i.more.x);
	c = lerp(c, kHaze, 0.62 * smoothstep(16, 92, length(i.world.xz)));
	return float4(c * light.x, i.more.y);
}

struct ModelCorner
{
	float3 place : PLACE;
	float3 normal : NORMAL;
	float2 at : AT;
};
struct ModelDrawn
{
	float4 position : SV_Position;
	float3 normal : NORMAL;
	float2 at : AT;
};

ModelDrawn vs_model(ModelCorner c)
{
	ModelDrawn o;
	o.position = mul(view, float4(mul(thing, float4(c.place, 1)), 1));
	o.normal = mul((float3x3)thing, c.normal);
	o.at = c.at;
	return o;
}

float4 ps_model(ModelDrawn i) : SV_Target
{
	float3 n = normalize(i.normal);
	return float4(picture.Sample(linear_sampler, i.at).rgb * (kSunLight * saturate(dot(n, kSun)) + kSkyLight * (0.9 + 0.3 * n.y)) * light.x, 1);
}

#ifdef WIRES
float4 wire(float3 corner, float3 world)
{
	float3 pixels = corner / max(fwidth(corner), 1e-6);
	float edge = min(pixels.x, min(pixels.y, pixels.z));
	float away = 1 - smoothstep(wires.x, wires.y, length(world.xz - eye.xz));
	// Half of each line belongs to the triangle on its other side.
	return float4(0.93, 1.0, 1.0, saturate(wires.w * 0.5 + 0.5 - edge) * away * wires.z);
}
float4 ps_island_wires(Drawn i) : SV_Target
{
	return wire(i.corner, i.world);
}
float4 ps_animal_wires(Animal i) : SV_Target
{
	return wire(i.corner, i.world);
}
#endif
)";

ComPtr<ID3DBlob>
compile(const char *entry, const char *kind, bool wires = false)
{
	const D3D_SHADER_MACRO with_wires[] = {{"WIRES", "1"}, {nullptr, nullptr}};
	ComPtr<ID3DBlob> code, errors;
	const HRESULT result = D3DCompile(kShaders, sizeof(kShaders) - 1, "island", wires ? with_wires : nullptr, nullptr, entry, kind,
	                                  D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &code, &errors);
	if (FAILED(result))
		throw std::runtime_error(std::string("shader ") + entry + ": " +
		                         (errors ? static_cast<const char *>(errors->GetBufferPointer()) : "failed"));
	return code;
}

std::vector<char>
read_file(const std::filesystem::path &path)
{
	std::ifstream stream(path, std::ios::binary | std::ios::ate);
	const auto size = stream ? std::streamoff(stream.tellg()) : 0;
	if (size <= 0 || size > 64 * 1024 * 1024)
		throw std::runtime_error("cannot read " + path.filename().string());
	std::vector<char> bytes(size_t(size), 0);
	stream.seekg(0);
	if (!stream.read(bytes.data(), size))
		throw std::runtime_error("cannot read " + path.filename().string());
	return bytes;
}

ComPtr<ID3D11Buffer>
make_buffer(ID3D11Device *device, const void *data, size_t size, UINT bind)
{
	D3D11_BUFFER_DESC about = {};
	about.ByteWidth = UINT(size);
	about.Usage = data ? D3D11_USAGE_IMMUTABLE : D3D11_USAGE_DYNAMIC;
	about.BindFlags = bind;
	about.CPUAccessFlags = data ? 0 : D3D11_CPU_ACCESS_WRITE;
	D3D11_SUBRESOURCE_DATA start = {data, 0, 0};
	ComPtr<ID3D11Buffer> buffer;
	check(device->CreateBuffer(&about, data ? &start : nullptr, &buffer), "a buffer");
	return buffer;
}

void
refill(ID3D11DeviceContext *context, ID3D11Buffer *buffer, const void *data, size_t size)
{
	D3D11_MAPPED_SUBRESOURCE mapped = {};
	check(context->Map(buffer, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped), "Map");
	memcpy(mapped.pData, data, size);
	context->Unmap(buffer, 0);
}

ComPtr<ID3D11ShaderResourceView>
read_picture(ID3D11Device *device, const std::filesystem::path &path)
{
	ComPtr<IWICImagingFactory> factory;
	check(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&factory)), "WIC");
	ComPtr<IWICBitmapDecoder> decoder;
	check(factory->CreateDecoderFromFilename(path.c_str(), nullptr, GENERIC_READ, WICDecodeMetadataCacheOnDemand, &decoder),
	      "the island's picture");
	ComPtr<IWICBitmapFrameDecode> frame;
	ComPtr<IWICFormatConverter> pixels;
	check(decoder->GetFrame(0, &frame), "the island's picture");
	check(factory->CreateFormatConverter(&pixels), "WIC");
	check(pixels->Initialize(frame.Get(), GUID_WICPixelFormat32bppRGBA, WICBitmapDitherTypeNone, nullptr, 0, WICBitmapPaletteTypeCustom),
	      "the island's picture");
	UINT width = 0, height = 0;
	check(pixels->GetSize(&width, &height), "the island's picture");
	std::vector<BYTE> bytes(size_t(width) * height * 4);
	check(pixels->CopyPixels(nullptr, width * 4, UINT(bytes.size()), bytes.data()), "the island's picture");
	D3D11_TEXTURE2D_DESC about = {width, height, 1, 1, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, {1, 0}, D3D11_USAGE_IMMUTABLE, D3D11_BIND_SHADER_RESOURCE, 0, 0};
	D3D11_SUBRESOURCE_DATA start = {bytes.data(), width * 4, 0};
	ComPtr<ID3D11Texture2D> texture;
	ComPtr<ID3D11ShaderResourceView> view;
	check(device->CreateTexture2D(&about, &start, &texture), "a texture");
	check(device->CreateShaderResourceView(texture.Get(), nullptr, &view), "a texture");
	return view;
}

struct Corner
{
	float place[3], at[2], tint[3], motion[4];
};
static_assert(sizeof(Corner) == 48);
static_assert(sizeof(Instance) == 80);

struct FrameData
{
	Projection view;
	float eye[4];
	float light[4];
	float wires[4];
};
constexpr size_t kMostInstances = 1024;

} // namespace

void
check(HRESULT result, const char *what)
{
	if (SUCCEEDED(result))
		return;
	char text[160];
	snprintf(text, sizeof(text), "%s failed, error 0x%08lx", what, (unsigned long)result);
	throw std::runtime_error(text);
}

Target::Target(ID3D11Device *device, unsigned w, unsigned h) : width(w), height(h)
{
	D3D11_TEXTURE2D_DESC about = {w, h, 1, 1, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, {4, 0}, D3D11_USAGE_DEFAULT, D3D11_BIND_RENDER_TARGET, 0, 0};
	check(device->CreateTexture2D(&about, nullptr, &smooth), "the eye's picture");
	check(device->CreateRenderTargetView(smooth.Get(), nullptr, &color_view), "the eye's picture");
	about.Format = DXGI_FORMAT_D32_FLOAT;
	about.BindFlags = D3D11_BIND_DEPTH_STENCIL;
	check(device->CreateTexture2D(&about, nullptr, &depth), "the eye's depth");
	check(device->CreateDepthStencilView(depth.Get(), nullptr, &depth_view), "the eye's depth");
	about.Format = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
	about.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
	about.SampleDesc.Count = 1;
	check(device->CreateTexture2D(&about, nullptr, &finished), "the eye's picture");
}

void
Target::begin(ID3D11DeviceContext *context)
{
	const float color[4] = {0.62f, 0.79f, 0.86f, 1};
	const D3D11_VIEWPORT all = {0, 0, float(width), float(height), 0, 1};
	context->ClearRenderTargetView(color_view.Get(), color);
	context->ClearDepthStencilView(depth_view.Get(), D3D11_CLEAR_DEPTH, 1, 0);
	context->OMSetRenderTargets(1, color_view.GetAddressOf(), depth_view.Get());
	context->RSSetViewports(1, &all);
}

void
Target::finish(ID3D11DeviceContext *context)
{
	context->ResolveSubresource(finished.Get(), 0, smooth.Get(), 0, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB);
}

struct Scene::Impl
{
	ComPtr<ID3D11Device> device;
	ComPtr<ID3D11Buffer> island, shapes, instances, frame, thing;
	ComPtr<ID3D11VertexShader> vs_island_wires, vs_animal_wires;
	ComPtr<ID3D11PixelShader> ps_island_wires, ps_animal_wires;
	ComPtr<ID3D11RasterizerState> wire_rasterizer;
	ComPtr<ID3D11VertexShader> vs_island, vs_animal, vs_model;
	ComPtr<ID3D11PixelShader> ps_island, ps_water, ps_animal, ps_model;
	ComPtr<ID3D11InputLayout> island_layout, animal_layout, model_layout;
	ComPtr<ID3D11ShaderResourceView> picture;
	ComPtr<ID3D11SamplerState> sampler;
	ComPtr<ID3D11RasterizerState> rasterizer;
	ComPtr<ID3D11DepthStencilState> solid_depth, clear_depth;
	ComPtr<ID3D11BlendState> blend;
	UINT solid = 0, water = 0;
	double time = 0;
	Surroundings around;
	float brightness = 1;
	struct Range
	{
		UINT first = 0, count = 0, instance = 0, instance_count = 0;
	};
	std::array<Range, size_t(Shape::Count)> ranges;

	template <size_t N>
	void
	shaders(const char *vertex, ComPtr<ID3D11VertexShader> &vs, const D3D11_INPUT_ELEMENT_DESC (&parts)[N], ComPtr<ID3D11InputLayout> &layout)
	{
		const auto code = compile(vertex, "vs_5_0");
		check(device->CreateVertexShader(code->GetBufferPointer(), code->GetBufferSize(), nullptr, &vs), vertex);
		check(device->CreateInputLayout(parts, N, code->GetBufferPointer(), code->GetBufferSize(), &layout), vertex);
	}
	void
	shader(const char *pixel, ComPtr<ID3D11PixelShader> &ps)
	{
		const auto code = compile(pixel, "ps_5_0");
		check(device->CreatePixelShader(code->GetBufferPointer(), code->GetBufferSize(), nullptr, &ps), pixel);
	}

	void
	read_island(const std::filesystem::path &path)
	{
		const auto bytes = read_file(path);
		uint32_t counts[2] = {};
		constexpr size_t head = 8 + sizeof(counts) + sizeof(around.shore);
		if (bytes.size() < head || memcmp(bytes.data(), "RIFTISL1", 8) != 0)
			throw std::runtime_error("island.motion is of another version");
		memcpy(counts, bytes.data() + 8, sizeof(counts));
		memcpy(around.shore.data(), bytes.data() + 16, sizeof(around.shore));
		if (counts[0] > 1000000 || counts[1] > 1000000 || bytes.size() != head + size_t(counts[0] + counts[1]) * sizeof(Corner))
			throw std::runtime_error("island.motion is damaged");
		solid = counts[0], water = counts[1];
		island = make_buffer(device.Get(), bytes.data() + head, bytes.size() - head, D3D11_BIND_VERTEX_BUFFER);

		// The sand that people and the turtle walk on. It comes first in the file, before the islets further out.
		// It is looked up on a grid, because the triangles are many and everybody asks often.
		constexpr int n = 241;
		constexpr float reach = 12;
		constexpr float apart = 2 * reach / (n - 1);
		std::vector<float> heights(n * n, kWater - 0.5f);
		for (size_t i = 0; i + 2 < solid; i += 3) {
			Corner c[3];
			memcpy(c, bytes.data() + head + i * sizeof(Corner), sizeof(c));
			Vec t[3];
			for (int k = 0; k < 3; k++)
				t[k] = {c[k].place[0], c[k].place[1], c[k].place[2]};
			if (std::hypot(t[0].x, t[0].z) > 15)
				break;
			auto cell = [](float v) { return std::clamp((v + reach) / apart, 0.f, float(n - 1)); };
			const int left = int(std::ceil(cell(std::min({t[0].x, t[1].x, t[2].x})))), right = int(cell(std::max({t[0].x, t[1].x, t[2].x})));
			const int top = int(std::ceil(cell(std::min({t[0].z, t[1].z, t[2].z})))), bottom = int(cell(std::max({t[0].z, t[1].z, t[2].z})));
			const float d = (t[1].z - t[2].z) * (t[0].x - t[2].x) + (t[2].x - t[1].x) * (t[0].z - t[2].z);
			if (std::fabs(d) < 1e-9f)
				continue;
			for (int row = top; row <= bottom; row++)
				for (int column = left; column <= right; column++) {
					const float x = float(column) * apart - reach, z = float(row) * apart - reach;
					const float a = ((t[1].z - t[2].z) * (x - t[2].x) + (t[2].x - t[1].x) * (z - t[2].z)) / d;
					const float b = ((t[2].z - t[0].z) * (x - t[2].x) + (t[0].x - t[2].x) * (z - t[2].z)) / d;
					if (a >= -1e-4f && b >= -1e-4f && a + b <= 1.0001f)
						heights[size_t(row * n + column)] = a * t[0].y + b * t[1].y + (1 - a - b) * t[2].y;
				}
		}
		around.ground = [heights = std::move(heights)](float x, float z) {
			auto at = [](float v) { return std::fmin(float(n) - 1.001f, std::fmax(0.f, (v / reach + 1) / 2 * (n - 1))); };
			const float u = at(x), v = at(z);
			const int j = int(u), i = int(v);
			const float s = u - float(j), t = v - float(i);
			auto h = [&](int a, int b) { return heights[size_t(a * n + b)]; };
			return (h(i, j) * (1 - s) + h(i, j + 1) * s) * (1 - t) + (h(i + 1, j) * (1 - s) + h(i + 1, j + 1) * s) * t;
		};
	}
};

Scene::Scene(ID3D11Device *device, const std::filesystem::path &folder) : impl(std::make_unique<Impl>())
{
	Impl &s = *impl;
	s.device = device;
	s.read_island(folder / "island.motion");
	s.picture = read_picture(device, folder / "island.png");

	std::vector<ShapeCorner> corners;
	for (size_t i = 0; i < size_t(Shape::Count); i++) {
		const auto shape = make_shape(Shape(i));
		s.ranges[i].first = UINT(corners.size());
		s.ranges[i].count = UINT(shape.size());
		corners.insert(corners.end(), shape.begin(), shape.end());
	}
	s.shapes = make_buffer(device, corners.data(), corners.size() * sizeof(ShapeCorner), D3D11_BIND_VERTEX_BUFFER);
	s.instances = make_buffer(device, nullptr, kMostInstances * sizeof(Instance), D3D11_BIND_VERTEX_BUFFER);
	s.frame = make_buffer(device, nullptr, sizeof(FrameData), D3D11_BIND_CONSTANT_BUFFER);
	s.thing = make_buffer(device, nullptr, sizeof(Pose), D3D11_BIND_CONSTANT_BUFFER);

	constexpr auto each = D3D11_INPUT_PER_VERTEX_DATA, once = D3D11_INPUT_PER_INSTANCE_DATA;
	constexpr auto two = DXGI_FORMAT_R32G32_FLOAT, three = DXGI_FORMAT_R32G32B32_FLOAT, four = DXGI_FORMAT_R32G32B32A32_FLOAT;
	const D3D11_INPUT_ELEMENT_DESC island_parts[] = {
	    {"PLACE", 0, three, 0, 0, each, 0}, {"AT", 0, two, 0, 12, each, 0}, {"TINT", 0, three, 0, 20, each, 0}, {"MOTION", 0, four, 0, 32, each, 0}};
	const D3D11_INPUT_ELEMENT_DESC animal_parts[] = {
	    {"PLACE", 0, three, 0, 0, each, 0},  {"COLOR", 0, three, 0, 12, each, 0}, {"ROW", 0, four, 1, 0, once, 1}, {"ROW", 1, four, 1, 16, once, 1},
	    {"ROW", 2, four, 1, 32, once, 1},    {"TINT", 0, four, 1, 48, once, 1},   {"MORE", 0, four, 1, 64, once, 1}};
	const D3D11_INPUT_ELEMENT_DESC model_parts[] = {{"PLACE", 0, three, 0, 0, each, 0}, {"NORMAL", 0, three, 0, 12, each, 0}, {"AT", 0, two, 0, 24, each, 0}};
	s.shaders("vs_island", s.vs_island, island_parts, s.island_layout);
	s.shaders("vs_animal", s.vs_animal, animal_parts, s.animal_layout);
	s.shaders("vs_model", s.vs_model, model_parts, s.model_layout);
	s.shader("ps_island", s.ps_island);
	s.shader("ps_water", s.ps_water);
	s.shader("ps_animal", s.ps_animal);
	s.shader("ps_model", s.ps_model);

	D3D11_SAMPLER_DESC sampling = {};
	sampling.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
	sampling.AddressU = sampling.AddressV = sampling.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
	sampling.MaxLOD = D3D11_FLOAT32_MAX;
	check(device->CreateSamplerState(&sampling, &s.sampler), "a sampler");
	D3D11_RASTERIZER_DESC raster = {};
	raster.FillMode = D3D11_FILL_SOLID;
	raster.CullMode = D3D11_CULL_NONE; // Leaves, wings and sails have two sides.
	raster.DepthClipEnable = TRUE;
	raster.MultisampleEnable = TRUE;
	check(device->CreateRasterizerState(&raster, &s.rasterizer), "a rasterizer state");
	D3D11_DEPTH_STENCIL_DESC depth = {};
	depth.DepthEnable = TRUE;
	depth.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
	depth.DepthFunc = D3D11_COMPARISON_LESS;
	check(device->CreateDepthStencilState(&depth, &s.solid_depth), "a depth state");
	depth.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
	check(device->CreateDepthStencilState(&depth, &s.clear_depth), "a depth state");
	D3D11_BLEND_DESC blending = {};
	blending.RenderTarget[0] = {TRUE, D3D11_BLEND_SRC_ALPHA, D3D11_BLEND_INV_SRC_ALPHA, D3D11_BLEND_OP_ADD,
	                            D3D11_BLEND_ZERO, D3D11_BLEND_ONE, D3D11_BLEND_OP_ADD, D3D11_COLOR_WRITE_ENABLE_ALL};
	check(device->CreateBlendState(&blending, &s.blend), "a blend state");
}

Scene::~Scene() = default;

const Surroundings &
Scene::surroundings() const
{
	return impl->around;
}

void
Scene::move(ID3D11DeviceContext *context, double time, const Animals &animals, float brightness)
{
	Impl &s = *impl;
	s.time = time;
	s.brightness = brightness;
	D3D11_MAPPED_SUBRESOURCE mapped = {};
	check(context->Map(s.instances.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped), "Map");
	size_t used = 0;
	for (size_t i = 0; i < animals.size(); i++) {
		const auto &list = animals[i];
		const size_t count = std::min(list.size(), kMostInstances - used);
		if (count)
			memcpy(static_cast<Instance *>(mapped.pData) + used, list.data(), count * sizeof(Instance));
		s.ranges[i].instance = UINT(used);
		s.ranges[i].instance_count = UINT(count);
		used += count;
	}
	context->Unmap(s.instances.Get(), 0);
}

void
Scene::draw(ID3D11DeviceContext *context, const Projection &view, Vec eye)
{
	Impl &s = *impl;
	// The shader's numbers are small, so its time starts again every few hours.
	const FrameData frame = {view, {eye.x, eye.y, eye.z, float(std::fmod(s.time, 10000))}, {s.brightness, 0, 0, 0}, {}};
	refill(context, s.frame.Get(), &frame, sizeof(frame));
	context->VSSetConstantBuffers(0, 1, s.frame.GetAddressOf());
	context->PSSetConstantBuffers(0, 1, s.frame.GetAddressOf());
	context->PSSetSamplers(0, 1, s.sampler.GetAddressOf());
	context->RSSetState(s.rasterizer.Get());
	context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

	auto island = [&](ID3D11PixelShader *pixel) {
		const UINT stride = sizeof(Corner), offset = 0;
		context->IASetVertexBuffers(0, 1, s.island.GetAddressOf(), &stride, &offset);
		context->IASetInputLayout(s.island_layout.Get());
		context->VSSetShader(s.vs_island.Get(), nullptr, 0);
		context->PSSetShader(pixel, nullptr, 0);
		context->PSSetShaderResources(0, 1, s.picture.GetAddressOf());
	};
	auto animals = [&](Shape first, Shape last) {
		ID3D11Buffer *const buffers[] = {s.shapes.Get(), s.instances.Get()};
		const UINT strides[] = {sizeof(ShapeCorner), sizeof(Instance)}, offsets[] = {0, 0};
		context->IASetVertexBuffers(0, 2, buffers, strides, offsets);
		context->IASetInputLayout(s.animal_layout.Get());
		context->VSSetShader(s.vs_animal.Get(), nullptr, 0);
		context->PSSetShader(s.ps_animal.Get(), nullptr, 0);
		for (size_t i = size_t(first); i <= size_t(last); i++)
			if (const auto &r = s.ranges[i]; r.instance_count)
				context->DrawInstanced(r.count, r.instance_count, r.first, r.instance);
	};

	// What is solid, near things first.
	context->OMSetBlendState(nullptr, nullptr, 0xffffffff);
	context->OMSetDepthStencilState(s.solid_depth.Get(), 0);
	animals(Shape::TurtleBody, Shape::Bead);
	island(s.ps_island.Get());
	context->Draw(s.solid, 0);
	// Then what it shows through. The water hides what is behind its waves, so it writes its depth.
	context->OMSetBlendState(s.blend.Get(), nullptr, 0xffffffff);
	island(s.ps_water.Get());
	context->Draw(s.water, s.solid);
	context->OMSetDepthStencilState(s.clear_depth.Get(), 0);
	animals(Shape::Ring, Shape::Shadow);
	context->OMSetBlendState(nullptr, nullptr, 0xffffffff);
	context->OMSetDepthStencilState(s.solid_depth.Get(), 0);
}

void
Scene::draw_wires(ID3D11DeviceContext *context, const Projection &view, Vec eye, const Wires &wires)
{
	Impl &s = *impl;
	if (!s.vs_island_wires) {
		auto vertex = [&](const char *entry, ComPtr<ID3D11VertexShader> &vs) {
			const auto code = compile(entry, "vs_5_0", true);
			check(s.device->CreateVertexShader(code->GetBufferPointer(), code->GetBufferSize(), nullptr, &vs), entry);
		};
		auto pixel = [&](const char *entry, ComPtr<ID3D11PixelShader> &ps) {
			const auto code = compile(entry, "ps_5_0", true);
			check(s.device->CreatePixelShader(code->GetBufferPointer(), code->GetBufferSize(), nullptr, &ps), entry);
		};
		vertex("vs_island", s.vs_island_wires);
		vertex("vs_animal", s.vs_animal_wires);
		pixel("ps_island_wires", s.ps_island_wires);
		pixel("ps_animal_wires", s.ps_animal_wires);
		D3D11_RASTERIZER_DESC raster = {};
		s.rasterizer->GetDesc(&raster);
		raster.DepthBias = -16; // In front of the picture that is there already.
		raster.SlopeScaledDepthBias = -1;
		check(s.device->CreateRasterizerState(&raster, &s.wire_rasterizer), "a rasterizer state");
	}
	const FrameData frame = {
	    view, {eye.x, eye.y, eye.z, float(std::fmod(s.time, 10000))}, {s.brightness, 0, 0, 0}, {wires.from, wires.to, wires.strength, wires.width}};
	refill(context, s.frame.Get(), &frame, sizeof(frame));
	context->RSSetState(s.wire_rasterizer.Get());
	context->OMSetBlendState(s.blend.Get(), nullptr, 0xffffffff);
	context->OMSetDepthStencilState(s.clear_depth.Get(), 0);

	const UINT stride = sizeof(Corner), offset = 0;
	context->IASetVertexBuffers(0, 1, s.island.GetAddressOf(), &stride, &offset);
	context->IASetInputLayout(s.island_layout.Get());
	context->VSSetShader(s.vs_island_wires.Get(), nullptr, 0);
	context->PSSetShader(s.ps_island_wires.Get(), nullptr, 0);
	context->Draw(s.solid, 0);
	context->Draw(s.water, s.solid);

	ID3D11Buffer *const buffers[] = {s.shapes.Get(), s.instances.Get()};
	const UINT strides[] = {sizeof(ShapeCorner), sizeof(Instance)}, offsets[] = {0, 0};
	context->IASetVertexBuffers(0, 2, buffers, strides, offsets);
	context->IASetInputLayout(s.animal_layout.Get());
	context->VSSetShader(s.vs_animal_wires.Get(), nullptr, 0);
	context->PSSetShader(s.ps_animal_wires.Get(), nullptr, 0);
	for (size_t i = 0; i < size_t(Shape::Shadow); i++)
		if (const auto &r = s.ranges[i]; r.instance_count)
			context->DrawInstanced(r.count, r.instance_count, r.first, r.instance);
}

std::unique_ptr<Model>
Scene::make_model(const Model::Corner *corners, unsigned corner_count, const uint16_t *indices, unsigned index_count,
                  const D3D11_TEXTURE2D_DESC &texture, const D3D11_SUBRESOURCE_DATA &pixels)
{
	auto model = std::make_unique<Model>();
	ID3D11Device *device = impl->device.Get();
	model->corners = make_buffer(device, corners, corner_count * sizeof(Model::Corner), D3D11_BIND_VERTEX_BUFFER);
	model->indices = make_buffer(device, indices, index_count * sizeof(uint16_t), D3D11_BIND_INDEX_BUFFER);
	model->count = index_count;
	ComPtr<ID3D11Texture2D> image;
	check(device->CreateTexture2D(&texture, &pixels, &image), "a model's texture");
	check(device->CreateShaderResourceView(image.Get(), nullptr, &model->texture), "a model's texture");
	return model;
}

void
Scene::draw_model(ID3D11DeviceContext *context, const Model &model, const Pose &pose)
{
	Impl &s = *impl;
	refill(context, s.thing.Get(), &pose, sizeof(pose));
	const UINT stride = sizeof(Model::Corner), offset = 0;
	context->VSSetConstantBuffers(1, 1, s.thing.GetAddressOf());
	context->IASetVertexBuffers(0, 1, model.corners.GetAddressOf(), &stride, &offset);
	context->IASetIndexBuffer(model.indices.Get(), DXGI_FORMAT_R16_UINT, 0);
	context->IASetInputLayout(s.model_layout.Get());
	context->VSSetShader(s.vs_model.Get(), nullptr, 0);
	context->PSSetShader(s.ps_model.Get(), nullptr, 0);
	context->PSSetShaderResources(0, 1, model.texture.GetAddressOf());
	context->DrawIndexed(model.count, 0, 0);
}

} // namespace island
