// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The cameras' picture in room setup has to lie on the real floor, from any place of the head.
 */
#include "catch_amalgamated.hpp"
#include "rift_s_passthrough.h"
#include "rift_s_room_painter.hpp"

#include <cstring>

using namespace rift_s::room;
using Microsoft::WRL::ComPtr;

namespace {

constexpr int kWidth = 640, kHeight = 480;

//! Two cameras with values like those that a Rift S reports: apart, on their sides and looking down.
rift_s_camera_calibration_block
calibration()
{
	rift_s_camera_calibration_block block{};
	for (int eye = 0; eye < 2; eye++) {
		const double side = eye == 0 ? -1 : 1;
		const Frame level = upright(-side * 0.01, {side * 0.055, -0.028, -0.07});
		const Frame down{{1, 0, 0}, {0, std::cos(0.36), -std::sin(0.36)}, {0, std::sin(0.36), std::cos(0.36)}, {}};
		const Frame view = level * down;                        // x right, y up, z backward
		const Vec x = view.y, y = view.x, z = view.z * -1; // The sensor lies on its side.
		auto &c = block.cameras[CAM_IDX_TO_ID[eye]];
		const Vec columns[4] = {x, y, z, view.at};
		for (int column = 0; column < 4; column++)
			for (int row = 0; row < 3; row++)
				c.device_from_camera.v[column * 4 + row] = float(columns[column][size_t(row)]);
		c.device_from_camera.v[15] = 1;
		c.projection = {319.f - 13 * eye, 236, 191, 191};
		const float k[6] = {0.283f, 0.039f, -0.221f, 0.163f, -0.055f, 0.0078f};
		memcpy(c.distortion.k, k, sizeof(k));
		c.distortion.p1 = 0.0006f;
		c.distortion.p2 = -0.0013f;
	}
	return block;
}

//! What lies on the floor at a point: soft waves, so that a shift of a centimetre can be told.
double
floor_pattern(double x, double z)
{
	return 0.5 + 0.22 * std::sin(x * 5) + 0.22 * std::sin(z * 6 + 1);
}

//! The direction that a pixel looks in, in the sensor's axes: the lens formula solved backwards.
std::optional<Vec>
direction(const xrt_camera_fisheye &c, double widest, double px, double py)
{
	double a = (px - c.cx) / c.fx, b = (py - c.cy) / c.fy; // Angles
	auto pixel = [&](double u, double v) {
		const double theta = std::hypot(u, v), s = theta > 1e-9 ? std::sin(theta) / theta : 1;
		return sensor_pixel(c, 1.55, {u * s, v * s, std::cos(theta)});
	};
	const double start = std::hypot(a, b);
	if (start > 1.2) {
		a *= 1.2 / start;
		b *= 1.2 / start;
	}
	for (int i = 0; i < 40; i++) {
		if (std::hypot(a, b) > 1.54)
			return std::nullopt;
		const auto at = pixel(a, b);
		a -= 0.7 * ((*at)[0] - px) / c.fx;
		b -= 0.7 * ((*at)[1] - py) / c.fy;
	}
	const auto at = std::hypot(a, b) < widest ? pixel(a, b) : std::nullopt;
	if (!at || std::hypot((*at)[0] - px, (*at)[1] - py) > 0.05)
		return std::nullopt;
	const double theta = std::hypot(a, b), s = theta > 1e-9 ? std::sin(theta) / theta : 1;
	return Vec{a * s, b * s, std::cos(theta)};
}

//! What a camera sees of the real floor at height 0.
std::vector<uint8_t>
photograph(const xrt_camera_fisheye &c, const Frame &head)
{
	const Frame sensor = head * head_from_sensor(c);
	const double widest = widest_angle(c);
	std::vector<uint8_t> picture(size_t(kWidth) * kHeight, 20);
	for (int y = 0; y < kHeight; y++)
		for (int x = 0; x < kWidth; x++) {
			const auto look = direction(c, widest, x, y);
			if (!look)
				continue;
			const Vec along = sensor.turn(*look);
			if (along[1] > -0.02)
				continue;
			const Vec p = sensor.at + along * (-sensor.at[1] / along[1]);
			picture[size_t(y) * kWidth + size_t(x)] = uint8_t(std::lround(255 * floor_pattern(p[0], p[2])));
		}
	return picture;
}

struct Card
{
	ComPtr<ID3D11Device> device;
	ComPtr<ID3D11DeviceContext> context;

	Card()
	{
		// Windows' own renderer, so this needs no graphics card.
		REQUIRE(SUCCEEDED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &device,
		                                    nullptr, &context)));
	}
	ComPtr<ID3D11Texture2D>
	texture(const Panel &panel, bool readable)
	{
		D3D11_TEXTURE2D_DESC about = {};
		about.Width = UINT(2 * panel.pixels_x);
		about.Height = UINT(panel.pixels_y);
		about.MipLevels = about.ArraySize = about.SampleDesc.Count = 1;
		about.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
		about.Usage = readable ? D3D11_USAGE_STAGING : D3D11_USAGE_DEFAULT;
		about.BindFlags = readable ? 0 : D3D11_BIND_RENDER_TARGET;
		about.CPUAccessFlags = readable ? D3D11_CPU_ACCESS_READ : 0;
		ComPtr<ID3D11Texture2D> made;
		REQUIRE(SUCCEEDED(device->CreateTexture2D(&about, nullptr, &made)));
		return made;
	}
	std::vector<uint8_t>
	read(ID3D11Texture2D *source, const Panel &panel)
	{
		const auto copy = texture(panel, true);
		context->CopyResource(copy.Get(), source);
		D3D11_MAPPED_SUBRESOURCE mapped = {};
		REQUIRE(SUCCEEDED(context->Map(copy.Get(), 0, D3D11_MAP_READ, 0, &mapped)));
		const size_t row = size_t(panel.pixels_x) * 8;
		std::vector<uint8_t> pixels(row * size_t(panel.pixels_y));
		for (size_t y = 0; y < size_t(panel.pixels_y); y++)
			memcpy(&pixels[y * row], static_cast<uint8_t *>(mapped.pData) + y * mapped.RowPitch, row);
		context->Unmap(copy.Get(), 0);
		return pixels;
	}
};

Vec
on_panel(const Panel &panel, double part_x, double part_y)
{
	return panel.place.out({(part_x - 0.5) * panel.width, (0.5 - part_y) * panel.height, 0});
}

} // namespace

TEST_CASE("Room setup and the driver agree on where a sensor sees a direction")
{
	auto block = calibration();
	auto *camera = rift_s_passthrough_create(&block);
	REQUIRE(camera);
	for (int eye = 0; eye < 2; eye++) {
		const auto &sensor = camera->sensors[eye];
		const Frame place = head_from_sensor(sensor);
		CHECK(place.at[0] == Catch::Approx(eye == 0 ? -0.055 : 0.055));
		CHECK(place.at[2] == Catch::Approx(-0.07));
		const double widest = widest_angle(sensor);
		CHECK(widest > 1.2);
		int seen = 0;
		for (double x = -1; x <= 1; x += 0.25)
			for (double y = -1; y <= 1; y += 0.25) {
				xrt_vec2 old;
				const auto now = sensor_pixel(sensor, widest, place.turn_in({x, -y, -1})); // The driver's y is down.
				if (!now)
					continue;
				REQUIRE(rift_s_passthrough_project(&block.cameras[CAM_IDX_TO_ID[eye]], float(x), float(y), &old));
				CHECK((*now)[0] == Catch::Approx(old.x).margin(0.01));
				CHECK((*now)[1] == Catch::Approx(old.y).margin(0.01));
				seen++;
			}
		CHECK(seen > 50);
	}
	rift_s_passthrough_destroy(camera);
}

TEST_CASE("A lens formula is not used where it turns back")
{
	xrt_camera_fisheye c{};
	CHECK(widest_angle(c) == Catch::Approx(1.5).margin(0.02));
	c.k[0] = -0.3f; // theta - 0.3 theta^3 is largest at 1.054
	CHECK(widest_angle(c) == Catch::Approx(1.054).margin(0.02));
	CHECK_FALSE(sensor_pixel(c, widest_angle(c), {2, 0, 1}));
	CHECK_FALSE(sensor_pixel(c, 1.5, {0, 0, -1}));
}

TEST_CASE("The panels make a closed room that is seen from inside")
{
	const auto panels = room_panels({1, -2}, 0.3, 0.4);
	REQUIRE(panels.size() == kWalls + 2);
	const Vec eye{1.3, 2, -2.2};
	for (int i = 0; i < 2000; i++) {
		const double turn = i * 2.39996, up = -1 + 2 * (i + 0.5) / 2000, flat = std::sqrt(1 - up * up);
		const Ray ray{eye, {flat * std::cos(turn), up, flat * std::sin(turn)}};
		int hits = 0;
		for (const auto &panel : panels) {
			const auto hit = meet(ray, panel.place);
			hits += hit && std::abs(hit->x) <= panel.width / 2 && std::abs(hit->y) <= panel.height / 2;
		}
		CHECK(hits > 0);
	}
	CHECK(panels.back().kind == Panel::Floor); // Drawn over the feet of the walls.
	CHECK(panels.back().place.at[1] == Catch::Approx(0.4));
}

TEST_CASE("What lies on the floor stays there in the picture, wherever the head is")
{
	auto block = calibration();
	auto *camera = rift_s_passthrough_create(&block);
	REQUIRE(camera);
	Card card;
	Painter painter(card.device.Get(), card.context.Get());
	INFO(painter.problem);
	REQUIRE(painter.problem.empty());
	painter.set_sensors(camera->sensors);
	const Panel floor = room_panels({0, 0}, 0.5, 0).back();
	const auto target = card.texture(floor, false);

	const Frame tilt{{std::cos(0.2), std::sin(0.2), 0}, {-std::sin(0.2), std::cos(0.2), 0}, {0, 0, 1}, {}};
	const Frame nod{{1, 0, 0}, {0, std::cos(0.6), -std::sin(0.6)}, {0, std::sin(0.6), std::cos(0.6)}, {}};
	const Frame heads[] = {upright(0, {0, 1.65, 0}), upright(0.7, {0.25, 1.5, -0.2}) * nod,
	                       upright(-2, {-0.4, 1.75, 0.3}) * nod * tilt};
	for (const auto &head : heads) {
		const auto left = photograph(camera->sensors[0], head), right = photograph(camera->sensors[1], head);
		REQUIRE(painter.load(left.data(), right.data(), kWidth, kHeight));
		CHECK(painter.reaches(floor, head));
		REQUIRE(painter.draw(target.Get(), floor, head));
		const auto pixels = card.read(target.Get(), floor);
		size_t seen[2] = {}, wrong = 0;
		double worst = 0;
		for (int y = 0; y < floor.pixels_y; y += 3)
			for (int x = 0; x < 2 * floor.pixels_x; x += 3) {
				const auto *p = &pixels[(size_t(y) * size_t(floor.pixels_x) * 2 + size_t(x)) * 4];
				if (p[3] < 255)
					continue;
				const int eye = x >= floor.pixels_x;
				const Vec at = on_panel(floor, (x - eye * floor.pixels_x + 0.5) / floor.pixels_x, (y + 0.5) / floor.pixels_y);
				const double error = std::abs(p[0] / 255.0 - floor_pattern(at[0], at[2]));
				worst = std::max(worst, error);
				wrong += error > 0.02; // About a centimetre and a half on the floor.
				seen[eye]++;
			}
		INFO("worst " << worst << ", wrong " << wrong << " of " << seen[0] << " and " << seen[1]);
		CHECK(seen[0] > 20000);
		CHECK(seen[1] > 20000);
		CHECK(wrong == 0);
	}
	rift_s_passthrough_destroy(camera);
}

TEST_CASE("The checks of room-view are square and meet the grid")
{
	Card card;
	Painter painter(card.device.Get(), card.context.Get());
	REQUIRE(painter.problem.empty());
	const Panel floor = room_panels({0, 0}, 0, 0).back();
	const auto target = card.texture(floor, false);
	REQUIRE(painter.draw(target.Get(), floor, {}, {Layers::Checks}));
	const auto pixels = card.read(target.Get(), floor);
	auto grey = [&](double right, double forward, int eye) {
		const int x = int((right / floor.width + 0.5) * floor.pixels_x) + eye * floor.pixels_x;
		const int y = int((0.5 - forward / floor.height) * floor.pixels_y);
		return pixels[(size_t(y) * size_t(floor.pixels_x) * 2 + size_t(x)) * 4];
	};
	for (int eye = 0; eye < 2; eye++) {
		CHECK(grey(0.02, 0.02, eye) == grey(0.48, 0.48, eye));
		CHECK(grey(0.02, 0.02, eye) != grey(0.52, 0.02, eye));
		CHECK(grey(0.02, 0.02, eye) != grey(0.02, 0.52, eye));
		CHECK(grey(0.02, 0.02, eye) == grey(0.52, 0.52, eye));
		CHECK(grey(0.02, 0.02, eye) != grey(-0.02, 0.02, eye));
	}
	CHECK(pixels[3] == 0); // The corners are behind the walls.
}

TEST_CASE("The grid is part of the floor's picture, with and without the cameras")
{
	Card card;
	Painter painter(card.device.Get(), card.context.Get());
	INFO(painter.problem);
	REQUIRE(painter.problem.empty());
	const Panel floor = room_panels({0.3, -0.2}, 0, 0.1).back();
	const auto target = card.texture(floor, false);
	const double yaw = 0.4;
	const Point middle{0.1, 0.15};
	const Frame grid = lying(yaw, middle, 0.1), head = upright(0, {0.1, 1.7, 0.15});
	Canvas canvas({-0.4, 0.5});
	for (int i = 0; i <= 40; i++)
		canvas.draw({-0.4 + 1.5 * std::cos(i * 0.15708), 0.5 + 1.2 * std::sin(i * 0.15708)});
	REQUIRE(canvas.finish());

	std::vector<uint8_t> pixels;
	auto draw = [&](const Layers &layers) {
		REQUIRE(painter.draw(target.Get(), floor, head, layers));
		pixels = card.read(target.Get(), floor);
	};
	// The picture around a point of the world.
	auto at = [&](Vec world, int eye, int channel) {
		const Vec p = floor.place.in(world);
		const int x = int((p[0] / floor.width + 0.5) * floor.pixels_x), y = int((0.5 - p[1] / floor.height) * floor.pixels_y);
		return int(pixels[(size_t(y) * size_t(floor.pixels_x) * 2 + size_t(x + eye * floor.pixels_x)) * 4 + size_t(channel)]);
	};
	// The average opacity across a line at this distance to the right, over a stretch of the line.
	auto strength = [&](double right, double forward) {
		double sum = 0;
		for (int i = -10; i <= 10; i++)
			for (int j = -10; j <= 10; j++)
				sum += at(grid.out({right + i * 0.002, forward + j * 0.0073, 0}), 0, 3);
		return sum / 441;
	};

	Layers layers;
	layers.room = Layers::Nothing;
	layers.grid = grid;
	draw(layers);
	for (double forward : {-0.875, -0.375, 0.125}) {
		const double metre = strength(-1, forward), half = strength(-0.5, forward), quarter = strength(-0.25, forward);
		INFO(metre << " " << half << " " << quarter);
		CHECK(strength(-0.75, forward) == Catch::Approx(quarter).epsilon(0.25));
		CHECK(quarter > 5);
		CHECK(half > 1.3 * quarter);
		CHECK(metre > 1.3 * half);
		CHECK(strength(-0.375, forward) == 0);
	}
	for (int eye = 0; eye < 2; eye++) {
		const Vec arrow = grid.out({0, 0.8, 0}), behind = grid.out({0.1, -0.8, 0});
		CHECK(at(arrow, eye, 0) == Catch::Approx(255 * 0.6).margin(2)); // Yellow
		CHECK(at(arrow, eye, 3) == Catch::Approx(255 * 0.6).margin(2));
		CHECK(at(behind, eye, 3) == 0);
	}
	CHECK(pixels[3] == 0); // Nothing ends suddenly at the border of the picture.

	// Over the checks, everything between the lines stays as it is.
	draw({Layers::Checks});
	const auto plain = pixels;
	layers.room = Layers::Checks;
	draw(layers);
	size_t same = 0, other = 0;
	for (size_t i = 0; i < pixels.size(); i += 4 * 7)
		(memcmp(&pixels[i], &plain[i], 4) == 0 ? same : other)++;
	CHECK(other > 0);
	CHECK(same > 6 * other);

	// The painted space lies where it was painted: its left border and its inside.
	layers.room = Layers::Nothing;
	layers.grid.reset();
	layers.canvas = canvas.middle();
	CHECK_FALSE(painter.draw(target.Get(), floor, head, layers));
	REQUIRE(painter.load(canvas));
	draw(layers);
	for (int eye = 0; eye < 2; eye++) {
		CHECK(at({-0.4, 0.1, 0.5}, eye, 3) == Catch::Approx(255 * 0.2).margin(2));
		CHECK(at({-0.4, 0.1, 1.6}, eye, 3) > 0);
		CHECK(at({-0.4, 0.1, 1.8}, eye, 3) == 0);
		CHECK(at({-0.4, 0.1, -0.6}, eye, 3) > 0);
		CHECK(at({-0.4, 0.1, -0.8}, eye, 3) == 0);
		CHECK(at({1.0, 0.1, 0.5}, eye, 3) > 0);
		CHECK(at({1.2, 0.1, 0.5}, eye, 3) == 0);
	}
}

TEST_CASE("Distant lines of the grid get fainter instead of coming and going")
{
	Card card;
	Painter painter(card.device.Get(), card.context.Get());
	REQUIRE(painter.problem.empty());
	const Panel floor = room_panels({0, 0}, 0, 0).back();
	const auto target = card.texture(floor, false);
	Layers layers;
	layers.room = Layers::Nothing;
	layers.grid = lying(0, {0, 0}, 0);
	REQUIRE(painter.draw(target.Get(), floor, upright(0, {0, 1.7, 0}), layers));
	const auto pixels = card.read(target.Get(), floor);
	// The strongest pixel of the line across at this distance ahead, and how many pixels it covers.
	auto line = [&](double ahead) {
		int strongest = 0, wide = 0;
		const int x = int((0.13 / floor.width + 0.5) * floor.pixels_x), y = int((0.5 - ahead / floor.height) * floor.pixels_y);
		for (int i = -12; i <= 12; i++) {
			const int a = pixels[(size_t(y + i) * size_t(floor.pixels_x) * 2 + size_t(x)) * 4 + 3];
			strongest = std::max(strongest, a);
			wide += a > 0;
		}
		return std::pair(strongest, wide);
	};
	const auto near_line = line(-0.75), far_line = line(-3.75);
	CHECK(far_line.first < near_line.first);
	CHECK(far_line.first > 5);
	CHECK(far_line.second > near_line.second);
}
