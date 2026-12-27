// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The island's animals: their shapes and how they move.
 */
#include "island_life.hpp"

#include <algorithm>
#include <initializer_list>

namespace island {

namespace {

/*
 * Shapes
 */

struct Paint
{
	float r, g, b;
};

//! Colours are given as on a screen and used as light.
constexpr float
light(int value)
{
	const float c = float(value) / 255;
	return c * (0.012522878f + c * (0.68217111f + c * 0.305306011f));
}
constexpr Paint
paint(unsigned hex)
{
	return {light(hex >> 16 & 255), light(hex >> 8 & 255), light(hex & 255)};
}

struct Builder
{
	std::vector<ShapeCorner> out;

	void
	face(std::initializer_list<Vec> corners, Paint p)
	{
		const auto *c = corners.begin();
		for (size_t i = 1; i + 1 < corners.size(); i++)
			for (const Vec &v : {c[0], c[i], c[i + 1]})
				out.push_back({v, {p.r, p.g, p.b}});
	}

	//! A coarse ball around @p middle. @p color is asked per band from the bottom (0) to the top and per side.
	template <typename Color>
	void
	ball(Vec middle, Vec half, int sides, int bands, Color color)
	{
		auto at = [&](int band, int side) {
			const float up = kPi * (float(band) / float(bands) - 0.5f);
			const float a = 2 * kPi * (float(side) + 0.5f * float(band % 2)) / float(sides);
			return middle + Vec{half.x * std::cos(up) * std::sin(a), half.y * std::sin(up), half.z * std::cos(up) * std::cos(a)};
		};
		for (int b = 0; b < bands; b++)
			for (int s = 0; s < sides; s++) {
				const int shift = b % 2;
				if (b > 0)
					face({at(b, s), at(b, s + 1), at(b + 1, s + shift)}, color(b, s));
				if (b + 1 < bands)
					face({at(b, s + 1 - shift), at(b + 1, s + 1), at(b + 1, s)}, color(b, s));
			}
	}

	//! A skin around rings of the same number of corners, closed at both ends.
	template <size_t N, size_t M, typename Color>
	void
	skin(const std::array<std::array<Vec, N>, M> &rings, Color color)
	{
		for (size_t i = 0; i + 1 < M; i++)
			for (size_t k = 0; k < N; k++) {
				const size_t next = (k + 1) % N;
				face({rings[i][k], rings[i + 1][k], rings[i + 1][next]}, color(i, k));
				face({rings[i][k], rings[i + 1][next], rings[i][next]}, color(i, k));
			}
		for (size_t end : {size_t(0), M - 1})
			for (size_t k = 1; k + 1 < N; k++)
				face({rings[end][0], rings[end][k], rings[end][k + 1]}, color(end, k));
	}

	//! A flat limb: outlines are points along its front and back edge. It is thickest at the middle.
	void
	blade(std::initializer_list<Vec> front, std::initializer_list<Vec> back, float thick, Paint top, Paint bottom)
	{
		const auto *f = front.begin(), *b = back.begin();
		for (size_t i = 0; i + 1 < front.size(); i++) {
			const float t0 = thick * (1 - float(i) / float(front.size() - 1)), t1 = thick * (1 - float(i + 1) / float(front.size() - 1));
			const Vec m0 = (f[i] + b[i]) * 0.5f, m1 = (f[i + 1] + b[i + 1]) * 0.5f;
			for (int side : {1, -1}) {
				const Vec u0 = m0 + Vec{0, t0 * float(side), 0}, u1 = m1 + Vec{0, t1 * float(side), 0};
				const Paint p = side > 0 ? top : bottom;
				face({f[i], f[i + 1], u1, u0}, p);
				face({u0, u1, b[i + 1], b[i]}, p);
			}
		}
	}
};

} // namespace

std::vector<ShapeCorner>
make_shape(Shape shape)
{
	Builder b;
	const Paint skin = paint(0x7fae5a), skin_dark = paint(0x5c8c49), cream = paint(0xeadfae);
	const Paint black = paint(0x1c1c20), white = paint(0xf7f7f2);
	switch (shape) {
	case Shape::TurtleBody: {
		constexpr int n = 10;
		auto ring = [](float scale, float y, float turn) {
			std::array<Vec, n> r;
			for (int i = 0; i < n; i++) {
				const float a = 2 * kPi * (float(i) + turn) / n;
				// Wider in front than at the back.
				r[i] = {0.35f * scale * std::sin(a) * (1 + 0.12f * std::cos(a)), y, -0.44f * scale * std::cos(a)};
			}
			return r;
		};
		const auto belly = ring(0.72f, 0.06f, 0), rim = ring(1.0f, 0.12f, 0), edge = ring(0.93f, 0.17f, 0),
		           upper = ring(0.62f, 0.29f, 0.5f), crown = ring(0.27f, 0.35f, 0);
		const Paint plates[] = {paint(0x5d7f3c), paint(0x7c9a48), paint(0x4b6c38), paint(0x8a8f42)};
		const Vec under{0, 0.05f, 0}, top{0, 0.37f, 0};
		for (int i = 0; i < n; i++) {
			const int k = (i + 1) % n;
			b.face({under, belly[k], belly[i]}, cream);
			b.face({belly[i], belly[k], rim[k], rim[i]}, cream);
			b.face({rim[i], rim[k], edge[k], edge[i]}, paint(0xc2b468));
			b.face({edge[i], edge[k], upper[i]}, plates[i % 3]);
			b.face({edge[k], upper[k], upper[i]}, plates[(i + 1) % 4]);
			b.face({upper[i], upper[k], crown[k]}, plates[(i + 2) % 4]);
			b.face({upper[i], crown[k], crown[i]}, plates[(i + 2) % 4]);
			b.face({crown[i], crown[k], top}, plates[1]);
		}
		b.face({{-0.05f, 0.1f, 0.42f}, {0.05f, 0.1f, 0.42f}, {0, 0.07f, 0.56f}}, skin_dark);
		break;
	}
	case Shape::TurtleHead: // From the neck at the origin forward.
		b.ball({0, 0.02f, -0.07f}, {0.065f, 0.06f, 0.14f}, 6, 4, [&](int, int s) { return s % 2 ? skin : skin_dark; });
		b.ball({0, 0.05f, -0.23f}, {0.095f, 0.085f, 0.125f}, 7, 5, [&](int band, int) { return band < 2 ? cream : band < 4 ? skin : skin_dark; });
		for (float side : {-1.f, 1.f}) {
			b.ball({side * 0.075f, 0.075f, -0.275f}, {0.026f, 0.030f, 0.030f}, 6, 4, [&](int, int) { return white; });
			b.ball({side * 0.089f, 0.077f, -0.287f}, {0.017f, 0.021f, 0.020f}, 6, 4, [&](int, int) { return black; });
		}
		break;
	case Shape::FrontFlipper:
		b.blade({{0, 0, -0.08f}, {0.16f, 0, -0.13f}, {0.32f, -0.01f, -0.08f}, {0.46f, -0.03f, 0.06f}},
		        {{0, 0, 0.08f}, {0.15f, 0, 0.05f}, {0.29f, -0.01f, 0.07f}, {0.44f, -0.03f, 0.11f}}, 0.035f, skin, cream);
		break;
	case Shape::BackFlipper:
		b.blade({{0, 0, -0.05f}, {0.10f, 0, -0.03f}, {0.20f, -0.02f, 0.05f}}, {{0, 0, 0.06f}, {0.07f, 0, 0.09f}, {0.16f, -0.02f, 0.13f}},
		        0.028f, skin_dark, cream);
		break;
	case Shape::FishBody: {
		b.ball({0, 0, 0}, {0.075f, 0.145f, 0.29f}, 8, 6, [&](int band, int s) {
			const bool stripe = s == 0 || s == 4 || band == 5;
			return band == 0 ? Paint{1, 0.95f, 0.85f} : stripe ? Paint{0.55f, 0.5f, 0.5f} : Paint{1, 1, 1};
		});
		b.face({{0, 0.13f, -0.08f}, {0, 0.24f, 0.05f}, {0, 0.11f, 0.17f}}, {0.7f, 0.65f, 0.65f});
		b.face({{0, -0.13f, -0.02f}, {0, -0.21f, 0.09f}, {0, -0.11f, 0.13f}}, {0.7f, 0.65f, 0.65f});
		for (float side : {-1.f, 1.f})
			b.ball({side * 0.052f, 0.035f, -0.185f}, {0.018f, 0.024f, 0.024f}, 6, 4, [&](int, int) { return black; });
		break;
	}
	case Shape::FishTail:
		b.face({{0, 0, -0.03f}, {0, 0.15f, 0.17f}, {0, 0.02f, 0.10f}}, {0.85f, 0.8f, 0.8f});
		b.face({{0, 0, -0.03f}, {0, 0.02f, 0.10f}, {0, -0.15f, 0.17f}}, {0.75f, 0.7f, 0.7f});
		break;
	case Shape::BirdBody:
		b.ball({0, 0, 0}, {0.09f, 0.085f, 0.27f}, 6, 5, [&](int band, int) { return band < 4 ? white : paint(0xc9d2da); });
		b.ball({0, 0.045f, -0.27f}, {0.06f, 0.06f, 0.08f}, 6, 4, [&](int, int) { return white; });
		b.face({{-0.025f, 0.04f, -0.33f}, {0.025f, 0.04f, -0.33f}, {0, 0.03f, -0.43f}}, paint(0xf0a030));
		b.face({{0, 0.055f, -0.33f}, {0, 0.02f, -0.33f}, {0, 0.03f, -0.43f}}, paint(0xe08a20));
		b.face({{0, 0.02f, 0.22f}, {-0.10f, 0.02f, 0.42f}, {0, 0.02f, 0.39f}, {0.10f, 0.02f, 0.42f}}, white);
		break;
	case Shape::InnerWing:
		b.blade({{0, 0, -0.12f}, {0.42f, 0, -0.17f}}, {{0, 0, 0.13f}, {0.42f, 0, 0.08f}}, 0.02f, paint(0xb8c3cd), white);
		b.face({{0.42f, 0, -0.17f}, {0.42f, 0, 0.08f}, {0.2f, 0.004f, 0}}, paint(0xb8c3cd));
		break;
	case Shape::OuterWing:
		b.face({{0, 0, -0.17f}, {0.30f, 0, -0.10f}, {0.26f, 0, 0.06f}, {0, 0, 0.08f}}, paint(0xa9b6c2));
		b.face({{0.30f, 0, -0.10f}, {0.52f, 0, 0.06f}, {0.26f, 0, 0.06f}}, paint(0x3a3f48));
		break;
	case Shape::EyeLid:
		for (float side : {-1.f, 1.f})
			b.ball({side * 0.083f, 0.076f, -0.282f}, {0.037f, 0.040f, 0.040f}, 6, 4, [&](int band, int) { return band < 2 ? skin : skin_dark; });
		break;
	case Shape::Heart: {
		constexpr int n = 18;
		auto at = [](int i) {
			const float a = 2 * kPi * float(i) / n, s = std::sin(a);
			return Vec{0.0034f * 16 * s * s * s,
			           0.0034f * (13 * std::cos(a) - 5 * std::cos(2 * a) - 2 * std::cos(3 * a) - std::cos(4 * a)), 0};
		};
		for (int i = 0; i < n; i++)
			for (float side : {-1.f, 1.f})
				b.face({{0, 0.005f, side * 0.022f}, at(i), at(i + 1)}, {0.93f, 0.13f, 0.22f});
		break;
	}
	case Shape::Bead: b.ball({0, 0, 0}, {0.018f, 0.018f, 0.018f}, 5, 4, [&](int, int) { return Paint{1, 1, 1}; }); break;
	case Shape::Drop: b.ball({0, 0, 0}, {0.03f, 0.04f, 0.03f}, 4, 3, [&](int, int) { return Paint{0.85f, 0.95f, 0.97f}; }); break;
	case Shape::Ring:
		for (int i = 0; i < 14; i++) {
			const float a = 2 * kPi * float(i) / 14, c = 2 * kPi * float(i + 1) / 14;
			auto at = [](float angle, float r) { return Vec{r * std::cos(angle), 0, r * std::sin(angle)}; };
			b.face({at(a, 0.82f), at(a, 1.0f), at(c, 1.0f), at(c, 0.82f)}, {0.9f, 0.97f, 0.96f});
		}
		break;
	case Shape::Palm: {
		// From the end of the sleeve to the knuckles: how far back, middle, half thickness, half width.
		constexpr float rows[][5] = {{0.088f, 0.018f, 0, 0.026f, 0.034f}, {0.056f, 0.018f, 0, 0.027f, 0.035f}, {0.056f, 0.018f, 0, 0.019f, 0.026f},
		                             {0.030f, 0.021f, 0, 0.020f, 0.036f}, {-0.008f, 0.025f, 0, 0.017f, 0.042f}, {-0.040f, 0.026f, 0, 0.012f, 0.040f}};
		std::array<std::array<Vec, 8>, 6> rings;
		for (size_t i = 0; i < 6; i++)
			for (size_t k = 0; k < 8; k++) {
				const float a = 2 * kPi * (float(k) + 0.5f) / 8;
				rings[i][k] = {rows[i][1] + rows[i][3] * std::cos(a), rows[i][2] + rows[i][4] * std::sin(a), rows[i][0]};
			}
		const Paint glove = paint(0xf4efe4), other = paint(0xe6dfd0), sleeve = paint(0x3aa6b9);
		b.skin(rings, [&](size_t i, size_t k) { return i == 0 ? sleeve : (i + k) % 2 ? glove : other; });
		break;
	}
	case Shape::Finger: {
		constexpr float rows[][2] = {{0.16f, 0.5f}, {0.02f, 1}, {-0.90f, 0.94f}, {-1.12f, 0.45f}};
		std::array<std::array<Vec, 6>, 4> rings;
		for (size_t i = 0; i < 4; i++)
			for (size_t k = 0; k < 6; k++) {
				const float a = 2 * kPi * (float(k) + 0.5f) / 6;
				rings[i][k] = {rows[i][1] * std::cos(a), rows[i][1] * std::sin(a), rows[i][0]};
			}
		b.skin(rings, [&](size_t, size_t k) { return k % 2 ? paint(0xf4efe4) : paint(0xe9e2d4); });
		break;
	}
	case Shape::Spot:
		for (int i = 0; i < 20; i++) {
			const float a = 2 * kPi * float(i) / 20, c = 2 * kPi * float(i + 1) / 20;
			b.face({{0, 0, 0}, {std::cos(c), 0, std::sin(c)}, {std::cos(a), 0, std::sin(a)}}, {0.9f, 0.97f, 0.96f});
		}
		break;
	case Shape::Shadow:
		for (int i = 0; i < 16; i++) {
			const float a = 2 * kPi * float(i) / 16, c = 2 * kPi * float(i + 1) / 16;
			b.face({{0, 0, 0}, {std::cos(c), 0, std::sin(c)}, {std::cos(a), 0, std::sin(a)}}, {0.10f, 0.10f, 0.09f});
		}
		break;
	case Shape::Count: break;
	}
	return b.out;
}


/*
 * Movements
 */

namespace {

//! The same number from 0 to 1 for the same input, unrelated between neighbours.
float
chance(uint32_t a, uint32_t b = 0)
{
	uint32_t h = a * 0x9e3779b1u ^ (b + 0x7f4a7c15u) * 0x85ebca6bu;
	h = (h ^ h >> 15) * 0x2c1b3c6du;
	h = (h ^ h >> 12) * 0x297a2d39u;
	return float((h ^ h >> 15) & 0xffffff) / float(0x1000000);
}

float
wave(double x)
{
	return float(std::sin(std::fmod(x, 6.283185307179586)));
}

Instance &
put(Animals &out, Shape shape, const Pose &pose, Paint color = {1, 1, 1}, float under = 0, float alpha = 1)
{
	auto &list = out[size_t(shape)];
	Instance i;
	i.pose = pose;
	i.color[0] = color.r, i.color[1] = color.g, i.color[2] = color.b;
	i.under = under;
	i.alpha = alpha;
	list.push_back(i);
	return list.back();
}

constexpr float kTurtleSpeed = 0.17f, kTurtleLoop = 4.4f * 2 * kPi;
constexpr double kTurtleWalks = 34, kTurtleRests = 9; // Seconds.

Vec
turtle_path(float angle, const Surroundings &around)
{
	const float r = 4.4f + 0.35f * std::sin(3 * angle + 1);
	const Vec p{r * std::cos(angle), 0, -r * std::sin(angle)};
	return {p.x, around.ground ? around.ground(p.x, p.z) : 0, p.z};
}

void
fish(Animals &out, Vec place, Vec ahead, float wiggle, float size, Paint color, float under)
{
	const Pose body = facing(place, ahead) * scaled(size, size, size) * turned_y(0.10f * wiggle);
	put(out, Shape::FishBody, body, color, under);
	put(out, Shape::FishTail, body * moved({0, 0, 0.27f}) * turned_y(-0.55f * wiggle), color, under);
}

constexpr Paint kFishColors[] = {{0.95f, 0.30f, 0.05f}, {0.95f, 0.65f, 0.05f}, {0.10f, 0.35f, 0.85f}, {0.90f, 0.25f, 0.35f}, {0.35f, 0.75f, 0.70f}};

void
swimming_fish(double time, const Surroundings &around, Animals &out)
{
	for (uint32_t school = 0; school < 6; school++) {
		const float direction = school % 2 ? 1.f : -1.f, offset = 1.5f + 0.85f * float(school);
		const double start = 2 * kPi * chance(school, 1), speed = 0.42 + 0.22 * chance(school, 2);
		auto where = [&](double t, uint32_t i) {
			const float lag = 0.16f * float(i) + 0.10f * chance(school, 40 + i);
			const float a = float(std::fmod(start + direction * speed * t / 11.0, 2 * kPi)) - direction * lag * 0.45f;
			const float r = around.shore_at(a) + offset + 0.55f * (chance(school, 80 + i) - 0.5f) + 0.30f * wave(t * 0.31 + i + school);
			const float y = kWater - 0.24f - 0.045f * float(school % 3) + 0.05f * wave(t * 0.7 + i * 1.7);
			return Vec{r * std::cos(a), y, -r * std::sin(a)};
		};
		for (uint32_t i = 0; i < 5; i++) {
			const Vec p = where(time, i), q = where(time + 0.1, i);
			fish(out, p, q - p, wave(time * (7 + 2 * chance(school, i)) + i), 0.85f + 0.5f * chance(school, 20 + i),
			     kFishColors[school % 5], 0.10f);
		}
	}
}

void
splash(double since, Vec at, uint32_t seed, Animals &out)
{
	if (since < 0 || since > 1.6)
		return;
	const float t = float(since);
	const float size = 0.15f + 0.75f * std::sqrt(t);
	put(out, Shape::Ring, moved({at.x, kWater + 0.05f, at.z}) * scaled(size, 1, size), {1, 1, 1}, 0, 0.75f * (1 - t / 1.6f));
	for (uint32_t i = 0; i < 9; i++) {
		const float a = 2 * kPi * (float(i) + chance(seed, i)) / 9, out_speed = 0.5f + 0.7f * chance(seed, 20 + i);
		const float up = 1.5f + 1.3f * chance(seed, 40 + i), y = up * t - 4.9f * t * t;
		if (y > -0.05f)
			put(out, Shape::Drop, moved({at.x + std::cos(a) * out_speed * t, kWater + y, at.z + std::sin(a) * out_speed * t}));
	}
}

constexpr float kJumpTime = 1.15f, kJumpReach = 1.9f;

struct Leap
{
	Vec from, along;
	double t;       //!< Seconds since it began.
	uint32_t cycle; //!< Which jump it is.
};
Leap
leap_of(uint32_t k, double time, const Surroundings &around)
{
	const double period = 8.5 + 2.3 * k;
	const double shifted = time + 3.1 * k + 4;
	const auto cycle = uint32_t(shifted / period);
	// Mostly ahead, where people look. Clear of the jetty, which is at the front right.
	float a = kPi / 2 + (chance(k, cycle) - 0.35f) * 2.6f;
	if (a > 0.45f && a < 0.95f)
		a += 0.7f;
	const float r = around.shore_at(a) + 1.9f + 2.6f * chance(k + 9, cycle), direction = chance(k + 19, cycle) < 0.5f ? 1.f : -1.f;
	return {{r * std::cos(a), kWater, -r * std::sin(a)}, {-std::sin(a) * direction, 0, -std::cos(a) * direction}, std::fmod(shifted, period), cycle};
}

void
jumping_fish(double time, const Surroundings &around, Animals &out)
{
	constexpr float duration = kJumpTime, reach = kJumpReach;
	for (uint32_t k = 0; k < 4; k++) {
		const auto [from, along, t, cycle] = leap_of(k, time, around);
		const float size = 1.15f + 0.45f * chance(k + 29, cycle), height = 0.75f + 0.5f * chance(k + 39, cycle);
		if (t < duration) {
			const float u = float(t) / duration;
			const Vec p = from + along * (reach * u) + Vec{0, 4.8f * height * u * (1 - u) - 0.2f * height, 0};
			const Vec ahead = along * reach + Vec{0, 4.8f * height * (1 - 2 * u), 0};
			fish(out, p, ahead, wave(t * 24), size, kFishColors[(k + cycle) % 5], p.y < kWater ? 0.3f : 0);
		}
		splash(t - 0.05, from + along * (reach * 0.06f), k * 131 + cycle, out);
		splash(t - duration * 0.95, from + along * (reach * 0.94f), k * 137 + cycle, out);
	}
}

void
gull(double time, Vec place, Vec ahead, float bank, float size, uint32_t seed, Animals &out)
{
	// Some wing beats, then it glides.
	const float beating = smooth(-0.35f, 0.25f, wave(time * 0.55 + 6.3 * chance(seed, 3)));
	const double beat = time * (6.3 + 1.2 * chance(seed, 4)) + 6.3 * chance(seed, 5);
	const float inner = 0.14f + beating * 0.42f * wave(beat), outer = -0.22f + beating * 0.45f * wave(beat - 0.9);
	const Pose body = facing(place, ahead) * turned_z(bank) * scaled(size, size, size) * moved({0, -0.05f * beating * wave(beat), 0});
	put(out, Shape::BirdBody, body);
	for (float side : {1.f, -1.f}) {
		const Pose wing = body * scaled(side, 1, 1) * moved({0.05f, 0.04f, -0.02f}) * turned_z(inner);
		put(out, Shape::InnerWing, wing);
		put(out, Shape::OuterWing, wing * moved({0.42f, 0, 0}) * turned_z(outer));
	}
}

//! Birds that fly alone over the water around the island, never over the user's head when that is in the middle.
constexpr uint32_t kGulls = 6;
struct Flight
{
	Vec place, ahead;
	float bank;
};
Flight
gull_at(uint32_t i, double time)
{
	const float r = 15 + 9 * chance(i, 50), direction = i % 3 ? 1.f : -1.f;
	const double speed = (4.6 + 2.0 * chance(i, 51)) / r, start = 6.3 * chance(i, 52);
	auto where = [&](double t) {
		const double a = start + direction * speed * t;
		const float q = r + 2.5f * wave(t * 0.13 + i);
		return Vec{q * wave(a + kPi / 2), 6.0f + 4.5f * chance(i, 53) + 1.1f * wave(t * 0.21 + 2 * i), -q * wave(a) - 5};
	};
	const Vec p = where(time);
	return {p, normalized(where(time + 0.2) - p), -direction * 0.28f};
}

/*!
 * Flocks go round in circles as wide as the bay, and the middle of the circle wanders. So they cross the sky, come near
 * now and then and are small in front of the mountains at other times.
 */
struct Flock
{
	uint32_t birds;
	float radius, height, speed, direction, size;
	double start;
};
constexpr Flock kFlocks[] = {{9, 31, 14, 8.0f, 1, 1.4f, 1.9}, {5, 36, 21, 9.0f, -1, 1.3f, 4.4}};

Flight
flock_at(const Flock &flock, double time)
{
	auto where = [&](double t) {
		const double a = flock.start + flock.direction * flock.speed / flock.radius * t;
		return Vec{flock.radius * wave(a + kPi / 2) + 11 * wave(t * 0.043 + flock.start), flock.height + 2.2f * wave(t * 0.11 + flock.start),
		           -flock.radius * wave(a) + 9 * wave(t * 0.031)};
	};
	const Vec p = where(time);
	return {p, normalized(where(time + 0.2) - p), -flock.direction * 0.22f};
}

void
birds(double time, Animals &out)
{
	for (uint32_t i = 0; i < kGulls; i++) {
		const Flight f = gull_at(i, time);
		gull(time, f.place, f.ahead, f.bank, 1.15f, i, out);
	}
	uint32_t seed = 100;
	for (const Flock &flock : kFlocks)
		for (uint32_t i = 0; i < flock.birds; i++) {
			// Each flies where the first one was a moment before, beside its path. That gives an arrow which bends in the turns.
			const uint32_t row = (i + 1) / 2;
			const Flight f = flock_at(flock, time - 1.9 * row / flock.speed);
			const Vec side = normalized(cross(f.ahead, {0, 1, 0}));
			const float beside = (1.6f * float(row) + 0.25f * wave(time * 0.5 + 1.9 * i)) * (i % 2 ? 1.f : -1.f);
			gull(time, f.place + side * (row ? beside : 0) + Vec{0, 0.3f * wave(time * 0.6 + i), 0}, f.ahead, f.bank, flock.size, seed++, out);
		}
}

Vec
turtle_up(const TurtleState &now, Vec side, const Surroundings &around)
{
	auto ground = [&](Vec p) { return around.ground ? around.ground(p.x, p.z) : 0.f; };
	const Vec left = now.place - side * 0.3f, right = now.place + side * 0.3f;
	const Vec across{side.x * 0.6f, ground(right) - ground(left), side.z * 0.6f};
	return normalized(cross(across, now.ahead));
}

float
towards(float from, float to, float step)
{
	return from + std::fmax(-step, std::fmin(step, to - from));
}

constexpr float kDance = 2.6f; // Seconds.

} // namespace

void
Turtle::send_heart(double time, Vec from)
{
	hearts[next_heart % hearts.size()] = {time, from, next_heart};
	next_heart++;
}

void
Turtle::update(double time, const Visitor &visitor, const Surroundings &around, std::vector<Heard> &heard)
{
	const double passed = begun ? std::fmax(0.0, time - last) : time;
	begun = true;
	last = time;
	const float step = float(std::fmin(passed, 0.1));
	const TurtleState now = turtle_at(clock, around);
	const Vec side = normalized(cross(now.ahead, {0, 1, 0}));
	const Pose body = facing(now.place, now.ahead, turtle_up(now, side, around)), into = inverse(body);

	// Hands on its shell or its head. The controllers reach a little further than their place.
	bool touched = false;
	float pressed_side = 0;
	for (int i = 0; i < 2; i++) {
		stroked[i] = 0;
		if (visitor.hands[i]) {
			const Vec p = (into * moved(*visitor.hands[i])).place();
			const Vec shell{p.x / 0.47f, (p.y - 0.18f) / 0.36f, p.z / 0.58f}, head = p - Vec{0, 0.22f, -0.62f};
			if (dot(shell, shell) < 1 || dot(head, head) < 0.23f * 0.23f) {
				touched = true;
				pressed_side = p.x > 0 ? 1.f : -1.f;
				if (hands_before[i] && step > 0) {
					const Vec moved_by = *visitor.hands[i] - *hands_before[i];
					stroked[i] = std::fmin(2.f, std::sqrt(dot(moved_by, moved_by)) / std::fmax(step, 0.005f));
				}
			}
		}
		hands_before[i] = visitor.hands[i];
	}
	const bool petted = touched && std::fmax(stroked[0], stroked[1]) > 0.05f;
	const float joy_before = joy;
	joy = std::fmin(1.f, std::fmax(0.f, joy + step * (petted ? 0.30f : touched ? 0.05f : -0.12f)));

	// It waits for somebody who is near or in its way, and goes on after a while if nothing happens.
	bool company = touched || joy > 0.25f;
	if (visitor.head) {
		const Vec to{visitor.head->x - now.place.x, 0, visitor.head->z - now.place.z};
		const float distance = std::sqrt(dot(to, to));
		if (distance > 2.2f)
			since_company = time, bored = false;
		if (touched)
			since_company = time;
		bored = bored || time - since_company > 40;
		const bool in_the_way = distance < 1.4f && dot(to, now.ahead) > 0.3f * distance;
		company = company || in_the_way || (distance < 1.6f && !bored);
	}
	pace = towards(pace, company ? 0.f : 1.f, step * 1.4f);
	const double walked_before = now.walked;
	clock += pace >= 1 ? passed : std::fmin(passed, 0.1) * pace;
	const TurtleState then = turtle_at(clock, around);
	if (std::floor(walked_before / 0.34) != std::floor(double(then.walked) / 0.34))
		heard.push_back({Noise::Step, then.place, 1, uint32_t(then.walked / 0.34f)});

	// It looks at the user while it rests or waits, and leans against the hand.
	const float attention = std::fmax(now.resting, 1 - pace);
	const Vec eyes = visitor.head.value_or(Vec{0, 1.2f, 0}) - (now.place + Vec{0, 0.2f, 0});
	const float along = dot(eyes, now.ahead), beside = dot(eyes, side);
	const float want_side = std::fmax(-0.95f, std::fmin(0.95f, std::atan2(-beside, along))) * attention;
	const float want_up = std::fmax(-0.1f, std::fmin(0.55f, 0.5f * std::atan2(eyes.y, std::hypot(along, beside)))) * attention;
	const float follow = 1 - std::exp(-step * 5);
	look_side += (want_side - look_side) * follow;
	look_up += (want_up - look_up) * follow;
	lean += ((touched ? pressed_side : 0) - lean) * follow;

	const Vec above = now.place + Vec{0, 0.5f, 0};
	if (petted && joy > 0.3f && time - hearted > 0.75) {
		hearted = time;
		send_heart(time, above);
	}
	if (petted && joy > 0.3f && time - cooed > (joy_before <= 0.3f ? 1.5 : 5.0)) {
		cooed = time;
		heard.push_back({Noise::Coo, above, 1, next_heart});
	}
	if (joy >= 1 && time - dance > 14) {
		dance = cooed = time;
		for (int i = 0; i < 6; i++)
			send_heart(time + 0.12 * i, above);
		heard.push_back({Noise::Joy, above, 1, next_heart});
	}
}

void
Turtle::draw(double time, const Visitor &visitor, const Surroundings &around, Animals &out) const
{
	const TurtleState now = turtle_at(clock, around);
	const Vec side = normalized(cross(now.ahead, {0, 1, 0})), up = turtle_up(now, side, around);
	// One stroke moves it 0.34 m. It rises and rolls a little with each.
	const double stroke = double(now.walked) / 0.34 * kPi;
	const float s = wave(stroke), active = (1 - now.resting) * pace;
	// When it is happy it turns round once, and hops and claps meanwhile.
	const float d = float(std::fmin(double(kDance), std::fmax(0.0, time - dance)));
	const float dancing = smooth(0, 0.3f, d) * (1 - smooth(kDance - 0.4f, kDance, d)), beat = wave(double(d) * 11);
	const Pose body = facing(now.place, now.ahead, up) * turned_y(2 * kPi * smooth(0.2f, kDance - 0.2f, d)) *
	                  moved({0, 0.015f + 0.018f * std::fabs(s) * active + 0.07f * std::fabs(beat) * dancing, 0}) *
	                  turned_z(0.045f * s * active + 0.13f * beat * dancing - 0.07f * lean);
	put(out, Shape::Shadow, facing(now.place + Vec{0.05f, 0.012f, -0.03f}, now.ahead, up) * scaled(0.40f, 1, 0.50f), {1, 1, 1}, 0, 0.5f);
	put(out, Shape::TurtleBody, body);

	const float attention = std::fmax(now.resting, 1 - pace), nod = joy * 0.10f * wave(time * 4);
	const Pose head = body * moved({0, 0.15f, -0.40f - 0.05f * joy}) * turned_y(look_side + 0.16f * wave(time * 0.5) * (1 - 0.7f * attention)) *
	                  turned_x(look_up + nod + 0.07f * wave(stroke * 2) * active);
	put(out, Shape::TurtleHead, head);
	// It blinks, and closes its eyes when it is petted.
	if (std::fmod(time, 4.3) < 0.14 || (joy > 0.3f && std::fmax(stroked[0], stroked[1]) > 0) || dancing > 0.5f)
		put(out, Shape::EyeLid, head);
	for (float sign : {1.f, -1.f}) {
		const float phase = float(std::fmod(stroke, 2 * kPi)) + (sign > 0 ? 0 : kPi);
		const float swing = std::sin(phase) * active, lift = std::fmax(0.f, std::cos(phase)) * active;
		put(out, Shape::FrontFlipper,
		    body * scaled(sign, 1, 1) * moved({0.24f, 0.12f, -0.27f}) * turned_y(0.45f * swing) *
		        turned_z(-0.17f + 0.40f * lift + 0.55f * dancing * (0.5f + 0.5f * beat)));
		put(out, Shape::BackFlipper,
		    body * scaled(sign, 1, 1) * moved({0.22f, 0.10f, 0.32f}) * turned_y(-0.35f * swing) * turned_z(-0.30f + 0.25f * std::fmax(0.f, -std::cos(phase)) * active));
	}

	for (const FlyingHeart &heart : hearts) {
		const float t = float(time - heart.born);
		if (t < 0 || t > 1.9f)
			continue;
		const float a = 6.3f * chance(heart.seed, 1), size = smooth(0, 0.25f, t) * (1 - smooth(1.4f, 1.9f, t)) * (0.9f + 0.6f * chance(heart.seed, 2));
		const Vec at = heart.from + Vec{0.22f * std::cos(a) + 0.05f * wave(t * 4 + a), 0.42f * t, 0.22f * std::sin(a)};
		const Vec to = visitor.head.value_or(Vec{0, 1.6f, 0}) - at;
		put(out, Shape::Heart, facing(at, {to.x, 0, to.z}) * scaled(size, size, size));
	}
}

Jetty
jetty_of(const Surroundings &around)
{
	// As scripts/render_island.py builds it, 52 degrees to the right.
	const float a = 52 * kPi / 180;
	const Vec ahead{std::sin(a), 0, -std::cos(a)};
	return {ahead * (around.shore_at(kPi / 2 - a) - 1.68f) + Vec{0, 0.13f, 0}, ahead, 6.1f, 0.6f};
}

std::vector<Obstacle>
obstacles_of(const Surroundings &around)
{
	// The palms and the large rocks of scripts/render_island.py: degrees to the right, part of the way to the shore, radius.
	constexpr float things[][3] = {{-52, 0.70f, 0.4f},  {-66, 0.62f, 0.4f}, {118, 0.70f, 0.4f}, {165, 0.66f, 0.4f},   {178, 0.74f, 0.4f},  {-34, 0.88f, 1.0f},
	                               {-28, 0.95f, 0.7f},  {-41, 0.93f, 0.6f}, {28, 0.97f, 0.7f},  {74, 0.86f, 0.8f},    {128, 0.8f, 1.1f},   {137, 0.86f, 0.7f},
	                               {-105, 0.9f, 1.2f},  {-114, 0.95f, 0.8f}, {-96, 0.95f, 0.6f}, {-160, 0.85f, 1.0f}};
	std::vector<Obstacle> all;
	for (const auto &[degrees, part, radius] : things) {
		const float a = (90 - degrees) * kPi / 180, r = around.shore_at(a) * part;
		all.push_back({{r * std::cos(a), 0, -r * std::sin(a)}, radius});
	}
	return all;
}

TurtleState
turtle_at(double time, const Surroundings &around)
{
	constexpr double cycle = kTurtleWalks + kTurtleRests;
	const double cycles = std::floor(time / cycle), t = time - cycles * cycle;
	// It speeds up and slows down over two seconds.
	auto gone = [](double s) { return s < 2 ? s * s / 4 : s < kTurtleWalks - 2 ? s - 1 : s < kTurtleWalks ? kTurtleWalks - 2 - (kTurtleWalks - s) * (kTurtleWalks - s) / 4 : kTurtleWalks - 2; };
	const double walked = (cycles * (kTurtleWalks - 2) + gone(t)) * kTurtleSpeed;
	TurtleState r;
	// Only the place within the loop and the strokes matter, both repeat without a jump.
	r.walked = float(std::fmod(walked, 0.68 * 1000));
	const float angle = 1.05f + float(std::fmod(walked / kTurtleLoop, 1.0)) * 2 * kPi; // Starts ahead, to the right.
	r.place = turtle_path(angle, around);
	r.ahead = normalized(turtle_path(angle + 0.03f, around) - turtle_path(angle - 0.03f, around));
	r.resting = smooth(float(kTurtleWalks) - 0.5f, float(kTurtleWalks) + 1, float(t)) * (1 - smooth(float(cycle) - 1.2f, float(cycle), float(t)));
	return r;
}

void
live(double time, const Surroundings &around, Animals &out)
{
	swimming_fish(time, around, out);
	jumping_fish(time, around, out);
	birds(time, out);
}

void
listen(double from, double to, const Surroundings &around, std::vector<Heard> &heard)
{
	if (to - from > 1) // Nobody was there.
		from = to - 1;
	//! Something that comes about every @p period seconds. Gives which one it is, if one is due.
	auto due = [&](double period, double offset, uint32_t seed) -> std::optional<uint32_t> {
		auto passed = [&](double t) { return uint32_t(std::floor((t + 1000 + offset) / period)); };
		// Each is late by a part of the period, so that nothing sounds like a clock.
		const uint32_t n = passed(to);
		const double at = (n + 0.8 * chance(seed, n)) * period - 1000 - offset;
		return at > from && at <= to ? std::optional(n) : std::nullopt;
	};
	for (uint32_t k = 0; k < 4; k++) {
		const Leap leap = leap_of(k, to, around);
		const double before = leap.t - (to - from), out_of = 0.05, back = kJumpTime * 0.95;
		if (leap.t >= out_of && before < out_of)
			heard.push_back({Noise::Splash, leap.from, 0.55f, leap.cycle * 7 + k});
		if (leap.t >= back && before < back)
			heard.push_back({Noise::Splash, leap.from + leap.along * kJumpReach, 1, leap.cycle * 7 + k + 3});
	}
	for (uint32_t i = 0; i < kGulls; i++)
		if (const auto n = due(31 + 7 * i, 5 * i, 200 + i))
			heard.push_back({Noise::Gull, gull_at(i, to).place, 1, *n * 5 + i});
	for (uint32_t i = 0; i < std::size(kFlocks); i++)
		if (const auto n = due(13 + 8 * i, 3 * i, 220 + i))
			heard.push_back({Noise::Gull, flock_at(kFlocks[i], to).place, 1, *n * 3 + i});
	const auto trees = obstacles_of(around); // The first five are palms.
	for (uint32_t i = 0; i < 5; i++)
		if (const auto n = due(12 + 5 * i, 4 * i, 240 + i); n && chance(i, *n) < 0.7f)
			heard.push_back({Noise::Song, trees[i].place + Vec{0, 4, 0}, 1, *n * 11 + i});
	const Jetty jetty = jetty_of(around);
	for (uint32_t i = 0; i < 3; i++)
		if (const auto n = due(1.1 + 0.4 * i, i, 260 + i))
			heard.push_back({Noise::Lap, jetty.start + jetty.ahead * (2 + 1.6f * float(i)) + Vec{0, kWater, 0}, 0.4f + 0.6f * chance(270 + i, *n), *n * 3 + i});
}

} // namespace island
