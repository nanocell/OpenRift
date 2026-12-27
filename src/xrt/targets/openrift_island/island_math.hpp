// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The little geometry the island needs. Metres, x right, y up, -z forward, column vectors.
 */
#pragma once

#include <cmath>

namespace island {

constexpr float kPi = 3.14159265f;

struct Vec
{
	float x = 0, y = 0, z = 0;
};
inline Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec operator-(Vec a, Vec b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec operator*(Vec a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec cross(Vec a, Vec b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline Vec
normalized(Vec a)
{
	const float length = std::sqrt(dot(a, a));
	return length > 1e-6f ? a * (1 / length) : Vec{0, 1, 0};
}

inline float
smooth(float a, float b, float x)
{
	const float t = std::fmin(1.f, std::fmax(0.f, (x - a) / (b - a)));
	return t * t * (3 - 2 * t);
}

//! Turns and moves. The last row is 0 0 0 1.
struct Pose
{
	float m[3][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};

	Vec
	place() const
	{
		return {m[0][3], m[1][3], m[2][3]};
	}
};

inline Pose
operator*(const Pose &a, const Pose &b)
{
	Pose r;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 4; j++)
			r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j] + (j == 3 ? a.m[i][3] : 0);
	return r;
}

inline Pose
moved(Vec v)
{
	Pose r;
	r.m[0][3] = v.x, r.m[1][3] = v.y, r.m[2][3] = v.z;
	return r;
}

inline Pose
scaled(float x, float y, float z)
{
	Pose r;
	r.m[0][0] = x, r.m[1][1] = y, r.m[2][2] = z;
	return r;
}

inline Pose
turned_x(float a)
{
	Pose r;
	r.m[1][1] = r.m[2][2] = std::cos(a);
	r.m[2][1] = std::sin(a), r.m[1][2] = -r.m[2][1];
	return r;
}

inline Pose
turned_y(float a)
{
	Pose r;
	r.m[0][0] = r.m[2][2] = std::cos(a);
	r.m[0][2] = std::sin(a), r.m[2][0] = -r.m[0][2];
	return r;
}

inline Pose
turned_z(float a)
{
	Pose r;
	r.m[0][0] = r.m[1][1] = std::cos(a);
	r.m[1][0] = std::sin(a), r.m[0][1] = -r.m[1][0];
	return r;
}

//! At a place, with -z towards @p ahead and y as near to @p up as that allows.
inline Pose
facing(Vec place, Vec ahead, Vec up = {0, 1, 0})
{
	const Vec back = normalized(ahead * -1), right = normalized(cross(up, back)), top = cross(back, right);
	Pose r;
	const Vec columns[4] = {right, top, back, place};
	for (int j = 0; j < 4; j++)
		r.m[0][j] = columns[j].x, r.m[1][j] = columns[j].y, r.m[2][j] = columns[j].z;
	return r;
}

//! Of a pose that only turns and moves.
inline Pose
inverse(const Pose &a)
{
	Pose r;
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++)
			r.m[i][j] = a.m[j][i];
		r.m[i][3] = -(a.m[0][i] * a.m[0][3] + a.m[1][i] * a.m[1][3] + a.m[2][i] * a.m[2][3]);
	}
	return r;
}

//! A projection, or a projection after a pose. Depth is from 0 to 1.
struct Projection
{
	float m[4][4] = {};
};

inline Projection
operator*(const Projection &a, const Pose &b)
{
	Projection r;
	for (int i = 0; i < 4; i++)
		for (int j = 0; j < 4; j++)
			r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j] + (j == 3 ? a.m[i][3] : 0);
	return r;
}

inline Projection
perspective(float vertical_angle, float aspect, float near_plane, float far_plane)
{
	Projection r;
	r.m[1][1] = 1 / std::tan(vertical_angle / 2);
	r.m[0][0] = r.m[1][1] / aspect;
	r.m[2][2] = far_plane / (near_plane - far_plane);
	r.m[2][3] = near_plane * r.m[2][2];
	r.m[3][2] = -1;
	return r;
}

} // namespace island
