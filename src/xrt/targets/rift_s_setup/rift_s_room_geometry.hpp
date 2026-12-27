// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Turns what is painted on the floor into a boundary and a play area.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace rift_s::room {

//! On the floor, in metres. The same axes as SteamVR: x to the right, z backwards.
struct Point
{
	double x = 0, z = 0;
};
using Outline = std::vector<Point>;

inline double
distance(Point a, Point b)
{
	return std::hypot(a.x - b.x, a.z - b.z);
}

inline double
signed_area(const Outline &p)
{
	double sum = 0;
	for (size_t i = 0; i < p.size(); i++) {
		const auto &a = p[i], &b = p[(i + 1) % p.size()];
		sum += a.x * b.z - b.x * a.z;
	}
	return sum / 2;
}

inline bool
inside(const Outline &p, Point q)
{
	bool in = false;
	for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
		if ((p[i].z > q.z) != (p[j].z > q.z) &&
		    q.x < (p[j].x - p[i].x) * (q.z - p[i].z) / (p[j].z - p[i].z) + p[i].x)
			in = !in;
	return in;
}

inline double
cross(Point o, Point a, Point b)
{
	return (a.x - o.x) * (b.z - o.z) - (a.z - o.z) * (b.x - o.x);
}

//! Do the segments cross each other? Merely touching ends do not count.
inline bool
segments_cross(Point a, Point b, Point c, Point d)
{
	const double e = 1e-9;
	const double s1 = cross(a, b, c), s2 = cross(a, b, d), s3 = cross(c, d, a), s4 = cross(c, d, b);
	return ((s1 > e && s2 < -e) || (s1 < -e && s2 > e)) && ((s3 > e && s4 < -e) || (s3 < -e && s4 > e));
}

inline bool
crosses_itself(const Outline &p)
{
	const size_t n = p.size();
	for (size_t i = 0; i < n; i++)
		for (size_t j = i + 2; j < n; j++)
			if (!(i == 0 && j == n - 1) && segments_cross(p[i], p[(i + 1) % n], p[j], p[(j + 1) % n]))
				return true;
	return false;
}

inline double
distance_to_segment(Point q, Point a, Point b)
{
	const double dx = b.x - a.x, dz = b.z - a.z, length = dx * dx + dz * dz;
	double t = length > 0 ? ((q.x - a.x) * dx + (q.z - a.z) * dz) / length : 0;
	t = std::clamp(t, 0.0, 1.0);
	return distance(q, {a.x + t * dx, a.z + t * dz});
}

//! Douglas-Peucker on an open line.
inline void
simplify_part(const Outline &in, size_t first, size_t last, double tolerance, Outline &out)
{
	double worst = 0;
	size_t split = first;
	for (size_t i = first + 1; i < last; i++) {
		const double d = distance_to_segment(in[i], in[first], in[last]);
		if (d > worst) {
			worst = d;
			split = i;
		}
	}
	if (worst > tolerance) {
		simplify_part(in, first, split, tolerance, out);
		simplify_part(in, split, last, tolerance, out);
	} else {
		out.push_back(in[last]);
	}
}

//! Draws around the largest painted part, with the painted side always on the right hand.
inline Outline
trace(const std::vector<uint8_t> &mask, int size, int first)
{
	auto at = [&](int x, int z) { return x >= 0 && z >= 0 && x < size && z < size && mask[size_t(z) * size + x]; };
	// Headings: right, down, left, up. The cells ahead of a corner, left and right of the heading.
	const int dx[] = {1, 0, -1, 0}, dz[] = {0, 1, 0, -1};
	const int left_x[] = {0, 0, -1, -1}, left_z[] = {-1, 0, 0, -1};
	const int right_x[] = {0, -1, -1, 0}, right_z[] = {0, 0, -1, -1};
	Outline corners;
	int x = first % size, z = first / size, heading = 0;
	const int start_x = x, start_z = z;
	do {
		corners.push_back({double(x), double(z)});
		x += dx[heading];
		z += dz[heading];
		if (!at(x + right_x[heading], z + right_z[heading]))
			heading = (heading + 1) % 4;
		else if (at(x + left_x[heading], z + left_z[heading]))
			heading = (heading + 3) % 4;
	} while (x != start_x || z != start_z || heading != 0);
	return corners;
}

//! The floor as a sheet to paint on. Every closed stroke adds the space that it goes around.
class Canvas
{
public:
	static constexpr int kSize = 512;
	static constexpr double kCell = 0.02;

private:
	Point centre;
	std::vector<uint8_t> mask = std::vector<uint8_t>(size_t(kSize) * kSize, 0);

	double
	column(double x) const
	{
		return (x - centre.x) / kCell + kSize / 2;
	}
	double
	row(double z) const
	{
		return (z - centre.z) / kCell + kSize / 2;
	}

	//! Grows (or with @p on false shrinks) what is painted by two cells.
	static std::vector<uint8_t>
	spread(const std::vector<uint8_t> &in, bool on)
	{
		std::vector<uint8_t> out = in;
		for (int z = 0; z < kSize; z++)
			for (int x = 0; x < kSize; x++) {
				if (bool(in[size_t(z) * kSize + x]) != on)
					continue;
				for (int j = std::max(0, z - 2); j <= std::min(kSize - 1, z + 2); j++)
					for (int i = std::max(0, x - 2); i <= std::min(kSize - 1, x + 2); i++)
						out[size_t(j) * kSize + i] = on;
			}
		return out;
	}

public:
	Outline stroke;

	explicit Canvas(Point c = {}) : centre(c) {}

	Point
	middle() const
	{
		return centre;
	}
	const std::vector<uint8_t> &
	cells() const
	{
		return mask;
	}
	//! The cell below a point, or -1.
	int
	cell(Point p) const
	{
		const int x = int(std::floor(column(p.x))), z = int(std::floor(row(p.z)));
		return x < 0 || z < 0 || x >= kSize || z >= kSize ? -1 : z * kSize + x;
	}
	void
	clear()
	{
		std::fill(mask.begin(), mask.end(), uint8_t(0));
		stroke.clear();
	}

	//! Goes on with the stroke. Points beyond the sheet end up on its edge.
	void
	draw(Point p)
	{
		if (!std::isfinite(p.x) || !std::isfinite(p.z))
			return;
		const double reach = (kSize / 2 - 3) * kCell;
		p.x = std::clamp(p.x, centre.x - reach, centre.x + reach);
		p.z = std::clamp(p.z, centre.z - reach, centre.z + reach);
		if (stroke.empty() || distance(stroke.back(), p) >= kCell)
			stroke.push_back(p);
	}

	/*!
	 * Closes the stroke with a straight line and paints everything it goes around, also where it crosses
	 * itself. Returns false when it went around next to nothing.
	 */
	bool
	finish()
	{
		const Outline line = std::move(stroke);
		stroke.clear();
		size_t added = 0;
		for (int z = 0; z < kSize && line.size() > 2; z++) {
			const double at = z + 0.5;
			std::vector<std::pair<double, int>> crossings;
			for (size_t i = 0; i < line.size(); i++) {
				const Point &a = line[i], &b = line[(i + 1) % line.size()];
				const double az = row(a.z), bz = row(b.z);
				if ((az <= at) == (bz <= at))
					continue;
				const double t = (at - az) / (bz - az);
				crossings.push_back({column(a.x) + t * (column(b.x) - column(a.x)), az < bz ? 1 : -1});
			}
			std::sort(crossings.begin(), crossings.end());
			int turns = 0;
			for (size_t i = 0; i + 1 < crossings.size(); i++) {
				turns += crossings[i].second;
				if (turns == 0)
					continue;
				for (int x = std::max(0, int(std::ceil(crossings[i].first - 0.5)));
				     x < kSize && x + 0.5 < crossings[i + 1].first; x++) {
					mask[size_t(z) * kSize + x] = 1;
					added++;
				}
			}
		}
		return added * kCell * kCell > 0.05;
	}

	//! The boundary: around the largest painted part, without thin tails and without holes.
	std::optional<Outline>
	outline() const
	{
		auto clean = spread(spread(mask, false), true);
		std::vector<int> best, part, open;
		auto left = clean;
		for (int i = 0; i < kSize * kSize; i++) {
			if (!left[i])
				continue;
			part.clear();
			open = {i};
			left[i] = 0;
			while (!open.empty()) {
				const int at = open.back();
				open.pop_back();
				part.push_back(at);
				const int x = at % kSize;
				for (int next : {x > 0 ? at - 1 : -1, x < kSize - 1 ? at + 1 : -1, at - kSize, at + kSize})
					if (next >= 0 && next < kSize * kSize && left[next]) {
						left[next] = 0;
						open.push_back(next);
					}
			}
			if (part.size() > best.size())
				best = part;
		}
		if (best.size() * kCell * kCell < 0.5)
			return std::nullopt;
		std::fill(clean.begin(), clean.end(), uint8_t(0));
		for (int i : best)
			clean[i] = 1;
		Outline corners = trace(clean, kSize, *std::min_element(best.begin(), best.end()));
		for (auto &p : corners)
			p = {centre.x + (p.x - kSize / 2) * kCell, centre.z + (p.z - kSize / 2) * kCell};

		// Start at a corner far away, which the simplified line has to keep.
		size_t farthest = 0;
		for (size_t i = 0; i < corners.size(); i++)
			if (distance(corners[i], corners[0]) > distance(corners[farthest], corners[0]))
				farthest = i;
		corners.push_back(corners[0]);
		for (double tolerance : {0.03, 0.02, 0.01}) {
			Outline out;
			simplify_part(corners, 0, farthest, tolerance, out);
			simplify_part(corners, farthest, corners.size() - 1, tolerance, out);
			if (out.size() < 3 || crosses_itself(out))
				continue;
			if (signed_area(out) < 0)
				std::reverse(out.begin(), out.end());
			return out;
		}
		return std::nullopt;
	}
};

struct PlayArea
{
	Point center;
	double width = 0; //!< Along the player's left and right.
	double depth = 0; //!< Along the player's forward direction.
};

/*!
 * The largest rectangle inside the outline whose front faces @p yaw.
 *
 * @param yaw Turn to the left from -z in radians, like SteamVR's standing calibration.
 */
inline PlayArea
largest_play_area(const Outline &outline, double yaw, double step = 0.05)
{
	// In the player's frame the rectangle is parallel to the axes.
	const double c = std::cos(yaw), s = std::sin(yaw);
	Outline p;
	double x0 = 1e9, x1 = -1e9, z0 = 1e9, z1 = -1e9;
	for (const auto &q : outline) {
		p.push_back({c * q.x - s * q.z, s * q.x + c * q.z});
		x0 = std::min(x0, p.back().x);
		x1 = std::max(x1, p.back().x);
		z0 = std::min(z0, p.back().z);
		z1 = std::max(z1, p.back().z);
	}
	const int columns = int(std::floor((x1 - x0) / step)), rows = int(std::floor((z1 - z0) / step));
	PlayArea best;
	if (columns < 1 || rows < 1 || columns > 2000 || rows > 2000)
		return best;

	// A cell counts when it lies fully inside, then it is the classic largest rectangle in a grid.
	auto usable = [&](int column, int row) {
		const Point a{x0 + column * step, z0 + row * step}, b{a.x + step, a.z}, d{a.x, a.z + step},
		    e{a.x + step, a.z + step};
		if (!inside(p, {a.x + step / 2, a.z + step / 2}))
			return false;
		for (size_t i = 0; i < p.size(); i++) {
			const auto &u = p[i], &v = p[(i + 1) % p.size()];
			if ((u.x > a.x + 1e-9 && u.x < e.x - 1e-9 && u.z > a.z + 1e-9 && u.z < e.z - 1e-9) ||
			    segments_cross(u, v, a, b) || segments_cross(u, v, b, e) || segments_cross(u, v, e, d) ||
			    segments_cross(u, v, d, a))
				return false;
		}
		return true;
	};
	std::vector<int> height(size_t(columns) + 1, 0);
	double best_score = 0;
	for (int row = 0; row < rows; row++) {
		for (int column = 0; column < columns; column++)
			height[column] = usable(column, row) ? height[column] + 1 : 0;
		std::vector<int> stack;
		for (int column = 0; column <= columns; column++) {
			while (!stack.empty() && height[stack.back()] >= height[column]) {
				const int h = height[stack.back()];
				stack.pop_back();
				const int left = stack.empty() ? 0 : stack.back() + 1;
				const double w = (column - left) * step, d = h * step;
				if (w * d > best_score) {
					best_score = w * d;
					const double cx = x0 + (left + column) * step / 2, cz = z0 + (row + 1) * step - d / 2;
					best = {{c * cx + s * cz, -s * cx + c * cz}, w, d};
				}
			}
			stack.push_back(column);
		}
	}
	return best;
}

} // namespace rift_s::room
