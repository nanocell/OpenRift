// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Reads a recording of the headset's cameras. Its format is in t_slam_recorder.hpp and rift_s_recording.h.
 */
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <fstream>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace rift_s::replay {

namespace fs = std::filesystem;
using Vec3 = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
constexpr int kCameras = 5;

struct Pose
{
	Quat q = Quat::Identity();
	Vec3 p = Vec3::Zero();

	Pose
	operator*(const Pose &o) const
	{
		return {(q * o.q).normalized(), q * o.p + p};
	}
	Vec3
	operator*(const Vec3 &v) const
	{
		return q * v + p;
	}
	Pose
	inverse() const
	{
		return {q.conjugate(), -(q.conjugate() * p)};
	}
};

struct Record
{
	char type = 0;
	std::vector<uint8_t> bytes;

	template <typename T>
	T
	at(size_t offset) const
	{
		if (offset + sizeof(T) > bytes.size())
			throw std::runtime_error(std::string("A record of type ") + type + " is too short");
		T v;
		std::memcpy(&v, bytes.data() + offset, sizeof(T));
		return v;
	}
	Vec3
	vec(size_t offset) const
	{
		return {at<float>(offset), at<float>(offset + 4), at<float>(offset + 8)};
	}
	Pose
	pose(size_t offset) const
	{
		Quat q(at<float>(offset + 12), at<float>(offset), at<float>(offset + 4), at<float>(offset + 8));
		return {q.normalized(), vec(offset + 16)};
	}
};

//! A recording is a folder. A file on its own has no light points, and may have no pictures.
inline fs::path
file_of(const fs::path &recording)
{
	return fs::is_regular_file(recording) ? recording : recording / "head-tracking.bin";
}

class Reader
{
	FILE *file = nullptr;

public:
	explicit Reader(const fs::path &path, bool head)
	{
		file = _wfopen(path.c_str(), L"rb");
		if (!file)
			throw std::runtime_error("Can't read " + path.string());
		setvbuf(file, nullptr, _IOFBF, 4 << 20);
		char start[8];
		if (head && (fread(start, 1, 8, file) != 8 || memcmp(start, "RSHT\1\0\0\0", 8) != 0)) {
			fclose(file);
			throw std::runtime_error(path.string() + " is not a recording of head tracking");
		}
	}
	~Reader()
	{
		fclose(file);
	}
	Reader(const Reader &) = delete;

	//! False at the end, also in the middle of a record that was cut off. Pictures are skipped unless wanted.
	bool
	next(Record &r, bool pictures = true)
	{
		while (true) {
			uint8_t head[5];
			if (fread(head, 1, 5, file) != 5)
				return false;
			uint32_t size;
			memcpy(&size, head + 1, 4);
			if (size > (16u << 20))
				throw std::runtime_error("The recording is damaged");
			r.type = char(head[0]);
			if (r.type == 'F' && !pictures) {
				if (_fseeki64(file, size, SEEK_CUR) != 0)
					return false;
				continue;
			}
			r.bytes.resize(size);
			return fread(r.bytes.data(), 1, size, file) == size;
		}
	}
};

//! A fisheye camera, with four simplified coefficients, and the lens as the headset has it if that is known.
struct Camera
{
	int width = 0, height = 0;
	double fx = 0, fy = 0, cx = 0, cy = 0;
	std::array<double, 4> k{};
	std::optional<std::array<double, 8>> exact; //!< Fisheye62: k1 to k6, p1, p2
	double hz = 0;
	Pose imu_from_camera;

	//! From the angular plane, the direction in the picture times the angle, to the picture without fx, fy, cx, cy.
	Eigen::Vector2d
	distort(const Eigen::Vector2d &at) const
	{
		const std::array<double, 8> &e = *exact;
		const double s = at.squaredNorm();
		const Eigen::Vector2d radial =
		    at * (1 + s * (e[0] + s * (e[1] + s * (e[2] + s * (e[3] + s * (e[4] + s * e[5]))))));
		const Eigen::Vector2d p(e[6], e[7]);
		return radial * (1 + 2 * p.dot(radial)) + p * radial.squaredNorm();
	}

	//! The direction, of length one.
	Vec3
	unproject(double x, double y) const
	{
		const double mx = (x - cx) / fx, my = (y - cy) / fy, rd = std::hypot(mx, my);
		if (exact) {
			const Eigen::Vector2d wanted(mx, my);
			Eigen::Vector2d at = wanted;
			for (int i = 0; i < 20; i++) {
				constexpr double kTiny = 1e-6;
				Eigen::Matrix2d j;
				j.col(0) = (distort(at + Eigen::Vector2d(kTiny, 0)) - distort(at - Eigen::Vector2d(kTiny, 0))) / (2 * kTiny);
				j.col(1) = (distort(at + Eigen::Vector2d(0, kTiny)) - distort(at - Eigen::Vector2d(0, kTiny))) / (2 * kTiny);
				const Eigen::Vector2d step = j.inverse() * (wanted - distort(at));
				at += step;
				if (step.norm() < 1e-12)
					break;
			}
			const double a = at.norm(), f = a < 1e-9 ? 1 : std::sin(a) / a;
			return {f * at.x(), f * at.y(), std::cos(a)};
		}
		if (rd < 1e-9)
			return Vec3::UnitZ();
		double a = rd;
		for (int i = 0; i < 20; i++) {
			const double s = a * a;
			const double f = a * (1 + s * (k[0] + s * (k[1] + s * (k[2] + s * k[3])))) - rd;
			const double d = 1 + s * (3 * k[0] + s * (5 * k[1] + s * (7 * k[2] + s * 9 * k[3])));
			const double step = f / (std::abs(d) < 1e-6 ? 1e-6 : d);
			a = std::clamp(a - step, 0.0, 3.1);
			if (std::abs(step) < 1e-12)
				break;
		}
		return {std::sin(a) * mx / rd, std::sin(a) * my / rd, std::cos(a)};
	}
	Eigen::Vector2d
	project(const Vec3 &v) const
	{
		const double r = std::hypot(v.x(), v.y()), a = std::atan2(r, v.z()), s = a * a;
		if (exact) {
			const Eigen::Vector2d m = distort(v.head<2>() * (r < 1e-12 ? 1 / v.z() : a / r));
			return {fx * m.x() + cx, fy * m.y() + cy};
		}
		const double rd = a * (1 + s * (k[0] + s * (k[1] + s * (k[2] + s * k[3]))));
		const double f = r < 1e-12 ? 1 : rd / r;
		return {fx * v.x() * f + cx, fy * v.y() * f + cy};
	}
};

struct Imu
{
	int64_t t;
	Vec3 accel, gyro;
};

//! A pose from tracking, live or replayed.
struct Tracked
{
	int64_t t = 0;
	int step = 0;
	Pose world_from_imu;
	Vec3 velocity = Vec3::Zero(), accel_bias = Vec3::Zero(), gyro_bias = Vec3::Zero();
	bool keyframe = false;
	std::array<int, kCameras> points{};
	int placed = 0; //!< Of these points, those with a known distance
	double ms = 0;
	std::vector<double> stages; //!< The time that each stage of head tracking took, in ms
};

//! Where a controller was seen, from the first camera.
struct Seen
{
	int64_t t;
	int device;
	Pose camera_from_controller;
};

struct Recording
{
	std::vector<Camera> cameras;
	Record sensor; //!< 'J' as it is
	std::vector<Imu> imu;
	std::vector<std::pair<int64_t, int>> steps;
	std::vector<Tracked> live;
	std::vector<std::pair<int64_t, std::string>> tuning; //!< Values of the tuning page: all, then the changed ones
	std::vector<Seen> seen;
	int restarts = 0;

	int
	step_at(int64_t t) const
	{
		int step = 0;
		for (const auto &[start, number] : steps)
			if (t >= start)
				step = number;
		return step;
	}
};

//! As the driver does it for sensor_x_mm and the others, which the cameras of a recording already have in them.
inline void
move_sensor(Recording &recording, const Vec3 &metres)
{
	for (Camera &c : recording.cameras)
		c.imu_from_camera.p += metres;
}

inline Camera
read_camera(const Record &r)
{
	Camera c;
	c.width = r.at<int32_t>(1), c.height = r.at<int32_t>(5);
	c.fx = r.at<double>(13), c.fy = r.at<double>(21), c.cx = r.at<double>(29), c.cy = r.at<double>(37);
	for (size_t i = 0; i < 4; i++)
		c.k[i] = r.at<double>(45 + i * 8);
	Eigen::Matrix4d m;
	for (int i = 0; i < 16; i++)
		m(i % 4, i / 4) = r.at<float>(size_t(157 + i * 4));
	c.imu_from_camera = {Quat(Eigen::Matrix3d(m.block<3, 3>(0, 0))).normalized(), m.block<3, 1>(0, 3)};
	c.hz = r.at<double>(221);
	return c;
}

//! The exact lenses from a text file, for a recording without them. A line for each camera: its number, k1 to k6, p1, p2.
inline void
read_lenses(const fs::path &path, std::vector<Camera> &cameras)
{
	std::ifstream in(path);
	if (!in)
		throw std::runtime_error("Can't read " + path.string());
	std::set<size_t> found;
	for (std::string line; std::getline(in, line);) {
		const size_t start = line.find_first_not_of(" \t\r");
		if (start == line.npos || line[start] == '#')
			continue;
		std::istringstream words(line);
		size_t camera = 0;
		std::array<double, 8> lens;
		std::string more;
		bool ok = bool(words >> camera) && camera < cameras.size();
		for (double &v : lens)
			ok = ok && bool(words >> v) && std::isfinite(v);
		if (!ok || words >> more || !found.insert(camera).second)
			throw std::runtime_error("Can't understand this line in " + path.string() + ": " + line);
		cameras[camera].exact = lens;
	}
	if (found.size() != cameras.size())
		throw std::runtime_error(path.string() + " must have a line for each of the " + std::to_string(cameras.size()) +
		                         " cameras");
}

//! Everything but the pictures. @p lens_kind is T_DISTORTION_FISHEYE_KB4, the only kind that it knows.
inline Recording
read_recording(const fs::path &folder, int lens_kind)
{
	Recording out;
	Reader reader(file_of(folder), true);
	Record r;
	std::set<std::string> known; // Of the tuning page
	while (reader.next(r, false)) {
		switch (r.type) {
		case 'C':
			if (r.at<int32_t>(9) != lens_kind)
				throw std::runtime_error("The cameras have another kind of lens description");
			out.cameras.push_back(read_camera(r));
			break;
		case 'L': {
			// Written right after its camera.
			if (out.cameras.empty() || r.at<uint8_t>(0) + 1u != out.cameras.size())
				throw std::runtime_error("The recording has an exact lens for an unknown camera");
			std::array<double, 8> lens;
			for (size_t i = 0; i < lens.size(); i++)
				lens[i] = r.at<double>(1 + i * 8);
			out.cameras.back().exact = lens;
			break;
		}
		case 'J': out.sensor = r; break;
		case 'I': out.imu.push_back({r.at<int64_t>(0), r.vec(8), r.vec(20)}); break;
		case 'S': out.steps.emplace_back(r.at<int64_t>(0), r.at<uint8_t>(8)); break;
		case 'R': out.restarts++; break;
		case 'T': {
			const int64_t t = r.at<int64_t>(0);
			std::istringstream lines(std::string(r.bytes.begin() + 8, r.bytes.end()));
			std::set<std::string> now;
			std::string changed;
			for (std::string line; std::getline(lines, line); now.insert(line))
				if (!known.count(line))
					changed += (changed.empty() ? "" : " ") + line;
			known = now;
			if (!changed.empty())
				out.tuning.emplace_back(t, changed);
			break;
		}
		case 'P': {
			Tracked p;
			p.t = r.at<int64_t>(0);
			p.world_from_imu = r.pose(8);
			p.velocity = r.vec(36), p.accel_bias = r.vec(48), p.gyro_bias = r.vec(60);
			p.keyframe = r.at<uint8_t>(72) & 1;
			const unsigned count = r.at<uint16_t>(73);
			for (unsigned i = 0; i < count; i++) {
				p.points[std::min<size_t>(r.at<uint8_t>(75 + i * 17 + 4), kCameras - 1)]++;
				p.placed += r.at<int16_t>(75 + i * 17 + 9) != INT16_MIN;
			}
			out.live.push_back(p);
			break;
		}
		default: break;
		}
	}
	if (out.cameras.size() != kCameras || out.imu.empty() || out.sensor.bytes.empty())
		throw std::runtime_error("The recording has no calibration or no motion samples");
	for (Tracked &p : out.live)
		p.step = out.step_at(p.t);

	const fs::path lights = folder / "light-points.bin";
	if (fs::exists(lights)) {
		Reader second(lights, false);
		std::map<int64_t, Pose> camera;
		while (second.next(r)) {
			if (r.type == 'E' && r.at<uint8_t>(8) > 0) {
				camera[r.at<int64_t>(0)] = r.pose(9);
				if (camera.size() > 100)
					camera.erase(camera.begin());
			} else if (r.type == 'V' && r.at<uint8_t>(9) == 0) {
				const auto from = camera.find(r.at<int64_t>(0));
				if (from != camera.end())
					out.seen.push_back({from->first, r.at<uint8_t>(8), from->second.inverse() * r.pose(10)});
			}
		}
		std::stable_sort(out.seen.begin(), out.seen.end(), [](auto &a, auto &b) { return a.t < b.t; });
	}
	return out;
}

} // namespace rift_s::replay
