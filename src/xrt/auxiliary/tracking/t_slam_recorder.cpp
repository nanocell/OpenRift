// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Records what head tracking works with, for studying it offline.
 * @ingroup aux_tracking
 */
#include "t_slam_recorder.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <type_traits>

namespace xrt::auxiliary::tracking::slam {

namespace {
constexpr size_t WRITE_SIZE = 64 * 1024;
constexpr size_t MAX_SPARE = 32;

struct Contents
{
	std::vector<uint8_t> bytes;

	template <typename T>
	void
	put(T value)
	{
		static_assert(std::is_arithmetic_v<T>);
		const size_t at = bytes.size();
		bytes.resize(at + sizeof(T));
		std::memcpy(bytes.data() + at, &value, sizeof(T));
	}

	void
	put(const xrt_vec3 &v)
	{
		put(v.x), put(v.y), put(v.z);
	}

	void
	put(const double (&v)[3])
	{
		put(float(v[0])), put(float(v[1])), put(float(v[2]));
	}
};

template <typename T>
T
scaled(float value, float scale)
{
	const float s = std::round(value * scale);
	return T(std::clamp(s, float(std::numeric_limits<T>::min()) + 1, float(std::numeric_limits<T>::max())));
}
} // namespace

std::unique_ptr<SlamRecorder>
SlamRecorder::open(const std::string &path, uint64_t max_bytes, size_t max_waiting)
{
	std::unique_ptr<SlamRecorder> r{new SlamRecorder()};
	r->file = std::fopen(path.c_str(), "wb");
	if (r->file == nullptr) {
		return nullptr;
	}
	std::setvbuf(r->file, nullptr, _IONBF, 0); // What waits is a buffer already.
	r->path = path;
	r->max_bytes = max_bytes;
	r->max_waiting = max_waiting;
	r->waiting.push_back({'R', 'S', 'H', 'T', 1, 0, 0, 0});
	r->waiting_size = r->accepted = r->waiting.back().size();
	r->writer = std::thread(&SlamRecorder::write_waiting, r.get());
	return r;
}

SlamRecorder::~SlamRecorder()
{
	close();
}

void
SlamRecorder::close()
{
	{
		std::lock_guard lock(mutex);
		closing = true;
	}
	wake.notify_one();
	if (writer.joinable()) {
		writer.join(); // Writes what still waits.
	}
	if (file != nullptr) {
		std::fclose(file);
		file = nullptr;
	}
}

void
SlamRecorder::write_waiting()
{
	std::vector<uint8_t> piece;
	std::unique_lock lock(mutex);
	while (true) {
		wake.wait(lock, [this] { return closing || waiting_size >= WRITE_SIZE; });
		if (waiting.empty()) {
			return; // Only when closing.
		}
		piece.swap(waiting.front());
		waiting.pop_front();
		lock.unlock();
		const bool written = std::fwrite(piece.data(), 1, piece.size(), file) == piece.size();
		if (!written) {
			std::fclose(file);
			file = nullptr;
			std::remove(path.c_str()); // The disk is probably full, and others need the space more.
		}
		lock.lock();
		waiting_size -= piece.size();
		if (!written) {
			ended = true;
			waiting.clear();
			waiting_size = 0;
			return;
		}
		piece.clear();
		if (spare.size() < MAX_SPARE) {
			spare.push_back(std::move(piece));
		}
		piece = {};
	}
}

uint8_t *
SlamRecorder::reserve(char type, size_t contents_size)
{
	const uint32_t size = uint32_t(contents_size);
	const size_t whole = 1 + sizeof(size) + size;
	if (ended || closing) {
		return nullptr;
	}
	if (accepted + whole > max_bytes) {
		ended = true;
		return nullptr;
	}
	if (waiting_size + whole > max_waiting) {
		lost++;
		return nullptr;
	}
	if (waiting.empty() || waiting.back().size() + whole > WRITE_SIZE) {
		// Prefer a piece that is large enough already. Pictures and small records take turns.
		auto best = std::find_if(spare.begin(), spare.end(), [&](const auto &p) {
			return p.capacity() >= std::max(whole, WRITE_SIZE) && p.capacity() < 2 * std::max(whole, WRITE_SIZE);
		});
		if (best != spare.end()) {
			waiting.push_back(std::move(*best));
			spare.erase(best);
		} else {
			waiting.emplace_back();
			waiting.back().reserve(std::max(whole, WRITE_SIZE));
		}
	}
	std::vector<uint8_t> &piece = waiting.back();
	const size_t at = piece.size();
	piece.resize(at + whole);
	piece[at] = uint8_t(type);
	std::memcpy(&piece[at + 1], &size, sizeof(size));
	waiting_size += whole;
	accepted += whole;
	return piece.data() + at + 1 + sizeof(size);
}

void
SlamRecorder::extra(char type, const void *contents, size_t size)
{
	bool enough = false;
	{
		std::lock_guard lock(mutex);
		uint8_t *to = reserve(type, size);
		if (to == nullptr) {
			return;
		}
		if (size > 0) {
			std::memcpy(to, contents, size);
		}
		enough = waiting_size >= WRITE_SIZE;
	}
	if (enough) {
		wake.notify_one();
	}
}

void
SlamRecorder::add(char type, const std::vector<uint8_t> &contents)
{
	extra(type, contents.data(), contents.size());
}

void
SlamRecorder::frame(int64_t ts,
                    unsigned camera,
                    const uint8_t *pixels,
                    size_t stride,
                    unsigned width,
                    unsigned height,
                    const std::vector<Mask> &masks,
                    unsigned camera_count)
{
	Contents o;
	o.put(ts);
	o.put(uint8_t(camera));
	o.put(uint16_t(width));
	o.put(uint16_t(height));
	const size_t mask_count = std::min<size_t>(masks.size(), UINT8_MAX);
	o.put(uint8_t(mask_count));
	for (size_t i = 0; i < mask_count; i++) {
		o.put(masks[i].x);
		o.put(masks[i].y);
		o.put(masks[i].width);
		o.put(masks[i].height);
		o.put(masks[i].flags);
	}
	const size_t size = o.bytes.size() + size_t(width) * height;
	{
		std::lock_guard lock(mutex);
		if (camera == 0 && !ended && !closing) {
			// All cameras or none. The other records may use the last part, so those never go missing.
			if (accepted + camera_count * (size + 64) > max_bytes) {
				ended = true;
			} else if (waiting_size + camera_count * (size + 64) > max_waiting - max_waiting / 8) {
				lost_pictures++;
				skipped_picture = ts;
			} else {
				pictures++;
			}
		}
		if (ts == skipped_picture) {
			return;
		}
		uint8_t *to = reserve('F', size);
		if (to == nullptr) {
			return;
		}
		std::memcpy(to, o.bytes.data(), o.bytes.size());
		to += o.bytes.size();
		for (unsigned y = 0; y < height; y++) {
			std::memcpy(to + size_t(y) * width, pixels + y * stride, width);
		}
	}
	wake.notify_one();
}

SlamRecorder::Totals
SlamRecorder::totals()
{
	std::lock_guard lock(mutex);
	return {accepted, pictures, lost_pictures, ended};
}

void
SlamRecorder::calibration(const t_slam_calibration &c)
{
	for (int i = 0; i < c.cam_count; i++) {
		const t_camera_calibration &b = c.cams[i].base;
		Contents o;
		o.put(uint8_t(i));
		o.put(int32_t(b.image_size_pixels.w));
		o.put(int32_t(b.image_size_pixels.h));
		o.put(int32_t(b.distortion_model));
		o.put(b.intrinsics[0][0]);
		o.put(b.intrinsics[1][1]);
		o.put(b.intrinsics[0][2]);
		o.put(b.intrinsics[1][2]);
		for (double d : b.distortion_parameters_as_array) {
			o.put(d);
		}
		for (float m : c.cams[i].T_imu_cam.v) {
			o.put(m);
		}
		o.put(c.cams[i].frequency);
		add('C', o.bytes);
		if (c.cams[i].has_fisheye62) {
			Contents lens;
			lens.put(uint8_t(i));
			for (double d : c.cams[i].fisheye62) {
				lens.put(d);
			}
			add('L', lens.bytes);
		}
	}
	Contents o;
	for (const t_inertial_calibration *s : {&c.imu.base.accel, &c.imu.base.gyro}) {
		for (const auto &row : s->transform) {
			for (double d : row) {
				o.put(d);
			}
		}
		for (const auto *v : {&s->offset, &s->bias_std, &s->noise_std}) {
			for (double d : *v) {
				o.put(d);
			}
		}
	}
	o.put(c.imu.frequency);
	add('J', o.bytes);
}

void
SlamRecorder::imu(int64_t ts, const xrt_vec3 &accel, const xrt_vec3 &gyro)
{
	Contents o;
	o.bytes.reserve(32);
	o.put(ts);
	o.put(accel);
	o.put(gyro);
	add('I', o.bytes);
}

void
SlamRecorder::picture(int64_t ts,
                      const xrt_pose &pose,
                      const xrt_vec3 &velocity,
                      const openrift_slam_numbers &numbers,
                      bool with_points)
{
	const uint32_t count = with_points ? std::min<uint32_t>(numbers.point_count, UINT16_MAX) : 0;
	Contents o;
	o.bytes.reserve(80 + count * 17);
	o.put(ts);
	o.put(pose.orientation.x);
	o.put(pose.orientation.y);
	o.put(pose.orientation.z);
	o.put(pose.orientation.w);
	o.put(pose.position);
	o.put(velocity);
	o.put(numbers.accel_bias);
	o.put(numbers.gyro_bias);
	o.put(uint8_t((numbers.keyframe != 0 ? 1 : 0) | (with_points ? 2 : 0)));
	o.put(uint16_t(count));
	for (uint32_t i = 0; i < count; i++) {
		const openrift_slam_point &p = numbers.points[i];
		o.put(p.id);
		o.put(uint8_t(p.camera));
		o.put(scaled<uint16_t>(p.x, 64));
		o.put(scaled<uint16_t>(p.y, 64));
		const bool known = std::isfinite(p.error_x) && std::isfinite(p.error_y);
		o.put(known ? scaled<int16_t>(p.error_x, 256) : int16_t(INT16_MIN));
		o.put(known ? scaled<int16_t>(p.error_y, 256) : int16_t(INT16_MIN));
		o.put(p.inverse_distance);
	}
	add('P', o.bytes);
}

void
SlamRecorder::started_over()
{
	add('R', {});
}

uint64_t
SlamRecorder::left_out()
{
	std::lock_guard lock(mutex);
	return lost;
}

} // namespace xrt::auxiliary::tracking::slam
