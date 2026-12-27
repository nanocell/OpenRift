// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Records what head tracking works with, for studying it offline.
 *
 * The file starts with "RSHT" and u32 version 1. All values are little endian and written one by one, without padding.
 * A record is: u8 type, u32 size of what follows, then the contents.
 *   'C' camera: u8 index, i32 width, i32 height, i32 distortion model, 4 f64 fx fy cx cy, 14 f64 distortion, 16 f32
 *       transform between the motion sensor and the camera (column major, as given to the tracker), f64 pictures/s
 *   'L' the exact lens of the camera before it, whichever of the two head tracking uses: u8 index, 8 f64 k1 to k6, p1, p2
 *   'J' motion sensor: for the accelerometer and then the gyroscope 9 f64 transform, 3 f64 offset, 3 f64 bias
 *       deviation, 3 f64 noise deviation; then f64 samples/s
 *   'I' motion sample: i64 time, 3 f32 acceleration, 3 f32 rotation speed
 *   'P' tracked picture: i64 time, 7 f32 pose (x y z w, position), 3 f32 velocity, 3 f32 estimated error of the
 *       accelerometer, 3 f32 of the gyroscope, u8 flags (1 became a reference picture, 2 with points), u16 points, for
 *       each: u32 id, u8 camera, 2 u16 where it was seen in 1/64 pixel, 2 i16 expected minus seen in 1/256 pixel
 *       (-32768 when its distance isn't known), f32 inverse distance
 *   'R' tracking started over: nothing
 * Only in a recording with pictures, which the user starts and which ends after three minutes:
 *   'F' picture: i64 time, u8 camera, u16 width, u16 height, u8 masks, for each: 4 f32 x y width height, u8 flags (1
 *       head tracking got it, 2 for a forearm); then the pixels, one byte each, row by row. Written just before head
 *       tracking gets the same picture.
 *       A picture that is left out is missing for all cameras.
 *   Those of the driver, see rift_s_recording.h.
 * A thread of its own writes the file. Records are left out when the disk cannot keep up, so do not count on each one.
 * @ingroup aux_tracking
 */
#pragma once

#include "tracking/t_tracking.h"
#include "tracking/t_vit_loader.h"

#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace xrt::auxiliary::tracking::slam {

//! The callers must not wait for a disk, so they only add to what waits, and a thread writes that.
class SlamRecorder
{
public:
	//! Returns null when the file cannot be written.
	static std::unique_ptr<SlamRecorder>
	open(const std::string &path, uint64_t max_bytes, size_t max_waiting = 1024 * 1024);
	~SlamRecorder();

	void
	calibration(const t_slam_calibration &c);
	void
	imu(int64_t ts, const xrt_vec3 &accel, const xrt_vec3 &gyro);
	void
	picture(int64_t ts,
	        const xrt_pose &pose,
	        const xrt_vec3 &velocity,
	        const openrift_slam_numbers &numbers,
	        bool with_points);
	void
	started_over();
	//! One camera's picture. When the first camera's doesn't fit, those of the other cameras are left out as well.
	struct Mask
	{
		float x, y, width, height;
		uint8_t flags;
	};
	void
	frame(int64_t ts,
	      unsigned camera,
	      const uint8_t *pixels,
	      size_t stride,
	      unsigned width,
	      unsigned height,
	      const std::vector<Mask> &masks,
	      unsigned camera_count);
	void
	extra(char type, const void *contents, size_t size);

	//! Writes what still waits. Nothing is recorded after this. May take a second with pictures.
	void
	close();

	//! Records that the disk was too slow for.
	uint64_t
	left_out();
	struct Totals
	{
		uint64_t bytes, pictures, lost_pictures;
		bool ended;
	};
	Totals
	totals();

private:
	SlamRecorder() = default;
	void
	add(char type, const std::vector<uint8_t> &contents);
	//! Room for a record, or null when it is left out. Holds the lock.
	uint8_t *
	reserve(char type, size_t size);
	void
	write_waiting();

	std::mutex mutex; //!< Guards all below but file, path and writer
	std::condition_variable wake;
	std::deque<std::vector<uint8_t>> waiting; //!< In pieces, so a large amount never has to move
	std::vector<std::vector<uint8_t>> spare;  //!< Pieces to use again
	size_t waiting_size = 0, max_waiting = 0;
	uint64_t pictures = 0, lost_pictures = 0;
	int64_t skipped_picture = INT64_MIN;
	uint64_t accepted = 0, max_bytes = 0, lost = 0;
	bool ended = false; //!< At the size limit, or the disk refused
	bool closing = false;

	std::FILE *file = nullptr;
	std::string path;
	std::thread writer;
};

} // namespace xrt::auxiliary::tracking::slam
