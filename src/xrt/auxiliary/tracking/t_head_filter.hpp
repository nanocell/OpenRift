// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Steadies the poses of a visual-inertial tracker with the motion sensor's own path.
 * @ingroup aux_tracking
 */

#pragma once

#include "xrt/xrt_defines.h"
#include "util/u_time.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>

namespace xrt::auxiliary::tracking {

/*!
 * An error-state Kalman filter behind the tracker.
 *
 * The tracker works out each pose from the few points it sees at that moment, so its poses tremble and slide by a
 * millimetre or more, thirty times a second. Over a second the motion sensor alone is much steadier than that. This
 * filter carries the head along with the motion sensor and lets the tracker's poses correct it slowly, together with
 * what the sensor reads wrong (its biases).
 *
 * Fast motion makes the sensor's path less certain, so there the tracker counts for more. When the two disagree by more
 * than tremble the filter takes the tracker's pose as it is: a real correction must never be held back for long.
 */
class HeadFilter
{
public:
	struct Params
	{
		double accel = 0.004;     //!< Noise of the accelerometer's path when still, m/s^2 per sqrt(Hz)
		double gyro = 0.0008;     //!< The same of the gyroscope, rad/s per sqrt(Hz)
		double by_motion = 0.01;  //!< More accelerometer noise per m/s^2 and per 2 rad/s of motion
		double position = 0.006;  //!< Tremble of the tracker's position, metres
		double turn = 0.003;      //!< Tremble of the tracker's orientation, radians
		double accel_walk = 5e-4; //!< How fast the accelerometer's bias wanders
		double gyro_walk = 2e-5;  //!< How fast the gyroscope's bias wanders
		double max_position = 0.03;  //!< Take the tracker's pose as it is beyond this, metres
		double max_turn = 0.035;     //!< and beyond this, radians
		double strain_position = 0.006; //!< A lasting disagreement of this size makes the filter follow faster
	};

	struct Imu
	{
		timepoint_ns ts;
		xrt_vec3 gyro;
		xrt_vec3 accel;
	};

	enum class Result
	{
		STARTED,  //!< Nothing to compare with, the tracker's pose was taken as it is
		FILTERED, //!< The pose was steadied
		FOLLOWED, //!< The tracker disagreed too much, its pose was taken as it is
	};

	HeadFilter() = default;
	explicit HeadFilter(const Params &params) : p(params) {}

	//! Forget everything but the settings, for example when the tracker starts a new map.
	void
	reset();

	/*!
	 * A new sample of the tracker.
	 *
	 * @param ts      Time of the sample
	 * @param imu     Every motion sensor sample after the last sample of the tracker, oldest first, and the first
	 *                one at or after @p ts
	 * @param count   How many
	 * @param gravity What to add to the accelerometer in the world, the opposite of what it reads at rest
	 * @param inout   In: the tracker's pose and velocity. Out: the steadied ones.
	 */
	Result
	sample(timepoint_ns ts, const Imu *imu, size_t count, const xrt_vec3 &gravity, xrt_space_relation *inout);

	//! 1 follows the tracker closely, 10 trusts the motion sensor most.
	void
	set_strength(double strength);

	//! What to take off the sensor's readings, in the sensor's frame.
	xrt_vec3
	gyro_bias() const;
	xrt_vec3
	accel_bias() const;

	//! The tracker's position minus the filter's at the last sample, before the filter used it, metres.
	double
	last_difference() const
	{
		return difference;
	}

private:
	using Mat15 = Eigen::Matrix<double, 15, 15>;

	Params p{};
	bool started = false;
	timepoint_ns ts = 0;
	Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
	Eigen::Vector3d pos = Eigen::Vector3d::Zero();
	Eigen::Vector3d vel = Eigen::Vector3d::Zero();
	Eigen::Vector3d bg = Eigen::Vector3d::Zero();
	Eigen::Vector3d ba = Eigen::Vector3d::Zero();
	Eigen::Vector3d mean = Eigen::Vector3d::Zero(); //!< Running mean of the differences in position
	Mat15 P = Mat15::Zero();                        //!< Turn (world), velocity, position, gyro bias, accel bias
	int strained = 0;                               //!< Samples left in which to follow faster
	double difference = 0;

	void
	start(timepoint_ns when, const xrt_space_relation &rel, bool keep_bias);
};

} // namespace xrt::auxiliary::tracking
