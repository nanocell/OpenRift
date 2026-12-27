// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Steadies the poses of a visual-inertial tracker with the motion sensor's own path.
 * @ingroup aux_tracking
 */

#include "t_head_filter.hpp"

#include <Eigen/Cholesky>

#include <cmath>

using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace xrt::auxiliary::tracking {

namespace {

//! Without samples of the tracker for this long, start again from the next one.
constexpr double MAX_GAP_S = 0.5;
//! Extra accelerometer noise while strained.
constexpr double STRAIN_ACCEL = 0.1;
constexpr int STRAIN_SAMPLES = 10;

Vector3d
to_eigen(const xrt_vec3 &v)
{
	return {v.x, v.y, v.z};
}

xrt_vec3
to_xrt(const Vector3d &v)
{
	return {(float)v.x(), (float)v.y(), (float)v.z()};
}

Quaterniond
quat_exp(const Vector3d &v)
{
	double n = v.norm();
	double k = n > 1e-9 ? std::sin(n / 2) / n : 0.5;
	return Quaterniond(std::cos(n / 2), v.x() * k, v.y() * k, v.z() * k);
}

Vector3d
quat_log(const Quaterniond &q)
{
	Vector3d v = q.vec();
	double w = q.w();
	if (w < 0) {
		v = -v;
		w = -w;
	}
	double n = v.norm();
	return v * (n > 1e-9 ? 2 * std::atan2(n, w) / n : 2.0);
}

Matrix3d
skew(const Vector3d &v)
{
	Matrix3d m;
	m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
	return m;
}

} // namespace

void
HeadFilter::reset()
{
	*this = HeadFilter(p);
}

void
HeadFilter::set_strength(double strength)
{
	// 5 is the default. Each step trusts the tracker's single pose a third less.
	double k = std::pow(1.33, strength - 5);
	p.position = Params{}.position * k;
	p.turn = Params{}.turn * k;
}

void
HeadFilter::start(timepoint_ns when, const xrt_space_relation &rel, bool keep_bias)
{
	const xrt_quat &o = rel.pose.orientation;
	started = true;
	ts = when;
	q = Quaterniond(o.w, o.x, o.y, o.z).normalized();
	pos = to_eigen(rel.pose.position);
	vel = to_eigen(rel.linear_velocity);
	mean.setZero();
	strained = 0;

	// The sensor stays the same when the tracker makes a jump, so what was learned about it stays too.
	Eigen::Matrix<double, 6, 6> bias = P.bottomRightCorner<6, 6>();
	P.setZero();
	P.diagonal().segment<3>(0).setConstant(0.01 * 0.01);
	P.diagonal().segment<3>(3).setConstant(0.1 * 0.1);
	P.diagonal().segment<3>(6).setConstant(0.01 * 0.01);
	if (keep_bias) {
		P.bottomRightCorner<6, 6>() = bias;
	} else {
		bg.setZero();
		ba.setZero();
		P.diagonal().segment<3>(9).setConstant(0.005 * 0.005);
		P.diagonal().segment<3>(12).setConstant(0.1 * 0.1);
	}
}

HeadFilter::Result
HeadFilter::sample(timepoint_ns when, const Imu *imu, size_t count, const xrt_vec3 &gravity, xrt_space_relation *inout)
{
	difference = 0;
	double dt_all = time_ns_to_s(when - ts);
	// Without the sensor's samples up to the time of the pose there is no path to compare with.
	if (!started || when <= ts || dt_all > MAX_GAP_S || count == 0 || imu[count - 1].ts < when - U_TIME_1MS_IN_NS * 5) {
		start(when, *inout, started);
		return Result::STARTED;
	}

	// Carry the head along with the sensor.
	const Vector3d g = to_eigen(gravity);
	const Vector3d vel_before = vel;
	Mat15 F = Mat15::Identity();
	timepoint_ns at = ts;
	Vector3d w = Vector3d::Zero();
	for (size_t i = 0; i < count && at < when; i++) {
		timepoint_ns next = i + 1 == count ? when : std::min(imu[i].ts, when);
		if (next <= at) {
			continue;
		}
		double dt = time_ns_to_s(next - at);
		at = next;

		w = to_eigen(imu[i].gyro) - bg;
		Vector3d a = to_eigen(imu[i].accel) - ba;
		q = (q * quat_exp(w * dt)).normalized();
		Matrix3d R = q.toRotationMatrix();
		Vector3d felt = R * a;
		Vector3d moved = felt + g;

		// F = step * F, only the rows that change. The position's row first: it uses the old velocity's.
		F.middleRows<3>(6) += F.middleRows<3>(3) * dt;
		F.middleRows<3>(3) -= skew(felt) * dt * F.middleRows<3>(0) + R * dt * F.middleRows<3>(12);
		F.middleRows<3>(0) -= R * dt * F.middleRows<3>(9);

		pos += vel * dt + moved * (dt * dt / 2);
		vel += moved * dt;
	}
	ts = when;

	// Errors that grow with the motion: the sensor's scale, its place, and the time between it and the cameras.
	double motion = (vel - vel_before).norm() / dt_all + w.norm() / 2;
	double accel = p.accel + p.by_motion * motion;
	double gyro = p.gyro * (1 + 2 * w.norm());
	if (strained > 0) {
		strained--;
		accel += STRAIN_ACCEL;
	}
	P = F * P * F.transpose();
	P.diagonal().segment<3>(0).array() += gyro * gyro * dt_all;
	P.diagonal().segment<3>(3).array() += accel * accel * dt_all;
	P.diagonal().segment<3>(6).array() += 1e-10;
	P.diagonal().segment<3>(9).array() += p.gyro_walk * p.gyro_walk * dt_all;
	P.diagonal().segment<3>(12).array() += p.accel_walk * p.accel_walk * dt_all;

	// Compare with the tracker.
	const xrt_quat &o = inout->pose.orientation;
	Quaterniond q_tracker = Quaterniond(o.w, o.x, o.y, o.z).normalized();
	Eigen::Matrix<double, 6, 1> z;
	z.head<3>() = quat_log(q_tracker * q.conjugate());
	z.tail<3>() = to_eigen(inout->pose.position) - pos;
	difference = z.tail<3>().norm();
	if (!z.allFinite() || difference > p.max_position || z.head<3>().norm() > p.max_turn) {
		start(when, *inout, z.allFinite());
		return Result::FOLLOWED;
	}
	mean = 0.8 * mean + 0.2 * z.tail<3>();
	if (mean.norm() > p.strain_position) {
		strained = STRAIN_SAMPLES;
	}

	// Rows 0-2 and 6-8 of the state are what the tracker measures.
	Eigen::Matrix<double, 6, 15> HP;
	HP.topRows<3>() = P.middleRows<3>(0);
	HP.bottomRows<3>() = P.middleRows<3>(6);
	Eigen::Matrix<double, 6, 6> S;
	S.leftCols<3>() = HP.middleCols<3>(0);
	S.rightCols<3>() = HP.middleCols<3>(6);
	S.diagonal().head<3>().array() += p.turn * p.turn;
	S.diagonal().tail<3>().array() += p.position * p.position;
	Eigen::Matrix<double, 15, 6> K = S.ldlt().solve(HP).transpose();
	Eigen::Matrix<double, 15, 1> x = K * z;
	P -= K * HP;
	P = (0.5 * (P + P.transpose())).eval();

	q = (quat_exp(x.segment<3>(0)) * q).normalized();
	vel += x.segment<3>(3);
	pos += x.segment<3>(6);
	bg += x.segment<3>(9);
	ba += x.segment<3>(12);

	inout->pose.orientation = {(float)q.x(), (float)q.y(), (float)q.z(), (float)q.w()};
	inout->pose.position = to_xrt(pos);
	inout->linear_velocity = to_xrt(vel);
	return Result::FILTERED;
}

xrt_vec3
HeadFilter::gyro_bias() const
{
	return to_xrt(bg);
}

xrt_vec3
HeadFilter::accel_bias() const
{
	return to_xrt(ba);
}

} // namespace xrt::auxiliary::tracking
