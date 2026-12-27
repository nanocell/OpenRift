// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Finds what moves by itself in the room, such as a screen that shows what the headset shows.
 * @ingroup aux_tracking
 */
#include "t_slam_moving_pictures.hpp"

#include "util/u_logging.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

namespace xrt::auxiliary::tracking::slam {

namespace {

	constexpr int64_t kMs = 1000 * 1000;

	//! A point is judged after this time, and again and again.
	constexpr int64_t kJudgeNs = 700 * kMs;
	//! A track with a gap like this is another point.
	constexpr int64_t kGapNs = 200 * kMs;
	//! That a place moved, across the line of sight. Head tracking itself is far better in this time.
	constexpr double kMovedM = 0.025;
	//! Nearer than that it is a hand or a controller, which have their own masks.
	constexpr double kNearM = 0.8, kFarM = 6;
	//! Two lines that are nearly parallel say little about the distance.
	constexpr double kMinAngleRad = 0.012;
	//! What was judged in this time counts.
	constexpr int64_t kEvidenceNs = 8000 * kMs;
	constexpr int kEnough = 8;
	//! Everything that moves together with a place lies this close to it.
	constexpr double kReachM = 0.9;
	constexpr double kMarginM = 0.10;
	//! A screen isn't larger, and thinner than that, seen by cameras with their errors.
	constexpr double kLargestM = 2.2, kFlatM = 0.045;
	constexpr int64_t kKeepScreenNs = 1800 * 1000 * kMs, kKeepOtherNs = 4000 * kMs;
	//! Head tracking needs the rest of the picture.
	constexpr double kLargestShare = 0.45;

} // namespace

Eigen::Vector2d
MovingPictures::Lens::distort(const Eigen::Vector2d &at) const
{
	const double x = at.x(), y = at.y(), t = at.squaredNorm();
	const double r = 1 + t * (k[0] + t * (k[1] + t * (k[2] + t * (k[3] + t * (k[4] + t * k[5])))));
	return {x * r + 2 * k[6] * x * y + k[7] * (t + 2 * x * x), y * r + 2 * k[7] * x * y + k[6] * (t + 2 * y * y)};
}

Eigen::Vector3d
MovingPictures::Lens::direction(double px, double py) const
{
	const Eigen::Vector2d want((px - cx) / fx, (py - cy) / fy);
	Eigen::Vector2d v = want;
	for (int i = 0; i < 8; i++) {
		constexpr double h = 1e-5;
		const Eigen::Vector2d f = distort(v);
		Eigen::Matrix2d j;
		j.col(0) = (distort(v + Eigen::Vector2d(h, 0)) - f) / h;
		j.col(1) = (distort(v + Eigen::Vector2d(0, h)) - f) / h;
		const Eigen::Vector2d step = j.inverse() * (want - f);
		v += step;
		if (step.squaredNorm() < 1e-14) {
			break;
		}
	}
	const double a = v.norm();
	const double s = a > 1e-9 ? std::sin(a) / a : 1;
	return turn * Eigen::Vector3d(v.x() * s, v.y() * s, std::cos(a));
}

void
MovingPictures::calibration(const t_slam_calibration &c, bool exact_lenses)
{
	std::lock_guard lock(mutex);
	lenses.clear();
	for (int i = 0; i < c.cam_count; i++) {
		const t_slam_camera_calibration &cam = c.cams[i];
		const t_camera_calibration &b = cam.base;
		Lens l{};
		l.fx = b.intrinsics[0][0], l.fy = b.intrinsics[1][1], l.cx = b.intrinsics[0][2], l.cy = b.intrinsics[1][2];
		l.width = b.image_size_pixels.w, l.height = b.image_size_pixels.h;
		if (exact_lenses && cam.has_fisheye62) {
			std::copy(std::begin(cam.fisheye62), std::end(cam.fisheye62), std::begin(l.k));
		} else if (b.distortion_model == T_DISTORTION_FISHEYE_KB4) {
			l.k[0] = b.kb4.k1, l.k[1] = b.kb4.k2, l.k[2] = b.kb4.k3, l.k[3] = b.kb4.k4;
		} else {
			lenses.clear(); // Another headset. Then this isn't for it.
			return;
		}
		for (int row = 0; row < 3; row++) {
			for (int col = 0; col < 3; col++) {
				l.turn(row, col) = cam.T_imu_cam.v[col * 4 + row];
			}
			l.place(row) = cam.T_imu_cam.v[12 + row];
		}
		lenses.push_back(l);
	}
}

void
MovingPictures::clear()
{
	std::lock_guard lock(mutex);
	tracks.clear();
	moving.clear();
	still.clear();
	new_moving.clear();
	new_still = 0;
	found.reset();
	pose_ns = 0;
	last_find_ns = 0;
}

std::optional<MovingPictures::Area>
MovingPictures::area()
{
	std::lock_guard lock(mutex);
	return found;
}

void
MovingPictures::judge(const Track &track, int64_t ts)
{
	const Eigen::Vector3d sight = (track.last - track.head).normalized();
	Eigen::Vector3d own = track.last - track.start;
	own -= sight * own.dot(sight);
	const double moved = own.norm();
	if (moved > kMovedM) {
		new_moving.push_back({ts, track.sum / track.count, moved});
	} else if (moved < kMovedM / 2) {
		still.push_back({ts, track.sum / track.count, moved});
		new_still++;
	}
}

void
MovingPictures::picture(int64_t ts, const xrt_space_relation &rel, const openrift_slam_point *points, uint32_t count)
{
	std::lock_guard lock(mutex);
	const xrt_quat &o = rel.pose.orientation;
	pose_q = Eigen::Quaterniond(o.w, o.x, o.y, o.z).normalized();
	pose_p = {rel.pose.position.x, rel.pose.position.y, rel.pose.position.z};
	speed = {rel.linear_velocity.x, rel.linear_velocity.y, rel.linear_velocity.z};
	turning = {rel.angular_velocity.x, rel.angular_velocity.y, rel.angular_velocity.z};
	pose_ns = ts;
	if (lenses.empty()) {
		return;
	}

	struct Seen
	{
		uint32_t id, camera;
		float x, y;
	};
	std::vector<Seen> seen;
	seen.reserve(count);
	for (uint32_t i = 0; i < count; i++) {
		if (points[i].camera < lenses.size()) {
			seen.push_back({points[i].id, points[i].camera, points[i].x, points[i].y});
		}
	}
	std::sort(seen.begin(), seen.end(), [](const Seen &a, const Seen &b) { return a.id < b.id; });
	for (size_t i = 0; i + 1 < seen.size(); i++) {
		const Seen &a = seen[i], &b = seen[i + 1];
		if (a.id != b.id || (i > 0 && seen[i - 1].id == a.id)) {
			continue; // Seen by one camera only, or done already.
		}
		const Lens &la = lenses[a.camera], &lb = lenses[b.camera];
		const Eigen::Vector3d da = la.direction(a.x, a.y), db = lb.direction(b.x, b.y), n = lb.place - la.place;
		const double c = da.dot(db), s2 = 1 - c * c;
		if (s2 < kMinAngleRad * kMinAngleRad) {
			continue;
		}
		const double za = (n.dot(da) - c * n.dot(db)) / s2, zb = (c * n.dot(da) - n.dot(db)) / s2;
		if (za < kNearM || za > kFarM || zb <= 0) {
			continue;
		}
		const Eigen::Vector3d x = pose_p + pose_q * ((la.place + da * za + lb.place + db * zb) / 2);
		auto [it, added] = tracks.try_emplace(a.id);
		Track &t = it->second;
		if (added || ts - t.last_ns > kGapNs) {
			t = {ts, ts, x, x, x, 1, pose_p};
			continue;
		}
		t.last = x, t.last_ns = ts, t.sum += x, t.count++;
		if (ts - t.start_ns >= kJudgeNs) {
			judge(t, ts);
			t = {ts, ts, x, x, x, 1, pose_p};
		}
	}

	if (ts - last_find_ns >= 700 * kMs) {
		last_find_ns = ts;
		for (auto it = tracks.begin(); it != tracks.end();) {
			it = ts - it->second.last_ns > kGapNs ? tracks.erase(it) : std::next(it);
		}
		// When a good part of the room seems to move at the same time, it is head tracking that slips. What stood
		// still before says nothing about that. A slip that has just begun shows in the next look too.
		if (new_moving.size() * 2 <= new_still) {
			moving.insert(moving.end(), new_moving.begin(), new_moving.end());
		} else if (new_moving.size() > new_still) {
			moving.clear();
		}
		new_moving.clear();
		new_still = 0;
		for (auto *list : {&moving, &still}) {
			while (!list->empty() && ts - list->front().ts > kEvidenceNs) {
				list->pop_front();
			}
		}
		find(ts);
	}
}

void
MovingPictures::find(int64_t ts)
{
	if (found && ts > found->until_ns) {
		found.reset();
	}
	if (moving.size() < size_t(kEnough)) {
		return;
	}
	// The place with the most of them around it. There are some hundred at most.
	const Place *best = nullptr;
	size_t most = 0;
	for (const Place &p : moving) {
		const size_t n = size_t(std::count_if(moving.begin(), moving.end(),
		                                      [&](const Place &q) { return (q.at - p.at).norm() < kReachM / 2; }));
		if (n > most) {
			most = n, best = &p;
		}
	}
	std::vector<Eigen::Vector3d> in;
	Eigen::Vector3d middle = best->at;
	for (int round = 0; round < 3; round++) {
		in.clear();
		Eigen::Vector3d sum = Eigen::Vector3d::Zero();
		for (const Place &p : moving) {
			if ((p.at - middle).norm() < kReachM) {
				in.push_back(p.at);
				sum += p.at;
			}
		}
		if (in.empty()) {
			return;
		}
		middle = sum / double(in.size());
	}
	if (in.size() < size_t(kEnough)) {
		return;
	}
	Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
	for (const auto &p : in) {
		cov += (p - middle) * (p - middle).transpose();
	}
	cov /= double(in.size());
	const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
	Area a{};
	a.middle = middle;
	a.axes = solver.eigenvectors();
	a.flat = std::sqrt(std::max(0.0, solver.eigenvalues()(0))) < kFlatM && in.size() >= size_t(2 * kEnough);
	for (int i = 0; i < 3; i++) {
		std::vector<double> along;
		for (const auto &p : in) {
			along.push_back((p - middle).dot(a.axes.col(i)));
		}
		std::sort(along.begin(), along.end());
		const size_t cut = along.size() / 20;
		a.low(i) = along[cut] - kMarginM;
		a.high(i) = along[along.size() - 1 - cut] + kMarginM;
	}
	if ((a.high - a.low).maxCoeff() > kLargestM) {
		return;
	}
	// Points that stand still where the others move: then it isn't the area that moves.
	const auto inside = [](const Area &area, const Eigen::Vector3d &p, double margin) {
		const Eigen::Vector3d q = area.axes.transpose() * (p - area.middle);
		return ((q - area.low).array() > margin).all() && ((area.high - q).array() > margin).all();
	};
	const auto quiet = std::count_if(still.begin(), still.end(), [&](const Place &p) { return inside(a, p.at, kMarginM); });
	if (size_t(quiet) > in.size()) {
		return;
	}
	a.until_ns = ts + (a.flat ? kKeepScreenNs : kKeepOtherNs);

	const bool same = found && (found->middle - a.middle).norm() < kReachM;
	if (same && found->flat) {
		// Points show up only around the mask now, so the area can only grow.
		Area grown = *found;
		for (const auto &p : in) {
			const Eigen::Vector3d q = grown.axes.transpose() * (p - grown.middle);
			if (std::abs(q(0)) < 3 * kMarginM) {
				grown.low = grown.low.cwiseMin(q - Eigen::Vector3d::Constant(kMarginM / 2));
				grown.high = grown.high.cwiseMax(q + Eigen::Vector3d::Constant(kMarginM / 2));
			}
		}
		if ((grown.high - grown.low).maxCoeff() <= kLargestM) {
			found = grown;
		}
		found->until_ns = ts + kKeepScreenNs;
		return;
	}
	if (found && found->flat && !a.flat) {
		return; // Somebody walks by. The screen matters more.
	}
	if (a.flat) {
		// Always, because the default level of the log is warning.
		U_LOG_IFL_I(U_LOGGING_INFO,
		            "Head tracking ignores a moving picture, probably a screen: %.2f x %.2f m, %.1f m away, "
		            "points moving=%zu standing still in the room=%zu",
		            a.high(2) - a.low(2) - 2 * kMarginM, a.high(1) - a.low(1) - 2 * kMarginM,
		            (a.middle - pose_p).norm(), in.size(), still.size());
	}
	found = a;
}

std::optional<MovingPictures::Rect>
MovingPictures::mask(int64_t ts, uint32_t camera)
{
	std::lock_guard lock(mutex);
	if (!found || camera >= lenses.size() || pose_ns == 0 || ts > found->until_ns) {
		return std::nullopt;
	}
	const double dt = std::clamp(double(ts - pose_ns) * 1e-9, 0.0, 0.2);
	const Eigen::Vector3d p = pose_p + speed * dt, v = turning * dt;
	const double angle = v.norm();
	const Eigen::Quaterniond q =
	    angle > 1e-9 ? Eigen::Quaterniond(Eigen::AngleAxisd(angle, v / angle)) * pose_q : pose_q;
	const Lens &l = lenses[camera];

	double x0 = l.width, y0 = l.height, x1 = 0, y1 = 0;
	constexpr int kSteps = 8;
	for (int i = 0; i <= kSteps; i++) {
		for (int j = 0; j <= kSteps; j++) {
			const Eigen::Vector3d at(0, found->low(1) + (found->high(1) - found->low(1)) * i / kSteps,
			                         found->low(2) + (found->high(2) - found->low(2)) * j / kSteps);
			const Eigen::Vector3d x = l.turn.transpose() * (q.conjugate() * (found->middle + found->axes * at - p) - l.place);
			const double r = std::hypot(x.x(), x.y()), theta = std::atan2(r, x.z());
			if (theta > 1.35 || r < 1e-9) {
				continue; // Outside of what the lens shows, or exactly in the middle, where its neighbours do.
			}
			const Eigen::Vector2d d = l.distort(Eigen::Vector2d(x.x(), x.y()) * (theta / r));
			const double px = l.fx * d.x() + l.cx, py = l.fy * d.y() + l.cy;
			x0 = std::min(x0, px), x1 = std::max(x1, px), y0 = std::min(y0, py), y1 = std::max(y1, py);
		}
	}
	x0 = std::max(x0, 0.0), y0 = std::max(y0, 0.0);
	x1 = std::min(x1, double(l.width)), y1 = std::min(y1, double(l.height));
	if (x1 - x0 < 4 || y1 - y0 < 4 || (x1 - x0) * (y1 - y0) > kLargestShare * l.width * l.height) {
		return std::nullopt;
	}
	return Rect{float(x0), float(y0), float(x1 - x0), float(y1 - y0)};
}

} // namespace xrt::auxiliary::tracking::slam
