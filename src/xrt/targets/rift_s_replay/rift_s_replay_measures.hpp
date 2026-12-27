// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Judges a replay of head tracking with the motion sensor, the still steps and the controllers on the table.
 */
#pragma once

#include "rift_s_replay_recording.hpp"

#include <functional>
#include <optional>
#include <random>
#include <set>

namespace rift_s::replay {

constexpr int kSteps = 9;
constexpr double kNone = std::numeric_limits<double>::quiet_NaN();

inline double
percentile(std::vector<double> v, double part)
{
	if (v.empty())
		return kNone;
	const size_t i = std::min(v.size() - 1, size_t(part * double(v.size())));
	std::nth_element(v.begin(), v.begin() + ptrdiff_t(i), v.end());
	return v[i];
}

inline Vec3
median(const std::vector<Vec3> &v)
{
	Vec3 out;
	for (int k = 0; k < 3; k++) {
		std::vector<double> one;
		for (const Vec3 &p : v)
			one.push_back(p[k]);
		out[k] = percentile(one, 0.5);
	}
	return out;
}

inline Quat
turned(const Vec3 &angle)
{
	const double a = angle.norm();
	return a < 1e-12 ? Quat::Identity() : Quat(Eigen::AngleAxisd(a, angle / a));
}

inline double
angle_between(const Quat &a, const Quat &b)
{
	return 2 * std::atan2((a.conjugate() * b).vec().norm(), std::abs((a.conjugate() * b).w()));
}

class Motion
{
	const std::vector<Imu> &imu;

	size_t
	after(int64_t t) const
	{
		return size_t(std::lower_bound(imu.begin(), imu.end(), t, [](const Imu &s, int64_t x) { return s.t < x; }) -
		              imu.begin());
	}

public:
	explicit Motion(const std::vector<Imu> &samples) : imu(samples) {}

	//! Calls with the length of each piece and its sample, with the pieces cut at both ends.
	void
	each(int64_t from, int64_t to, const std::function<void(double, double, const Imu &)> &use) const
	{
		int64_t t = from;
		for (size_t i = after(from + 1); t < to && i < imu.size(); i++) {
			const int64_t end = std::min(to, imu[i].t);
			use(double(t - from) / 1e9, double(end - t) / 1e9, imu[i]);
			t = end;
		}
	}
	bool
	covers(int64_t from, int64_t to) const
	{
		const size_t a = after(from), b = after(to);
		if (a == 0 || b >= imu.size())
			return false;
		for (size_t i = a; i <= b; i++)
			if (imu[i].t - imu[i - 1].t > 20'000'000)
				return false;
		return true;
	}
	//! How far the sensor turned.
	Quat
	turn(int64_t from, int64_t to, const Vec3 &bias) const
	{
		Quat q = Quat::Identity();
		each(from, to, [&](double, double dt, const Imu &s) { q = (q * turned((s.gyro - bias) * dt)).normalized(); });
		return q;
	}
	double
	mean_turn_rate(int64_t from, int64_t to, const Vec3 &bias) const
	{
		double sum = 0, time = 0;
		each(from, to, [&](double, double dt, const Imu &s) { sum += (s.gyro - bias).norm() * dt, time += dt; });
		return time > 0 ? sum / time : kNone;
	}
};

/*!
 * By how much the middle one of three poses, or what follows it, is off from what the motion sensor says, in metres.
 * It needs no speed: a view that jumps by 2 mm shows as 2 mm in the picture before the jump and in the one after it.
 */
inline std::optional<Vec3>
jump(const Motion &motion, const Tracked &a, const Tracked &b, const Tracked &c)
{
	const double h1 = double(b.t - a.t) / 1e9, h2 = double(c.t - b.t) / 1e9;
	if (h1 <= 0 || h2 <= 0 || h1 > 0.05 || h2 > 0.05 || !motion.covers(a.t, c.t))
		return std::nullopt;
	const Vec3 gravity(0, 0, -9.81);
	Vec3 expected = Vec3::Zero();
	Quat q = b.world_from_imu.q * motion.turn(a.t, b.t, b.gyro_bias).conjugate();
	motion.each(a.t, c.t, [&](double at, double dt, const Imu &s) {
		const Quat middle = q * turned((s.gyro - b.gyro_bias) * dt / 2);
		const double mid = at + dt / 2;
		const double weight = mid < h1 ? mid / h1 : (h1 + h2 - mid) / h2;
		expected += weight * dt * (middle * (s.accel - b.accel_bias) + gravity);
		q = (q * turned((s.gyro - b.gyro_bias) * dt)).normalized();
	});
	const Vec3 seen = (c.world_from_imu.p - b.world_from_imu.p) / h2 - (b.world_from_imu.p - a.world_from_imu.p) / h1;
	return Vec3((seen - expected) * std::min(h1, h2));
}

//! In this order in the results file.
using Results = std::vector<std::pair<std::string, double>>;

inline double
find(const Results &r, const std::string &name)
{
	for (const auto &[n, v] : r)
		if (n == name)
			return v;
	return kNone;
}

//! Where a pose was at a time between two pictures.
inline std::optional<Pose>
pose_at(const std::vector<Tracked> &poses, int64_t t)
{
	const auto next = std::lower_bound(poses.begin(), poses.end(), t, [](const Tracked &p, int64_t x) { return p.t < x; });
	if (next == poses.begin() || next == poses.end() || next->t - std::prev(next)->t > 100'000'000)
		return std::nullopt;
	const Tracked &a = *std::prev(next);
	const double part = double(t - a.t) / double(next->t - a.t);
	return Pose{a.world_from_imu.q.slerp(part, next->world_from_imu.q),
	            a.world_from_imu.p * (1 - part) + next->world_from_imu.p * part};
}

inline Results
judge(const Recording &recording, const std::vector<Tracked> &poses)
{
	const Motion motion(recording.imu);
	Results out;
	auto put = [&](const std::string &name, double value) { out.emplace_back(name, value); };
	auto in_step = [](int step) { return step == 0 ? std::string() : "step" + std::to_string(step) + "_"; };

	// The first seconds are for tracking to begin.
	size_t first = 0;
	while (first < poses.size() && poses[first].t < poses.front().t + 3'000'000'000)
		first++;

	std::vector<std::optional<Vec3>> jumps(poses.size());
	for (size_t i = first + 1; i + 1 < poses.size(); i++)
		jumps[i] = jump(motion, poses[i - 1], poses[i], poses[i + 1]);

	put("pictures", double(poses.size()));
	for (int step = 0; step <= kSteps; step++) { // 0 is all of them.
		int over[3] = {}, pictures = 0;
		bool above[3] = {};
		const double limit[3] = {0.001, 0.002, 0.004};
		std::vector<double> sizes, turns;
		double minutes = 0;
		for (size_t i = first; i < poses.size(); i++) {
			if (step != 0 && poses[i].step != step) {
				std::fill(std::begin(above), std::end(above), false);
				continue;
			}
			pictures++;
			if (i > first)
				minutes += std::min(0.1, double(poses[i].t - poses[i - 1].t) / 1e9) / 60;
			if (i > first && motion.covers(poses[i - 1].t, poses[i].t) && poses[i].t - poses[i - 1].t < 50'000'000) {
				const Quat seen = poses[i - 1].world_from_imu.q.conjugate() * poses[i].world_from_imu.q;
				turns.push_back(angle_between(seen, motion.turn(poses[i - 1].t, poses[i].t, poses[i].gyro_bias)) * 180 /
				                M_PI);
			}
			if (!jumps[i])
				continue;
			const double size = jumps[i]->norm();
			sizes.push_back(size);
			for (int k = 0; k < 3; k++) {
				over[k] += size > limit[k] && !above[k]; // Both sides of one jump count once.
				above[k] = size > limit[k];
			}
		}
		if (pictures < 30)
			continue;
		put(in_step(step) + "over1mm_per_min", over[0] / minutes);
		put(in_step(step) + "over2mm_per_min", over[1] / minutes);
		put(in_step(step) + "over4mm_per_min", over[2] / minutes);
		put(in_step(step) + "jump_median_mm", percentile(sizes, 0.5) * 1e3);
		put(in_step(step) + "jump_p95_mm", percentile(sizes, 0.95) * 1e3);
		put(in_step(step) + "jump_max_mm", percentile(sizes, 1) * 1e3);
		put(in_step(step) + "turn_error_p95_deg", percentile(turns, 0.95));
	}

	// The slide while the head doesn't turn: how far the view goes in 0.7 s.
	std::vector<double> slides;
	for (size_t i = first, j = first; i < poses.size(); i++) {
		while (j < poses.size() && poses[j].t < poses[i].t + 700'000'000)
			j++;
		if (j == poses.size())
			break;
		if (poses[j].t - poses[i].t < 800'000'000 && motion.mean_turn_rate(poses[i].t, poses[j].t, poses[i].gyro_bias) < 0.02)
			slides.push_back((poses[j].world_from_imu.p - poses[i].world_from_imu.p).norm() * 1e3);
	}
	put("slide_seconds", double(slides.size()) / 30);
	put("slide_median_mm", percentile(slides, 0.5));
	put("slide_p95_mm", percentile(slides, 0.95));

	// The turn over 5 s, which shows an error of the angle instead of noise.
	std::vector<double> long_turns;
	for (size_t i = first, j = first; i < poses.size(); i += 15) {
		while (j < poses.size() && poses[j].t < poses[i].t + 5'000'000'000)
			j++;
		if (j == poses.size())
			break;
		if (!motion.covers(poses[i].t, poses[j].t))
			continue;
		const Quat seen = poses[i].world_from_imu.q.conjugate() * poses[j].world_from_imu.q;
		long_turns.push_back(angle_between(seen, motion.turn(poses[i].t, poses[j].t, poses[j].gyro_bias)) * 180 / M_PI);
	}
	put("turn_error_5s_p95_deg", percentile(long_turns, 0.95));

	// On the table every movement is an error, but only while the headset lies there: the longest rest in the step.
	std::optional<Vec3> table;
	for (int step : {8, 9}) {
		std::vector<const Tracked *> all, still;
		for (size_t i = first; i < poses.size(); i++)
			if (poses[i].step == step)
				all.push_back(&poses[i]);
		if (all.size() < 60)
			continue;
		const int64_t from = all.front()->t, to = all.back()->t;
		int64_t rest_begin = from, rest_end = from, rests_since = from;
		auto rested_until = [&](int64_t t) {
			// Some time for coming to rest, and for the hand that takes it before it turns.
			const int64_t a = rests_since == from ? from : rests_since + 1'000'000'000;
			const int64_t b = t >= to ? to : t - 1'000'000'000;
			if (b - a > rest_end - rest_begin)
				rest_begin = a, rest_end = b;
		};
		motion.each(from, to, [&](double at, double dt, const Imu &s) {
			if ((s.gyro - all.back()->gyro_bias).norm() > 0.1) {
				rested_until(from + int64_t(at * 1e9));
				rests_since = from + int64_t((at + dt) * 1e9);
			}
		});
		rested_until(to);
		std::vector<Vec3> places;
		for (const Tracked *p : all)
			if (p->t >= rest_begin && p->t <= rest_end)
				still.push_back(p), places.push_back(p->world_from_imu.p);
		const std::string name = in_step(step) + "table_";
		put(name + "seconds", double(still.size()) / 30);
		if (still.size() < 60)
			continue;
		const Vec3 middle = median(places);
		std::vector<double> away;
		for (const Vec3 &p : places)
			away.push_back((p - middle).norm() * 1e3);
		put(name + "typical_mm", percentile(away, 0.5));
		put(name + "largest_mm", percentile(away, 1));
		const std::vector<Vec3> start(places.begin(), places.begin() + 30), end(places.end() - 30, places.end());
		put(name + "drift_mm", (median(end) - median(start)).norm() * 1e3);
		if (step == 8)
			table = middle;
		else if (table)
			put(name + "from_step8_mm", (middle - *table).norm() * 1e3);
	}

	// Controllers on the table have to stay where they are, whatever the head does.
	std::map<int, std::map<int, std::vector<Vec3>>> places; // By device, then by step
	std::vector<double> agree;
	if (!recording.cameras.empty())
		for (const Seen &s : recording.seen) {
			const int step = recording.step_at(s.t);
			if (step != 2 && step != 3 && step != 7)
				continue;
			int64_t start = 0, end = INT64_MAX;
			for (size_t i = 0; i < recording.steps.size(); i++)
				if (recording.steps[i].second == step) {
					start = recording.steps[i].first;
					end = i + 1 < recording.steps.size() ? recording.steps[i + 1].first : INT64_MAX;
				}
			// Time to lay them down, and of the third step only the end, looking at them again.
			if (s.t < start + (step == 7 ? 6'000'000'000 : 3'000'000'000) || (step == 3 && s.t < end - 4'000'000'000))
				continue;
			if (const auto head = pose_at(poses, s.t))
				places[s.device][step].push_back(*head * (recording.cameras[0].imu_from_camera * s.camera_from_controller.p));
		}
	for (int step : {2, 7}) {
		double worst = kNone;
		for (auto &[device, steps] : places) {
			if (steps[step].size() < 20)
				continue;
			const Vec3 middle = median(steps[step]);
			std::vector<double> away;
			for (const Vec3 &p : steps[step])
				away.push_back((p - middle).norm() * 1e3);
			worst = std::fmax(worst, percentile(away, 0.95));
		}
		put(in_step(step) + "controller_p95_mm", worst);
	}
	double again = kNone;
	for (auto &[device, steps] : places)
		if (steps[2].size() >= 20 && steps[3].size() >= 10)
			again = std::fmax(again, (median(steps[2]) - median(steps[3])).norm() * 1e3);
	put("controller_after_looking_around_mm", again);

	int keyframes = 0;
	std::array<double, kCameras> points{};
	std::vector<double> times, placed;
	for (size_t i = first; i < poses.size(); i++) {
		keyframes += poses[i].keyframe;
		for (int k = 0; k < kCameras; k++)
			points[size_t(k)] += poses[i].points[size_t(k)];
		times.push_back(poses[i].ms);
		placed.push_back(poses[i].placed);
	}
	const double count = std::max<double>(1, double(poses.size() - first));
	// Exactly the same errors of the motion sensor again: the picture corrected nothing.
	int stuck = 0, in_a_row = 0, longest = 0;
	for (size_t i = first + 1; i < poses.size(); i++) {
		const bool same = poses[i].accel_bias == poses[i - 1].accel_bias && poses[i].gyro_bias == poses[i - 1].gyro_bias;
		in_a_row = same ? in_a_row + 1 : 0;
		stuck += same;
		longest = std::max(longest, in_a_row);
	}
	put("stuck_percent", 100 * stuck / count);
	put("stuck_longest_pictures", longest);
	put("keyframes_per_min", keyframes / count * 30 * 60);
	for (int k = 0; k < kCameras; k++)
		put("points_cam" + std::to_string(k), points[size_t(k)] / count);
	put("points_placed", percentile(placed, 0.5));
	put("points_placed_least", percentile(placed, 0));
	put("ms_median", percentile(times, 0.5));
	put("ms_p95", percentile(times, 0.95));
	put("ms_max", percentile(times, 1));
	return out;
}


/*
 * The cameras' places, from what they see of the same points
 */

//! A point that the first camera and another one saw at the same time.
struct Match
{
	uint32_t id;
	int camera;
	Eigen::Vector2d first, other;
};

//! As Basalt compares it with optical_flow_epipolar_error.
inline double
epipolar_error(const Camera &a, const Camera &b, const Match &m)
{
	const Pose a_from_b = a.imu_from_camera.inverse() * b.imu_from_camera;
	const Vec3 x = a.unproject(m.first.x(), m.first.y()), y = a_from_b.q * b.unproject(m.other.x(), m.other.y());
	return std::abs(x.dot(a_from_b.p.normalized().cross(y)));
}

//! The camera moved by three turns, three shifts, the zoom and two shifts of the picture.
inline Camera
changed(const Camera &first, const Camera &c, const Eigen::Matrix<double, 9, 1> &x)
{
	Camera out = c;
	Pose from = first.imu_from_camera.inverse() * c.imu_from_camera;
	from.q = (from.q * turned(x.head<3>())).normalized();
	from.p += x.segment<3>(3);
	out.imu_from_camera = first.imu_from_camera * from;
	out.fx *= std::exp(x[6]), out.fy *= std::exp(x[6]);
	out.cx += x[7], out.cy += x[8];
	return out;
}

struct Fit
{
	Camera camera;
	Eigen::Matrix<double, 9, 1> change = Eigen::Matrix<double, 9, 1>::Zero();
	size_t matches = 0;
	//! The part of the matches that Basalt would keep, of those that the fit did not use.
	double kept_before = kNone, kept_after = kNone, median_before = kNone, median_after = kNone;
};

/*!
 * The camera's place next to the first one, its focal length and centre. The points are at unknown distances, so only
 * the direction of the distance between the cameras shows. Its length, and what the points don't show otherwise,
 * stays near the factory's value. @p limit is optical_flow_epipolar_error.
 */
inline Fit
fit_camera(const Camera &first, const Camera &factory, const std::vector<Match> &all, double limit)
{
	using Vec9 = Eigen::Matrix<double, 9, 1>;
	Fit fit;
	fit.camera = factory;
	fit.matches = all.size();
	std::vector<Match> use, check;
	for (const Match &m : all)
		(m.id % 2 ? use : check).push_back(m);
	std::mt19937 random(1);
	std::shuffle(use.begin(), use.end(), random);
	use.resize(std::min<size_t>(use.size(), 30000));
	auto quality = [&](const Camera &c, double &kept, double &middle) {
		std::vector<double> errors;
		for (const Match &m : check)
			errors.push_back(epipolar_error(first, c, m));
		kept = double(std::count_if(errors.begin(), errors.end(), [&](double e) { return e <= limit; })) /
		       double(errors.size());
		middle = percentile(errors, 0.5);
	};
	if (use.size() < 200 || check.size() < 200)
		return fit;
	quality(factory, fit.kept_before, fit.median_before);

	// Wrong matches are far off, so what they say counts little.
	constexpr double kWidth = 0.0015;
	const Vec9 sure = (Vec9() << 0.02, 0.02, 0.02, 0.005, 0.005, 0.005, 0.01, 4, 4).finished();
	const Vec9 tiny = (Vec9() << 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-3, 1e-3).finished();
	auto residual = [&](const Camera &c, const Match &m) {
		const Pose from = first.imu_from_camera.inverse() * c.imu_from_camera;
		const Vec3 normal = from.p.cross(first.unproject(m.first.x(), m.first.y()));
		return normal.normalized().dot(from.q * c.unproject(m.other.x(), m.other.y()));
	};
	auto cost = [&](const Vec9 &x) {
		const Camera c = changed(first, factory, x);
		double sum = 0;
		for (const Match &m : use) {
			const double r = residual(c, m) / kWidth;
			sum += std::log1p(r * r);
		}
		return sum + x.cwiseQuotient(sure).squaredNorm();
	};
	Vec9 x = Vec9::Zero();
	double now = cost(x), damping = 1e-3;
	for (int round = 0; round < 60; round++) {
		Eigen::Matrix<double, 9, 9> h = sure.cwiseProduct(sure).cwiseInverse().asDiagonal();
		Vec9 g = x.cwiseQuotient(sure.cwiseProduct(sure));
		const Camera c = changed(first, factory, x);
		std::array<Camera, 9> moved;
		for (int k = 0; k < 9; k++)
			moved[size_t(k)] = changed(first, factory, x + tiny[k] * Vec9::Unit(k));
		for (const Match &m : use) {
			const double r = residual(c, m) / kWidth, weight = 1 / (1 + r * r);
			Vec9 j;
			for (int k = 0; k < 9; k++)
				j[k] = (residual(moved[size_t(k)], m) / kWidth - r) / tiny[k];
			h += weight * j * j.transpose();
			g += weight * r * j;
		}
		bool better = false;
		for (int attempt = 0; attempt < 8 && !better; attempt++) {
			Eigen::Matrix<double, 9, 9> damped = h;
			damped.diagonal() *= 1 + damping;
			const Vec9 step = damped.ldlt().solve(-g);
			const double then = cost(x + step);
			if (then < now) {
				better = now - then > 1e-6 * now;
				x += step, now = then, damping /= 5;
				if (!better)
					attempt = 8;
			} else {
				damping *= 5;
			}
		}
		if (!better)
			break;
	}
	fit.change = x;
	fit.camera = changed(first, factory, x);
	quality(fit.camera, fit.kept_after, fit.median_after);
	return fit;
}

} // namespace rift_s::replay
