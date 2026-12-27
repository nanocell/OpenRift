// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"
extern "C" {
#include "rift_s/rift_s_position_filter.h"
}
#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

static constexpr timepoint_ns MS = U_TIME_1MS_IN_NS;
static constexpr timepoint_ns IMU_STEP = 2 * MS; // 500 Hz
// Optical fixes every 16 IMU samples: 32 ms, about 30 Hz.
static const double OPTICAL_COVARIANCE[9] = {3e-3 * 3e-3, 0, 0, 0, 3e-3 * 3e-3, 0, 0, 0, 3e-3 * 3e-3};

static std::unique_ptr<rift_s_position_filter>
make_filter()
{
	auto f = std::make_unique<rift_s_position_filter>();
	rift_s_position_filter_reset(f.get());
	return f;
}

static xrt_vec3
position_at(const rift_s_position_filter &f, timepoint_ns t)
{
	xrt_vec3 p, v;
	rift_s_position_filter_predict(&f, t, 100 * MS, &p, &v);
	return p;
}

TEST_CASE("Rift S configured loss durations retain independent position and velocity gates")
{
	time_duration_ns p, v;
	rift_s_tracking_loss_durations(0, 0, &p, &v);
	CHECK(p == 0);
	rift_s_tracking_loss_durations(1, 0, &p, &v);
	CHECK(p == 250 * MS);
	CHECK(v == 250 * MS);
	rift_s_tracking_loss_durations(3, 0, &p, &v);
	CHECK(p == 500 * MS);
	CHECK(v == 500 * MS);
	rift_s_tracking_loss_durations(11, 0, &p, &v);
	CHECK(p == 2000 * MS);
	CHECK(v == 4000 * MS);
	rift_s_tracking_loss_durations(30, 21, &p, &v);
	CHECK(p == 3000 * MS);
	CHECK(v == 5000 * MS);
}

TEST_CASE("Rift S position filter smooths optical noise at rest and learns the accelerometer bias")
{
	auto f = make_filter();
	std::mt19937 rng(1);
	std::normal_distribution<float> noise(0, 3e-3f);
	const xrt_vec3 truth = {0.1f, 1.2f, -0.3f};
	const xrt_vec3 biased_accel = {0.2f, -0.3f, 0.1f}; // tilt/bias error seen as acceleration
	double sq = 0, raw_sq = 0;
	int n = 0;
	for (timepoint_ns t = MS; t < 6000 * MS; t += IMU_STEP) {
		rift_s_position_filter_imu(f.get(), t, &biased_accel);
		if ((t / IMU_STEP) % 16 == 0) {
			xrt_vec3 z = {truth.x + noise(rng), truth.y + noise(rng), truth.z + noise(rng)};
			rift_s_position_filter_fix(f.get(), t - 20 * MS, &z, OPTICAL_COVARIANCE, 0.15f);
			if (t > 3000 * MS) {
				xrt_vec3 p = position_at(*f, t);
				sq += pow(p.x - truth.x, 2) + pow(p.y - truth.y, 2) + pow(p.z - truth.z, 2);
				raw_sq += pow(z.x - truth.x, 2) + pow(z.y - truth.y, 2) + pow(z.z - truth.z, 2);
				n++;
			}
		}
	}
	double rms = sqrt(sq / n), raw_rms = sqrt(raw_sq / n);
	INFO("rms=" << rms << " raw_rms=" << raw_rms);
	CHECK(rms < 0.75 * raw_rms);
	CHECK(rms < 4.5e-3);
	CHECK(f->state.x[0][2] == Catch::Approx(biased_accel.x).margin(0.05));
	CHECK(f->state.x[1][2] == Catch::Approx(biased_accel.y).margin(0.05));
	CHECK(f->resets == 1);
	CHECK(f->gated == 0);
}

TEST_CASE("Rift S position filter follows motion between delayed optical fixes")
{
	auto f = make_filter();
	const double w = 2 * M_PI * 1.5, amplitude = 0.2; // a brisk 1.5 Hz hand swing
	auto truth = [&](timepoint_ns t) { return amplitude * sin(w * (double)t / U_TIME_1S_IN_NS); };
	auto accel = [&](timepoint_ns t) { return -amplitude * w * w * sin(w * (double)t / U_TIME_1S_IN_NS); };
	const timepoint_ns latency = 40 * MS;
	double filter_sq = 0, held_sq = 0;
	int n = 0;
	double held = 0;
	for (timepoint_ns t = MS; t < 4000 * MS; t += IMU_STEP) {
		xrt_vec3 a = {(float)accel(t), 0, 0};
		rift_s_position_filter_imu(f.get(), t, &a);
		// A fix captured at t - latency is delivered now.
		if ((t / IMU_STEP) % 16 == 0 && t > latency) {
			xrt_vec3 z = {(float)truth(t - latency), 0, 0};
			rift_s_position_filter_fix(f.get(), t - latency, &z, OPTICAL_COVARIANCE, 0.15f);
			held = z.x;
		}
		if (t > 1000 * MS) {
			// The compositor asks for 20 ms in the future.
			timepoint_ns query = t + 20 * MS;
			filter_sq += pow(position_at(*f, query).x - truth(query), 2);
			held_sq += pow(held - truth(query), 2);
			n++;
		}
	}
	double filter_rms = sqrt(filter_sq / n), held_rms = sqrt(held_sq / n);
	INFO("filter_rms=" << filter_rms << " held_rms=" << held_rms);
	CHECK(filter_rms < 0.005);
	CHECK(filter_rms < 0.05 * held_rms);
	CHECK(f->gated == 0);
}

TEST_CASE("Rift S position filter knows where a swinging hand was when a camera exposed")
{
	auto f = make_filter();
	xrt_vec3 p;
	CHECK_FALSE(rift_s_position_filter_at(f.get(), MS, &p));
	// Up to 7.5 m/s, as in a hard cut. The cameras miss the hand for 200 ms out of every 400 ms.
	const double w = 2 * M_PI * 2.4, amplitude = 0.5;
	auto truth = [&](timepoint_ns t) { return -amplitude * cos(w * (double)t / U_TIME_1S_IN_NS); };
	auto accel = [&](timepoint_ns t) { return amplitude * w * w * cos(w * (double)t / U_TIME_1S_IN_NS); };
	const timepoint_ns latency = 24 * MS;
	double worst = 0, worst_held = 0, held = 0;
	for (timepoint_ns t = MS; t < 4000 * MS; t += IMU_STEP) {
		xrt_vec3 a = {(float)accel(t), 0, 0};
		rift_s_position_filter_imu(f.get(), t, &a);
		if ((t / IMU_STEP) % 16 != 0 || t <= latency)
			continue;
		const timepoint_ns capture = t - latency;
		if (t > 1000 * MS) {
			REQUIRE(rift_s_position_filter_at(f.get(), capture, &p));
			worst = std::max(worst, std::fabs(p.x - truth(capture)));
			worst_held = std::max(worst_held, std::fabs(held - truth(capture)));
		}
		if (t < 1000 * MS || (t / MS) % 400 < 200) {
			xrt_vec3 z = {(float)truth(capture), 0, 0};
			REQUIRE(rift_s_position_filter_fix(f.get(), capture, &z, OPTICAL_COVARIANCE, 0.15f) <=
			        RIFT_S_POSITION_FIX_UPDATED);
			held = z.x;
			// Right at the fix, it is in the answer already.
			REQUIRE(rift_s_position_filter_at(f.get(), capture, &p));
			CHECK(p.x == Catch::Approx(z.x).margin(0.02));
		}
	}
	INFO("worst=" << worst << " worst_held=" << worst_held);
	CHECK(worst < 0.05);
	CHECK(worst_held > 0.5);
	// Neither older than the retained inputs, nor long after the last one.
	CHECK_FALSE(rift_s_position_filter_at(f.get(), 100 * MS, &p));
	CHECK(rift_s_position_filter_at(f.get(), 4010 * MS, &p));
	CHECK_FALSE(rift_s_position_filter_at(f.get(), 4100 * MS, &p));
	rift_s_position_filter_suspend(f.get());
	CHECK_FALSE(rift_s_position_filter_at(f.get(), 3990 * MS, &p));
}

TEST_CASE("Rift S position propagation preserves measured motion outside the camera view")
{
	auto f = make_filter();
	const xrt_vec3 here = {0.3f, 1.0f, -0.4f};
	REQUIRE(rift_s_position_filter_fix(f.get(), MS, &here, OPTICAL_COVARIANCE, 0.15f) == RIFT_S_POSITION_FIX_RESET);
	// A hand accelerated at 1 m/s^2 for a second travels 0.5 m. Optical loss does not
	// introduce an arbitrary displacement clamp, velocity damping, or reset maturity.
	const xrt_vec3 accel = {1, 0, 0};
	for (timepoint_ns t = MS + IMU_STEP; t <= 1001 * MS; t += IMU_STEP)
		rift_s_position_filter_imu(f.get(), t, &accel);
	xrt_vec3 p, v;
	rift_s_position_filter_predict(f.get(), 1001 * MS, 100 * MS, &p, &v);
	CHECK(p.x == Catch::Approx(here.x + 0.5).margin(1e-6));
	CHECK(v.x == Catch::Approx(1).margin(1e-6));
	CHECK(f->track_updates == 1);
	CHECK_FALSE(f->suspended);
	// A clock discontinuity is separate: suspend propagation until a new accepted track.
	rift_s_position_filter_suspend(f.get());
	rift_s_position_filter_imu(f.get(), 1003 * MS, &accel);
	CHECK(position_at(*f, 1003 * MS).x == Catch::Approx(p.x).margin(1e-6));
	CHECK(f->state.x[0][1] == 0);
}

TEST_CASE("Rift S position filter resets on a confirmed large innovation and rejects fixes older than its history")
{
	auto f = make_filter();
	const xrt_vec3 zero = {0, 0, 0};
	const xrt_vec3 here = {0, 1, 0};
	timepoint_ns t = MS;
	for (; t < 500 * MS; t += IMU_STEP) {
		rift_s_position_filter_imu(f.get(), t, &zero);
		if ((t / IMU_STEP) % 16 == 0) {
			rift_s_position_filter_fix(f.get(), t, &here, OPTICAL_COVARIANCE, 0.15f);
		}
	}
	const xrt_vec3 far = {0.5f, 1, 0};
	CHECK(rift_s_position_filter_fix(f.get(), t - 74 * MS, &far, OPTICAL_COVARIANCE, 0.15f) ==
	      RIFT_S_POSITION_FIX_PENDING);
	CHECK(position_at(*f, t).x == Catch::Approx(0.0f).margin(1e-3));
	CHECK(rift_s_position_filter_fix(f.get(), t - 42 * MS, &far, OPTICAL_COVARIANCE, 0.15f) ==
	      RIFT_S_POSITION_FIX_PENDING);
	CHECK(rift_s_position_filter_fix(f.get(), t - 10 * MS, &far, OPTICAL_COVARIANCE, 0.15f) ==
	      RIFT_S_POSITION_FIX_RESET);
	CHECK(f->gated == 3);
	CHECK(f->rejected == 2);
	CHECK(position_at(*f, t).x == Catch::Approx(0.5f).margin(1e-3));

	for (timepoint_ns end = t + 2000 * MS; t < end; t += IMU_STEP) {
		rift_s_position_filter_imu(f.get(), t, &zero);
	}
	CHECK(rift_s_position_filter_fix(f.get(), t - 1500 * MS, &far, OPTICAL_COVARIANCE, 0.15f) ==
	      RIFT_S_POSITION_FIX_STALE);
	CHECK(f->stale == 1);
}

TEST_CASE("Rift S position filter stays close to optical under a time-varying acceleration error")
{
	// Tilt error during rotation and accelerometer scale error show up as a slowly varying
	// world acceleration error; the filter must not lag or overshoot the optical fixes.
	auto f = make_filter();
	std::mt19937 rng(2);
	std::normal_distribution<float> optical_noise(0, 3e-3f), accel_noise(0, 0.05f);
	const double w = 2 * M_PI * 1.0, amplitude = 0.25;
	auto truth = [&](timepoint_ns t) { return amplitude * sin(w * (double)t / U_TIME_1S_IN_NS); };
	auto accel = [&](timepoint_ns t) { return -amplitude * w * w * sin(w * (double)t / U_TIME_1S_IN_NS); };
	auto error = [&](timepoint_ns t) { return 0.5 * sin(2 * M_PI * 0.7 * (double)t / U_TIME_1S_IN_NS + 1); };
	const timepoint_ns latency = 40 * MS;
	double sq = 0;
	int n = 0;
	for (timepoint_ns t = MS; t < 6000 * MS; t += IMU_STEP) {
		xrt_vec3 a = {(float)(accel(t) + error(t)) + accel_noise(rng), 0, 0};
		rift_s_position_filter_imu(f.get(), t, &a);
		if ((t / IMU_STEP) % 16 == 0 && t > latency) {
			xrt_vec3 z = {(float)truth(t - latency) + optical_noise(rng), 0, 0};
			rift_s_position_filter_fix(f.get(), t - latency, &z, OPTICAL_COVARIANCE, 0.15f);
		}
		if (t > 1000 * MS) {
			timepoint_ns query = t + 20 * MS;
			sq += pow(position_at(*f, query).x - truth(query), 2);
			n++;
		}
	}
	double rms = sqrt(sq / n);
	INFO("rms=" << rms);
	CHECK(rms < 0.006);
	CHECK(f->gated == 0);
}

// r13 worn log, left hand behind the back: after a long track was held, single wrong fits ~1 m
// away re-initialized the filter, and coasting on their velocity drifted it further.
TEST_CASE("Rift S suspended filter ignores isolated wrong fits and needs a consistent reacquire")
{
	auto f = make_filter();
	const xrt_vec3 zero = {0, 0, 0};
	const xrt_vec3 here = {0.15f, 0.0f, 0.2f};
	timepoint_ns t = MS;
	for (; t < 2000 * MS; t += IMU_STEP) {
		rift_s_position_filter_imu(f.get(), t, &zero);
		if ((t / IMU_STEP) % 16 == 0) {
			rift_s_position_filter_fix(f.get(), t - 20 * MS, &here, OPTICAL_COVARIANCE, 0.15f);
		}
	}
	rift_s_position_filter_suspend(f.get());
	// Scattered single fits, each one frame apart, never two in agreement.
	const xrt_vec3 wrong[] = {{-0.99f, 0.29f, 0.40f},
	                          {-1.02f, -0.18f, 0.71f},
	                          {-0.63f, 0.17f, 0.07f},
	                          {-0.57f, 0.28f, 0.40f},
	                          {-1.06f, -0.24f, 0.81f}};
	for (const auto &w : wrong) {
		t += 33 * MS;
		rift_s_position_filter_imu(f.get(), t, &zero);
		CHECK(rift_s_position_filter_fix(f.get(), t - 20 * MS, &w, OPTICAL_COVARIANCE, 0.15f) ==
		      RIFT_S_POSITION_FIX_PENDING);
		xrt_vec3 p = position_at(*f, t);
		CHECK(p.x == Catch::Approx(here.x).margin(1e-3));
		CHECK(p.z == Catch::Approx(here.z).margin(1e-3));
	}
	CHECK(f->suspended);
	// The hand comes back: three consistent fixes take over.
	const xrt_vec3 back = {0.25f, 0.05f, 0.1f};
	enum rift_s_position_fix_result r = RIFT_S_POSITION_FIX_PENDING;
	for (int i = 0; i < RIFT_S_POSITION_FILTER_CONFIRM_FIXES; i++) {
		t += 33 * MS;
		rift_s_position_filter_imu(f.get(), t, &zero);
		xrt_vec3 z = {back.x + 0.01f * i, back.y, back.z};
		r = rift_s_position_filter_fix(f.get(), t - 20 * MS, &z, OPTICAL_COVARIANCE, 0.15f);
	}
	CHECK(r == RIFT_S_POSITION_FIX_RESET);
	CHECK(position_at(*f, t).x == Catch::Approx(back.x + 0.02f).margin(0.01));
}

TEST_CASE("Rift S position filter takes over a hand that comes back in the middle of a swing")
{
	auto f = make_filter();
	const double w = 2 * M_PI * 2.4, amplitude = 0.5;
	auto truth = [&](timepoint_ns t) { return -amplitude * cos(w * (double)t / U_TIME_1S_IN_NS); };
	auto accel = [&](timepoint_ns t) { return amplitude * w * w * cos(w * (double)t / U_TIME_1S_IN_NS); };
	timepoint_ns t = MS;
	auto run = [&](timepoint_ns until, bool visible, float sideways) {
		int pending = 0;
		for (; t < until; t += IMU_STEP) {
			// A tilt error moves the estimate sideways while nobody corrects it.
			xrt_vec3 a = {(float)accel(t), sideways, 0};
			rift_s_position_filter_imu(f.get(), t, &a);
			if (!visible || (t / IMU_STEP) % 16 != 0)
				continue;
			xrt_vec3 z = {(float)truth(t), 0, 0};
			pending += rift_s_position_filter_fix(f.get(), t, &z, OPTICAL_COVARIANCE, 0.15f) ==
			           RIFT_S_POSITION_FIX_PENDING;
		}
		return pending;
	};
	CHECK(run(2000 * MS, true, 0) == 0);
	run(2800 * MS, false, 1.5f);
	REQUIRE(std::fabs(position_at(*f, t).y) > 0.4f);
	// More than 15 cm between two fixes: only their common motion with the estimate confirms them.
	const int pending = run(3300 * MS, true, 0);
	CHECK(pending == RIFT_S_POSITION_FILTER_CONFIRM_FIXES - 1);
	CHECK(f->resets == 2);
	CHECK(std::fabs(position_at(*f, t).x - truth(t)) < 0.03);
	CHECK(std::fabs(position_at(*f, t).y) < 0.03f);
}

TEST_CASE("The same picture searched twice neither counts twice nor starts the confirmation over")
{
	auto f = make_filter();
	const xrt_vec3 zero = {0, 0, 0}, here = {0, 1, 0}, far = {0.5f, 1, 0};
	timepoint_ns t = MS;
	for (; t < 500 * MS; t += IMU_STEP) {
		rift_s_position_filter_imu(f.get(), t, &zero);
		if ((t / IMU_STEP) % 16 == 0)
			rift_s_position_filter_fix(f.get(), t, &here, OPTICAL_COVARIANCE, 0.15f);
	}
	for (int picture = 1; picture <= RIFT_S_POSITION_FILTER_CONFIRM_FIXES; picture++) {
		t += 33 * MS;
		rift_s_position_filter_imu(f.get(), t, &zero);
		const bool last = picture == RIFT_S_POSITION_FILTER_CONFIRM_FIXES;
		CHECK(rift_s_position_filter_fix(f.get(), t, &far, OPTICAL_COVARIANCE, 0.15f) ==
		      (last ? RIFT_S_POSITION_FIX_RESET : RIFT_S_POSITION_FIX_PENDING));
		if (!last)
			CHECK(rift_s_position_filter_fix(f.get(), t, &far, OPTICAL_COVARIANCE, 0.15f) ==
			      RIFT_S_POSITION_FIX_PENDING);
	}
	CHECK(position_at(*f, t).x == Catch::Approx(0.5f).margin(1e-3));
}

TEST_CASE("Rift S position filter does not give a resting hand the velocity of a drifted estimate")
{
	auto f = make_filter();
	timepoint_ns t = MS;
	auto run = [&](timepoint_ns until, bool visible, float x, float drift) {
		for (; t < until; t += IMU_STEP) {
			xrt_vec3 a = {drift, 0, 0};
			rift_s_position_filter_imu(f.get(), t, &a);
			if (!visible || (t / IMU_STEP) % 16 != 0)
				continue;
			xrt_vec3 z = {x, 0, 0};
			rift_s_position_filter_fix(f.get(), t, &z, OPTICAL_COVARIANCE, 0.15f);
			if (f->resets == 2)
				return;
		}
	};
	run(1000 * MS, true, 0, 0);
	run(1500 * MS, false, 0, 2);
	REQUIRE(f->state.x[0][1] > 0.8);
	// Between two fixes the estimate moves 3 cm, so the resting hand agrees with it as well.
	run(2500 * MS, true, 2, 0);
	REQUIRE(f->resets == 2);
	CHECK(std::fabs(f->state.x[0][1]) < 0.05);
}

TEST_CASE("Replacement fixes confirm throughout the Constellation capture cadence")
{
	for (const time_duration_ns gap : {240 * MS, 280 * MS, 300 * MS, 301 * MS}) {
		CAPTURE(gap);
		auto f = make_filter();
		const xrt_vec3 here = {0, 1, -0.5f}, replacement = {0.5f, 1, -0.5f}, zero = {};
		timepoint_ns t = 1000 * MS;
		REQUIRE(rift_s_position_filter_fix(f.get(), t, &here, OPTICAL_COVARIANCE, 0.15f) ==
		        RIFT_S_POSITION_FIX_RESET);
		for (unsigned i = 0; i < RIFT_S_POSITION_FILTER_CONFIRM_FIXES; ++i) {
			t += gap;
			rift_s_position_filter_imu(f.get(), t, &zero);
			const auto result = rift_s_position_filter_fix(f.get(), t, &replacement, OPTICAL_COVARIANCE, 0.15f);
			CHECK(result == (i + 1 == RIFT_S_POSITION_FILTER_CONFIRM_FIXES &&
			                 gap <= T_CONSTELLATION_TRACK_MAX_GAP_NS
			                     ? RIFT_S_POSITION_FIX_RESET : RIFT_S_POSITION_FIX_PENDING));
		}
	}
}

// Aiming next to the headset hides the ring for a second or two. The estimate drifts meanwhile, and
// the sparse fixes that follow show where the hand really is.
TEST_CASE("Rift S position filter takes a fix its coasting drift explains and still holds an implausible one")
{
	const xrt_vec3 zero = {}, drift = {0.25f, 0, 0}, here = {-0.35f, 1.59f, 0.12f};
	auto coast = [&](unsigned fixes, timepoint_ns gap, timepoint_ns &t) {
		auto f = make_filter();
		t = MS;
		for (unsigned i = 0; i < fixes; ++i) {
			for (int k = 0; k < 16; ++k, t += IMU_STEP)
				rift_s_position_filter_imu(f.get(), t, &zero);
			rift_s_position_filter_fix(f.get(), t - IMU_STEP, &here, OPTICAL_COVARIANCE, 0.15f);
		}
		for (timepoint_ns end = t + gap; t < end; t += IMU_STEP) {
			f->gyro = {(t / IMU_STEP) % 2 ? 0.05f : -0.05f, 0, 0}; // in a hand
			rift_s_position_filter_imu(f.get(), t, &drift);
		}
		return f;
	};
	timepoint_ns t;
	auto f = coast(60, 1700 * MS, t);
	REQUIRE(std::abs(position_at(*f, t).x - here.x) > 0.15f);
	CHECK(rift_s_position_filter_fix(f.get(), t - IMU_STEP, &here, OPTICAL_COVARIANCE, 0.15f) ==
	      RIFT_S_POSITION_FIX_UPDATED);
	CHECK(position_at(*f, t).x == Catch::Approx(here.x).margin(0.01));
	CHECK(f->track_updates == 61);
	// A fit across the room is no drift.
	f = coast(60, 1700 * MS, t);
	const xrt_vec3 wrong = {here.x + 2.5f, here.y, here.z};
	CHECK(rift_s_position_filter_fix(f.get(), t - IMU_STEP, &wrong, OPTICAL_COVARIANCE, 0.15f) ==
	      RIFT_S_POSITION_FIX_PENDING);
	// Without a gap, or on a track that never settled, disagreement needs confirmation.
	const xrt_vec3 beside = {here.x + 0.2f, here.y, here.z};
	f = coast(60, 100 * MS, t);
	CHECK(rift_s_position_filter_fix(f.get(), t - IMU_STEP, &beside, OPTICAL_COVARIANCE, 0.15f) ==
	      RIFT_S_POSITION_FIX_PENDING);
	f = coast(2, 600 * MS, t);
	CHECK(rift_s_position_filter_fix(f.get(), t - IMU_STEP, &beside, OPTICAL_COVARIANCE, 0.15f) ==
	      RIFT_S_POSITION_FIX_PENDING);
}

// Positions of a controller on a table, as the cameras find them: mostly wrong along the line of sight, and the error
// lasts for some fixes.
struct rest_result
{
	double step_median, off_worst;
};

static rest_result
run_at_rest(rift_s_position_filter &f, float accel_noise, float gyro_noise)
{
	std::mt19937 rng(7);
	std::normal_distribution<float> n(0, 1);
	double along = 0, across = 0;
	std::vector<double> steps;
	std::vector<xrt_vec3> shown;
	double worst = 0;
	const double s = std::sqrt(0.5), far = 3e-3 * 3e-3, side = 0.7e-3 * 0.7e-3;
	const double covariance[9] = {(far + side) / 2, (far - side) / 2, 0, (far - side) / 2, (far + side) / 2, 0, 0, 0, side};
	for (timepoint_ns t = MS; t < 8000 * MS; t += IMU_STEP) {
		f.gyro = {gyro_noise * n(rng), gyro_noise * n(rng), gyro_noise * n(rng)};
		const xrt_vec3 a = {accel_noise * n(rng), accel_noise * n(rng), accel_noise * n(rng)};
		rift_s_position_filter_imu(&f, t, &a);
		if ((t / IMU_STEP) % 16 != 0 || t < 60 * MS) {
			continue;
		}
		along = 0.8 * along + 0.6 * 3e-3 * n(rng);
		across = 0.8 * across + 0.6 * 0.7e-3 * n(rng);
		const xrt_vec3 z = {(float)(s * along + s * across), (float)(1 + s * along - s * across), 0};
		rift_s_position_filter_fix(&f, t - 40 * MS, &z, covariance, 0.15f);
		if (t < 2000 * MS) {
			continue;
		}
		const xrt_vec3 p = position_at(f, t + 20 * MS);
		if (!shown.empty()) {
			steps.push_back(std::hypot(p.x - shown.back().x, p.y - shown.back().y, p.z - shown.back().z));
		}
		worst = std::max(worst, (double)std::hypot(p.x, p.y - 1, p.z));
		shown.push_back(p);
	}
	std::nth_element(steps.begin(), steps.begin() + steps.size() / 2, steps.end());
	return {steps[steps.size() / 2], worst};
}

TEST_CASE("Rift S position filter holds a controller that lies still, and calms one held in a quiet hand")
{
	auto table = make_filter();
	const rest_result lying = run_at_rest(*table, 0.04f, 0.002f);
	INFO("lying step=" << lying.step_median << " worst=" << lying.off_worst);
	CHECK(table->sensors.still);
	CHECK(table->still_updates > 150);
	CHECK(lying.step_median < 0.1e-3);
	CHECK(lying.off_worst < 5e-3);

	// The hand trembles too much to count as still.
	auto held = make_filter();
	const rest_result hand = run_at_rest(*held, 0.15f, 0.04f);
	INFO("held step=" << hand.step_median << " worst=" << hand.off_worst);
	CHECK_FALSE(held->sensors.still);
	CHECK(held->still_updates == 0);
	CHECK(hand.step_median < 0.6e-3);
	CHECK(hand.off_worst < 9e-3);
	CHECK(held->strains == 0);
}

TEST_CASE("Rift S position filter lets a still controller go when it is picked up or the fixes insist")
{
	auto f = make_filter();
	run_at_rest(*f, 0.04f, 0.002f);
	REQUIRE(f->sensors.still);
	timepoint_ns t = f->state.t;
	const xrt_vec3 start = position_at(*f, t);

	SECTION("picked up")
	{
		// 20 cm to the side within 0.5 s, as a smooth push.
		const double T = 0.5, d = 0.2;
		f->gyro = {0.5f, 0, 0};
		double worst = 0;
		for (timepoint_ns t0 = t; t < t0 + 1000 * MS;) {
			t += IMU_STEP;
			auto at = [&](double u) { u = std::min(std::max(u / T, 0.0), 1.0); return d * (u - std::sin(2 * M_PI * u) / (2 * M_PI)); };
			const double u = (double)(t - t0) / U_TIME_1S_IN_NS;
			const xrt_vec3 a = {(float)(u < T ? d / T * 2 * M_PI / T * std::sin(2 * M_PI * u / T) : 0), 0, 0};
			rift_s_position_filter_imu(f.get(), t, &a);
			if ((t / IMU_STEP) % 16 == 0 && u > 0.05) {
				const xrt_vec3 z = {(float)(start.x + at(u - 0.04)), start.y, start.z};
				REQUIRE(rift_s_position_filter_fix(f.get(), t - 40 * MS, &z, OPTICAL_COVARIANCE, 0.15f) ==
				        RIFT_S_POSITION_FIX_UPDATED);
			}
			worst = std::max(worst, std::fabs(position_at(*f, t).x - start.x - at(u)));
		}
		INFO("worst=" << worst);
		CHECK(worst < 0.01);
	}
	SECTION("the room moved under it")
	{
		// Head tracking found its place again and all fixes are 4 cm further. The sensors know nothing of that.
		f->gyro = {};
		const xrt_vec3 none = {0, 0, 0};
		timepoint_ns arrived = 0, t0 = t;
		while (t < t0 + 1500 * MS) {
			t += IMU_STEP;
			rift_s_position_filter_imu(f.get(), t, &none);
			if ((t / IMU_STEP) % 16 == 0) {
				const xrt_vec3 z = {start.x + 0.04f, start.y, start.z};
				rift_s_position_filter_fix(f.get(), t, &z, OPTICAL_COVARIANCE, 0.15f);
			}
			if (std::fabs(position_at(*f, t).x - (start.x + 0.04)) > 0.01) {
				arrived = t;
			}
		}
		INFO("arrived after ms=" << (arrived - t0) / MS);
		CHECK(arrived - t0 < 500 * MS);
		CHECK(f->strains >= 1);
		CHECK(position_at(*f, t).x == Catch::Approx(start.x + 0.04f).margin(5e-3));
	}
}

TEST_CASE("Rift S position filter trusts a fix across the line of sight more than along it")
{
	auto f = make_filter();
	const double far = 0.02 * 0.02, side = 1e-3 * 1e-3;
	// Seen along the diagonal of x and y.
	const double covariance[9] = {(far + side) / 2, (far - side) / 2, 0, (far - side) / 2, (far + side) / 2, 0, 0, 0, side};
	const xrt_vec3 zero = {0, 0, 0}, none = {0, 0, 0};
	timepoint_ns t = MS;
	for (; t < 330 * MS; t += IMU_STEP) {
		f->gyro = {(t / IMU_STEP) % 2 ? 0.2f : -0.2f, 0, 0};
		rift_s_position_filter_imu(f.get(), t, &none);
		if ((t / IMU_STEP) % 16 == 0) {
			rift_s_position_filter_fix(f.get(), t, &zero, covariance, 0.15f);
		}
	}
	const double s = std::sqrt(0.5);
	auto g = std::make_unique<rift_s_position_filter>(*f);
	const xrt_vec3 along = {(float)(0.01 * s), (float)(0.01 * s), 0}, across = {(float)(0.01 * s), (float)(-0.01 * s), 0};
	rift_s_position_filter_fix(f.get(), t, &along, covariance, 0.15f);
	rift_s_position_filter_fix(g.get(), t, &across, covariance, 0.15f);
	const double moved_along = std::hypot(f->state.x[0][0], f->state.x[1][0]);
	const double moved_across = std::hypot(g->state.x[0][0], g->state.x[1][0]);
	INFO("along=" << moved_along << " across=" << moved_across);
	CHECK(moved_across > 1.5 * moved_along);
}

TEST_CASE("Rift S position filter continues in a corrected room as if it had started there")
{
	const double yaw = 2.1;
	const xrt_pose by = {{0, (float)std::sin(yaw / 2), 0, (float)std::cos(yaw / 2)}, {0.6f, -0.2f, 0.4f}};
	const double c = std::cos(yaw), s = std::sin(yaw);
	auto turned = [&](const xrt_vec3 &v) {
		return xrt_vec3{(float)(c * v.x + s * v.z), v.y, (float)(-s * v.x + c * v.z)};
	};
	auto placed = [&](const xrt_vec3 &v) {
		const xrt_vec3 t = turned(v);
		return xrt_vec3{t.x + by.position.x, t.y + by.position.y, t.z + by.position.z};
	};
	// Better across than along the first axis, and turned with the room.
	const double r[3][3] = {{c, 0, s}, {0, 1, 0}, {-s, 0, c}};
	const double before[9] = {25e-6, 0, 0, 0, 1e-6, 0, 0, 0, 4e-6};
	double after[9] = {};
	for (int i = 0; i < 9; i++) {
		for (int k = 0; k < 3; k++) {
			after[i] += r[i / 3][k] * before[4 * k] * r[i % 3][k];
		}
	}
	auto moved = make_filter(), there = make_filter();
	std::mt19937 rng(3);
	std::normal_distribution<float> n;
	const timepoint_ns change = 1500 * MS + 1;
	for (timepoint_ns t = MS; t < 3000 * MS; t += IMU_STEP) {
		if (t > change && t - IMU_STEP <= change) {
			rift_s_position_filter_move_world(moved.get(), &by);
		}
		const double w = 6, at = t / 1e9;
		const xrt_vec3 a = {(float)(-0.2 * w * w * std::sin(w * at)), 0.3f * n(rng), 0.2f * n(rng)};
		moved->gyro = there->gyro = {0.5f * n(rng), 0.5f * n(rng), 0};
		const xrt_vec3 b = turned(a);
		rift_s_position_filter_imu(moved.get(), t, t > change ? &b : &a);
		rift_s_position_filter_imu(there.get(), t, &b);
		if ((t / IMU_STEP) % 16 != 0 || t < 60 * MS) {
			continue;
		}
		// Captured before the change, some of them, and found in the new room.
		const timepoint_ns capture = t - 40 * MS;
		const xrt_vec3 p = {(float)(0.2 * std::sin(w * capture / 1e9)) + 5e-3f * n(rng), 1 + 1e-3f * n(rng), 0};
		const xrt_vec3 q = placed(p);
		if (t > change) {
			CHECK(rift_s_position_filter_fix(moved.get(), capture, &q, after, 0.15f) == RIFT_S_POSITION_FIX_UPDATED);
		} else {
			rift_s_position_filter_fix(moved.get(), capture, &p, before, 0.15f);
		}
		rift_s_position_filter_fix(there.get(), capture, &q, after, 0.15f);
		const xrt_vec3 shown = position_at(*moved, t), expected = t > change ? position_at(*there, t) : xrt_vec3{};
		if (t > change) {
			CHECK(shown.x == Catch::Approx(expected.x).margin(1e-4));
			CHECK(shown.y == Catch::Approx(expected.y).margin(1e-4));
			CHECK(shown.z == Catch::Approx(expected.z).margin(1e-4));
		}
	}
	CHECK(moved->resets == there->resets);
	CHECK(moved->rejected == 0);
}
