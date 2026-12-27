// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"

#include "math/m_clock_tracking.h"
#include "rift_s/rift_s_clock.h"

#include <algorithm>
#include <cmath>
#include <random>

static constexpr timepoint_ns MS = U_TIME_1MS_IN_NS;
static constexpr timepoint_ns S = 1000 * MS;
static constexpr timepoint_ns OFFSET = 7 * S;
static constexpr timepoint_ns REPORT = 4 * MS;

struct Spread
{
	double low = 1e9, high = -1e9; //!< Milliseconds
	void
	add(double ms)
	{
		low = std::min(low, ms);
		high = std::max(high, ms);
	}
	double
	size() const
	{
		return high - low;
	}
};

//! Reports read by a thread that looks twice a millisecond, and now and then not for up to 20 ms.
template <typename F>
static void
reports(double seconds, double ppm, F &&got)
{
	std::mt19937 random(5);
	std::uniform_real_distribution<double> uniform(0, 1);
	timepoint_ns busy_until = 0;
	for (timepoint_ns device = REPORT; device < seconds * S; device += REPORT) {
		timepoint_ns local = OFFSET + device + (timepoint_ns)(device * ppm * 1e-6);
		if (uniform(random) < 0.01) {
			busy_until = local + (timepoint_ns)(uniform(random) * 20 * MS);
		}
		timepoint_ns arrival = std::max(local + (timepoint_ns)((0.2 + 0.6 * uniform(random)) * MS), busy_until);
		got(device, local, arrival);
	}
}

TEST_CASE("Late reports don't move the headset's clock")
{
	for (double ppm : {0.0, 60.0, -60.0}) {
		rift_s_clock clock{};
		time_duration_ns average = 0;
		Spread steady, before;
		reports(60, ppm, [&](timepoint_ns device, timepoint_ns local, timepoint_ns arrival) {
			time_duration_ns jump = rift_s_clock_push(&clock, device, arrival);
			CHECK(jump == 0);
			m_clock_offset_a2b(250, device, arrival, &average);
			if (device > 6 * S) {
				steady.add((double)(device + clock.offset_ns - local) / MS);
				before.add((double)(device + average - local) / MS);
			}
		});
		CAPTURE(ppm, steady.low, steady.high, before.low, before.high);
		CHECK(steady.size() < 0.35);
		CHECK(steady.low > -0.1);
		CHECK(steady.high < 0.7);
		// The running average that was used before: this is what the head tracking had to live with.
		CHECK(before.size() > 2);
	}
}

TEST_CASE("The time between samples stays the headset's own")
{
	rift_s_clock clock{};
	time_duration_ns last = 0;
	double worst = 0;
	reports(30, 40, [&](timepoint_ns device, timepoint_ns, timepoint_ns arrival) {
		rift_s_clock_push(&clock, device, arrival);
		if (device > 5 * S) {
			worst = std::max(worst, std::abs((double)(clock.offset_ns - last)) / MS);
		}
		last = clock.offset_ns;
	});
	// Of 4 ms, 150 ppm, over the 20 ms that a pause can take.
	CHECK(worst < 0.0045);
}

TEST_CASE("Old reports at the start are forgotten")
{
	rift_s_clock clock{};
	// Read in one go: made over the last 300 ms.
	for (int i = 0; i < 75; i++) {
		rift_s_clock_push(&clock, 10 * S + i * REPORT, OFFSET + 10 * S + 75 * REPORT + i * 1000);
	}
	for (int i = 75; i < 750; i++) {
		rift_s_clock_push(&clock, 10 * S + i * REPORT, OFFSET + 10 * S + i * REPORT + MS / 2);
	}
	CHECK(std::abs(clock.offset_ns - OFFSET - MS / 2) < MS / 20);
}

TEST_CASE("A headset clock that starts again is followed")
{
	rift_s_clock clock{};
	for (int i = 1; i < 2000; i++) {
		rift_s_clock_push(&clock, i * REPORT, OFFSET + i * REPORT);
	}
	timepoint_ns now = OFFSET + 2000 * REPORT;
	// Its time went back by eight seconds, so every offset is that much larger.
	bool jumped = false;
	for (int i = 1; i < 2000; i++) {
		jumped |= rift_s_clock_push(&clock, i * REPORT, now + i * REPORT) != 0;
	}
	CHECK(jumped);
	CHECK(std::abs(clock.offset_ns - now) < MS / 10);
}
