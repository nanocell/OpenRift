// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  How the island sounds: surf along the beach, wind, birds, fish and the turtle.
 *
 * Everything is calculated, there are no recordings. Each sound comes from its place on the island.
 */
#pragma once

#include "island_life.hpp"

#include <cmath>
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace island {

//! Calculates what both ears hear, 48000 times a second. Knows nothing of Windows.
class Soundscape
{
	struct Impl;
	std::unique_ptr<Impl> impl;

public:
	static constexpr int kRate = 48000;

	explicit Soundscape(const Surroundings &around);
	~Soundscape();
	void
	play(const Heard &heard);
	//! Writes @p frames pairs of left and right. @p head is where the user is on the island, @p volume from 0 to 1.
	void
	render(float *out, int frames, const Pose &head, float volume);
};

//! Plays it on the device that Windows uses for sound, in a thread of its own.
class Speaker
{
	const Surroundings &around;
	std::mutex mutex; //!< For what follows.
	std::vector<Heard> waiting;
	Pose head = moved({0, 1.7f, 0});
	float volume = 0;
	uint64_t updated_ms = 0;
	std::atomic<bool> leave{false};
	void (*log)(const char *);
	std::thread thread;

	void
	run();
	bool
	wanted();
	bool
	play_on_device(Soundscape &sounds);

public:
	//! @p around has to stay.
	Speaker(const Surroundings &around, void (*log)(const char *));
	~Speaker();
	//! Call this for each picture. Without it there is silence after a second.
	void
	update(const Pose &head, float volume, const std::vector<Heard> &heard);
};

/*!
 * Nothing is heard behind the "..." cover. The sounds come slowly once that is surely gone: it goes within
 * two seconds after the head has a place that can be shown and the island is there.
 */
class Entrance
{
	static constexpr double kPause = 3, kRise = 3, kLongestWait = 35; //!< The cover gives up after 30 seconds.
	double waited = 0, free = 0;

public:
	//! @p covered while the head has no place yet. Returns the part of the volume, 0 to 1.
	float
	update(bool covered, double seconds)
	{
		waited = covered ? waited + seconds : 0;
		free = covered && waited < kLongestWait ? 0 : free + seconds;
		return float(std::fmin(1.0, std::fmax(0.0, (free - kPause) / kRise)));
	}
};

} // namespace island
