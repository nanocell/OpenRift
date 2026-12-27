// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Finds the pictures of the moving island that came late, and says what took the time.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <string>

namespace island {

//! What the island does for a picture, one after the other.
enum class Step
{
	Wait,     //!< For SteamVR, which gives the start of a picture.
	Read,     //!< Events, poses, buttons and controllers.
	Move,     //!< Everything that lives.
	Draw,     //!< Telling the graphics card what to draw.
	HandOver, //!< To SteamVR.
	Count
};

//! What SteamVR says about a picture. Times are in milliseconds.
struct Shown
{
	uint32_t times = 1;   //!< How often the headset showed it. More than once is a jerk.
	uint32_t dropped = 0; //!< How often the one before was shown again.
	bool late_processor = false, late_graphics = false;
	float graphics = 0;     //!< SteamVR's own work on the graphics card.
	float all_graphics = 0; //!< From the start of the picture until the graphics card was done with everything.
	float ready = 0;        //!< When the island had handed it over, after the start of the picture.
};

struct Picture
{
	uint64_t number = 0;
	std::array<float, size_t(Step::Count)> steps{}; //!< Milliseconds.
	float graphics = -1;                            //!< Milliseconds on the graphics card, negative if not known.
	float turning = 0;                              //!< Degrees a second.
	bool old_head = false;                          //!< SteamVR gave no place for the head, so it stayed where it was.
	bool known = false;                             //!< SteamVR has told about it.
	Shown shown;

	float
	step(Step s) const
	{
		return steps[size_t(s)];
	}
	//! The island's own time on the processor.
	float
	own() const
	{
		return step(Step::Read) + step(Step::Move) + step(Step::Draw) + step(Step::HandOver);
	}
	//! @p period is how long the headset shows a picture.
	bool
	is_slow(float period) const
	{
		if (known && (shown.times > 1 || shown.dropped > 0 || shown.late_processor || shown.late_graphics))
			return true;
		return old_head || own() > period / 2 || graphics > period * 0.7f || own() + step(Step::Wait) > period * 1.6f;
	}
	std::string
	describe() const
	{
		constexpr const char *names[] = {"waiting for SteamVR", "reading", "moving", "drawing", "handing over"};
		size_t longest = 1;
		for (size_t i = 1; i < steps.size(); i++)
			if (steps[i] > steps[longest])
				longest = i;
		char text[512];
		int n = snprintf(text, sizeof(text), "slow picture %llu, head turning %.0f degrees/s: processor %.1f ms, most of it %s %.1f ms, after waiting for SteamVR %.1f ms",
		                 (unsigned long long)number, turning, own(), names[longest], steps[longest], step(Step::Wait));
		auto add = [&](const char *format, auto... values) {
			if (n > 0 && size_t(n) < sizeof(text))
				n += snprintf(text + n, sizeof(text) - size_t(n), format, values...);
		};
		if (graphics >= 0)
			add("; graphics card %.1f ms", graphics);
		if (old_head)
			add("; %s", "no new head pose");
		if (known)
			add("; SteamVR: shown %u times, %u dropped before it,%s%s ready at %.1f ms, own graphics %.1f ms, all graphics %.1f ms", shown.times,
			    shown.dropped, shown.late_processor ? " processor late," : "", shown.late_graphics ? " graphics card late," : "", shown.ready,
			    shown.graphics, shown.all_graphics);
		return text;
	}
};

/*!
 * Keeps the last pictures until the graphics card and SteamVR have told about them, and gives the slow ones. Few enough
 * of them that the log stays readable, and the numbers of a whole minute.
 */
class Pictures
{
	static constexpr size_t kKept = 32, kLate = 8;
	std::array<Picture, kKept> kept{};
	uint64_t next = 0;
	float period;
	double minute_began = 0;
	int minutes = 0, in_minute = 0;

public:
	struct Sum
	{
		uint64_t pictures = 0, slow = 0, repeated = 0;
		uint64_t dropped = 0;
		float own = 0, graphics = 0, steamvr = 0; //!< The longest.

		std::string
		describe() const
		{
			char text[256];
			snprintf(text, sizeof(text), "%llu pictures, %llu slow, shown again %llu times, %llu dropped; longest: processor %.1f ms, graphics card %.1f ms, SteamVR's own graphics %.1f ms",
			         (unsigned long long)pictures, (unsigned long long)slow, (unsigned long long)repeated,
			         (unsigned long long)dropped, own, graphics, steamvr);
			return text;
		}
	};
	Sum minute, whole;
	static constexpr int kLinesPerMinute = 6;

	explicit Pictures(float p) : period(p) {}

	//! A picture that was handed over. Returns its number.
	uint64_t
	add(Picture picture)
	{
		picture.number = next;
		kept[next % kKept] = picture;
		return next++;
	}
	//! Null when it was too long ago.
	Picture *
	find(uint64_t number)
	{
		return number < next && next - number <= kLate ? &kept[number % kKept] : nullptr;
	}
	/*!
	 * To be called once after each add(). Gives the picture that nobody will tell more about, if it is slow and there is
	 * room for it in the log. Without @p wanted it is counted only.
	 */
	const Picture *
	judge(bool wanted = true)
	{
		if (next <= kLate)
			return nullptr;
		const Picture &old = kept[(next - 1 - kLate) % kKept];
		const bool slow = old.is_slow(period);
		for (Sum *sum : {&minute, &whole}) {
			sum->pictures++;
			sum->slow += slow;
			if (old.known)
				sum->repeated += std::max(old.shown.times, 1u) - 1, sum->dropped += old.shown.dropped;
			sum->own = std::max(sum->own, old.own());
			sum->graphics = std::max(sum->graphics, old.graphics);
			sum->steamvr = std::max(sum->steamvr, old.known ? old.shown.graphics : 0.f);
		}
		return slow && wanted && in_minute++ < kLinesPerMinute ? &old : nullptr;
	}
	//! The numbers of the last minute when one is over and worth a line: the first one, and each with something slow.
	bool
	minute_over(double seconds, Sum &sum)
	{
		if (seconds - minute_began < 60)
			return false;
		sum = minute;
		minute = {};
		minute_began = seconds;
		in_minute = 0;
		return minutes++ == 0 || sum.slow > 0;
	}
};

} // namespace island
