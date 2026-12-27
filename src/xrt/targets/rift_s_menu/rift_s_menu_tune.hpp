// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Values of the driver that the menu changes while it runs, to find out by eye which are best.
 *
 * The driver says what there is in rift-s-tune-list.txt and follows rift-s-tune.conf, where a value that is missing is
 * the normal one. The menu keeps two sets to compare, in a file of its own. The driver gets one of them when Apply is
 * pressed, with a number, and answers in rift-s-tune-status.txt with that number, how far it is and the values in use.
 */
#pragma once

#include "os/os_file.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace rift_s::menu {

struct Tunable
{
	std::string name, label;
	double normal = 0, lowest = 0, highest = 0, step = 1;
	bool restarts = false; //!< Head tracking starts again when it changes.
	int decimals = 0;

	bool
	operator==(const Tunable &) const = default;

	bool
	is_switch() const
	{
		return lowest == 0 && highest == 1 && step == 1;
	}
	std::string
	text(double value) const
	{
		char out[64];
		// A tiny negative value would read as -0.
		snprintf(out, sizeof(out), "%.*f", decimals, std::abs(value) < step / 1000 ? 0.0 : value);
		return out;
	}
	bool
	is_normal(double value) const
	{
		return std::abs(value - normal) < step / 1000;
	}
	//! In whole steps from the normal value, so that one always comes back to exactly that.
	double
	stepped(double value, int direction) const
	{
		const double steps = (value - normal) / step;
		const double next = direction > 0 ? std::floor(steps + 1e-6) + 1 : std::ceil(steps - 1e-6) - 1;
		return std::clamp(normal + next * step, lowest, highest);
	}
};

using TuneValues = std::map<std::string, double>; //!< Only those that are not normal.

//! What the driver says about the values that it was given last.
struct TuneAnswer
{
	enum class State
	{
		None, //!< Nothing yet.
		Applying,
		Restarting, //!< Until the room is recognised again.
		Ready,
		Failed, //!< The values before are in use again.
	};
	State state = State::None;
	int64_t apply = 0; //!< The number that this answers.
	std::string reason;
	TuneValues use; //!< All of them.

	bool
	operator==(const TuneAnswer &) const = default;
};

struct Tuning
{
	static constexpr int kRows = 5;
	using State = TuneAnswer::State;

	std::vector<Tunable> list;
	std::array<TuneValues, 2> sets; //!< As the user has them, also what is not applied yet.
	int active = 0, applied_set = 0, page = 0;
	TuneValues asked;   //!< What the driver was given last.
	int64_t apply = 0;  //!< Its number.
	TuneAnswer driver;
	bool late = false; //!< The driver should have answered by now.

	bool
	operator==(const Tuning &) const = default;

	static double
	value_in(const TuneValues &values, const Tunable &t)
	{
		const auto found = values.find(t.name);
		return found == values.end() ? t.normal : found->second;
	}
	double
	value(const Tunable &t) const
	{
		return value_in(sets[size_t(active)], t);
	}
	void
	set(const Tunable &t, double value)
	{
		if (t.is_normal(value))
			sets[size_t(active)].erase(t.name);
		else
			sets[size_t(active)][t.name] = value;
	}
	//! The state of what was applied last.
	State
	state() const
	{
		if (apply == 0 && driver.apply == 0)
			return driver.state;
		return driver.apply == apply && driver.state != State::None ? driver.state : State::Applying;
	}
	//! What the driver says that it uses, or what it was given if it says nothing.
	double
	in_use(const Tunable &t) const
	{
		return value_in(driver.use.contains(t.name) ? driver.use : asked, t);
	}
	bool
	waits(const Tunable &t) const
	{
		const double given = state() == State::Failed ? in_use(t) : value_in(asked, t);
		return std::abs(value(t) - given) >= t.step / 1000;
	}
	int
	waiting() const
	{
		return int(std::count_if(list.begin(), list.end(), [&](const Tunable &t) { return waits(t); }));
	}
	bool
	restarts() const
	{
		return std::any_of(list.begin(), list.end(), [&](const Tunable &t) { return t.restarts && waits(t); });
	}
	//! One after the other. The driver ends each restart by itself.
	bool
	can_apply() const
	{
		return waiting() > 0 && state() != State::Restarting && (state() != State::Applying || late);
	}
	//! Back to what the driver has.
	void
	drop()
	{
		active = applied_set;
		for (const Tunable &t : list)
			if (waits(t))
				set(t, state() == State::Failed ? in_use(t) : value_in(asked, t));
	}
	int
	pages() const
	{
		return std::max(1, (int(list.size()) + kRows - 1) / kRows);
	}
	int
	changed() const
	{
		return int(sets[size_t(active)].size());
	}
	//! How many of those in use are not normal.
	int
	unusual() const
	{
		return int(std::count_if(list.begin(), list.end(), [&](const Tunable &t) { return !t.is_normal(in_use(t)); }));
	}
	//! For the log.
	std::string
	text() const
	{
		std::string out = "set " + std::to_string(active + 1) + ":";
		for (const Tunable &t : list)
			if (!t.is_normal(value(t)))
				out += " " + t.name + "=" + t.text(value(t));
		return changed() ? out : out + " all normal";
	}
	//! What the page says about it, and whether that is good.
	std::pair<std::string, bool>
	words() const
	{
		const int changes = waiting();
		const std::string todo =
		    changes == 0 ? ""
		                 : (changes == 1 ? "1 change is" : std::to_string(changes) + " changes are") +
		                       std::string(" not in use yet. Press Apply.") +
		                       (restarts() ? " Head tracking then starts again." : "");
		switch (state()) {
		case State::Applying:
			return late ? std::pair{std::string("The driver has not answered. The new values may not be in use."), false}
			            : std::pair{std::string("Applying ..."), false};
		case State::Restarting:
			return {"Head tracking starts again. Look around slowly until the room is recognized.", false};
		case State::Failed:
			return {driver.reason.empty() ? "That did not work, so the values before are in use again." : driver.reason, false};
		case State::None:
		case State::Ready: break;
		}
		if (changes)
			return {todo, false};
		return {(unusual() ? "These values are in use." : "In use: all normal.") +
		            std::string(" Close the menu to look. It comes back to this page."),
		        true};
	}
};

inline bool
tune_number(const std::string &text, double &out)
{
	char *end = nullptr;
	out = strtod(text.c_str(), &end);
	return end != text.c_str() && *end == 0 && std::isfinite(out);
}

inline int
tune_decimals(const std::string &number)
{
	const size_t point = number.find('.');
	return point == std::string::npos ? 0 : int(std::min<size_t>(number.size() - point - 1, 6));
}

//! Lines that make no sense are left out.
inline std::vector<Tunable>
tune_list(std::istream &file)
{
	std::vector<Tunable> list;
	std::string line;
	while (std::getline(file, line) && list.size() < 100) {
		if (!line.empty() && line.back() == '\r')
			line.pop_back();
		std::vector<std::string> parts;
		std::istringstream words(line);
		for (std::string part; std::getline(words, part, '\t');)
			parts.push_back(part);
		Tunable t;
		double restarts = 0;
		if (parts.size() != 7 || parts[0].empty() || parts[0].find('=') != std::string::npos || parts[6].empty() ||
		    !tune_number(parts[1], t.normal) || !tune_number(parts[2], t.lowest) || !tune_number(parts[3], t.highest) ||
		    !tune_number(parts[4], t.step) || !tune_number(parts[5], restarts) || t.step <= 0 || t.normal < t.lowest ||
		    t.normal > t.highest)
			continue;
		t.name = parts[0];
		t.label = parts[6];
		t.restarts = restarts != 0;
		t.decimals = std::max(tune_decimals(parts[1]), tune_decimals(parts[4]));
		if (std::none_of(list.begin(), list.end(), [&](const Tunable &o) { return o.name == t.name; }))
			list.push_back(t);
	}
	return list;
}

//! The "name=value" lines.
inline std::map<std::string, double>
tune_values(std::istream &file)
{
	std::map<std::string, double> out;
	std::string line;
	while (std::getline(file, line)) {
		if (!line.empty() && line.back() == '\r')
			line.pop_back();
		const size_t equals = line.find('=');
		double value = 0;
		if (equals != std::string::npos && equals > 0 && tune_number(line.substr(equals + 1), value))
			out[line.substr(0, equals)] = value;
	}
	return out;
}

class TuneFiles
{
	std::filesystem::path folder;

	std::filesystem::path
	own() const
	{
		return folder / "rift-s-tune-menu.txt";
	}
	static bool
	replace(const std::filesystem::path &path, const std::string &text)
	{
		const std::string to = path.string(), temporary = to + ".tmp";
		FILE *file = fopen(temporary.c_str(), "wb");
		if (!file)
			return false;
		const bool written = fwrite(text.data(), 1, text.size(), file) == text.size();
		return fclose(file) == 0 && written && os_file_replace(temporary.c_str(), to.c_str());
	}
	static std::string
	lines(const Tuning &t, int set, const std::string &prefix)
	{
		std::string out;
		for (const Tunable &one : t.list)
			if (const auto found = t.sets[size_t(set)].find(one.name); found != t.sets[size_t(set)].end())
				out += prefix + one.name + "=" + one.text(found->second) + "\n";
		return out;
	}
	static TuneValues
	known(const Tuning &t, const std::map<std::string, double> &from)
	{
		TuneValues out;
		for (const Tunable &one : t.list)
			if (const auto found = from.find(one.name); found != from.end())
				if (const double value = std::clamp(found->second, one.lowest, one.highest); !one.is_normal(value))
					out[one.name] = value;
		return out;
	}

public:
	explicit TuneFiles(std::filesystem::path f) : folder(std::move(f)) {}

	Tuning
	read() const
	{
		Tuning t;
		std::ifstream list(folder / "rift-s-tune-list.txt"), mine(own());
		t.list = tune_list(list);
		look(t);
		const auto state = tune_values(mine);
		auto number = [&](const char *name, int highest) {
			const auto found = state.find(name);
			return found == state.end() ? 0 : int(std::clamp(found->second, 0.0, double(highest)));
		};
		auto beginning = [&](const std::string &prefix) {
			std::map<std::string, double> out;
			for (const auto &[name, value] : state)
				if (name.starts_with(prefix))
					out[name.substr(prefix.size())] = value;
			return known(t, out);
		};
		t.active = number("set", 1);
		t.page = number("page", t.pages() - 1);
		t.applied_set = number("applied", 1);
		t.sets = {beginning("1."), beginning("2.")};
		return t;
	}
	//! Reads again what the driver was given and what it says. A file that is being replaced is read the next time.
	void
	look(Tuning &t) const
	{
		const auto path = folder / "rift-s-tune.conf";
		std::error_code error;
		if (std::ifstream file(path); file) {
			const auto values = tune_values(file);
			const auto number = values.find("apply");
			// Without a number nobody pressed Apply for them, and the driver does not follow them.
			t.apply = number == values.end() ? 0 : int64_t(number->second);
			t.asked = t.apply ? known(t, values) : TuneValues{};
		} else if (!std::filesystem::exists(path, error) && !error) {
			t.apply = 0;
			t.asked.clear();
		}
		if (std::ifstream file(folder / "rift-s-tune-status.txt"); file) {
			TuneAnswer answer;
			std::map<std::string, double> use;
			std::string line;
			while (std::getline(file, line)) {
				if (!line.empty() && line.back() == '\r')
					line.pop_back();
				const size_t equals = line.find('=');
				if (equals == std::string::npos)
					continue;
				const std::string name = line.substr(0, equals), value = line.substr(equals + 1);
				double number = 0;
				if (name == "state")
					answer.state = value == "applying"     ? TuneAnswer::State::Applying
					               : value == "restarting" ? TuneAnswer::State::Restarting
					               : value == "ready"      ? TuneAnswer::State::Ready
					               : value == "failed"     ? TuneAnswer::State::Failed
					                                       : TuneAnswer::State::None;
				else if (name == "reason")
					answer.reason = value.substr(0, 120);
				else if (tune_number(value, number) && name == "apply")
					answer.apply = int64_t(number);
				else if (tune_number(value, number) && name.starts_with("use."))
					answer.use[name.substr(4)] = number;
			}
			t.driver = answer;
		}
		const auto written = std::filesystem::last_write_time(path, error);
		t.late = !error && t.state() == TuneAnswer::State::Applying &&
		         std::filesystem::file_time_type::clock::now() - written > std::chrono::seconds(5);
	}
	//! Gives the driver the set that is shown. That comes last, so a failure before it changes nothing.
	bool
	apply(Tuning &t) const
	{
		Tuning wanted = t;
		wanted.applied_set = t.active;
		wanted.apply = std::max(t.apply, t.driver.apply) + 1;
		wanted.asked = t.sets[size_t(t.active)];
		wanted.late = false;
		if (!remember(wanted, true) || !replace(folder / "rift-s-tune.conf",
		                                       "apply=" + std::to_string(wanted.apply) + "\n" + lines(t, t.active, "")))
			return false;
		t = wanted;
		return true;
	}
	bool
	remember(const Tuning &t, bool page_open) const
	{
		return replace(own(), "set=" + std::to_string(t.active) + "\napplied=" + std::to_string(t.applied_set) +
		                          "\npage=" + std::to_string(t.page) + "\nopen=" + (page_open ? "1" : "0") + "\n" +
		                          lines(t, 0, "1.") + lines(t, 1, "2."));
	}
	//! The menu was closed on this page not long ago, to look at what a change does.
	bool
	comes_back() const
	{
		std::ifstream mine(own());
		const auto state = tune_values(mine);
		const auto open = state.find("open");
		std::error_code error;
		const auto written = std::filesystem::last_write_time(own(), error);
		return !error && open != state.end() && open->second == 1 &&
		       std::filesystem::file_time_type::clock::now() - written < std::chrono::minutes(10);
	}
};

} // namespace rift_s::menu
