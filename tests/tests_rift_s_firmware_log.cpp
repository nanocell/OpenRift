// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tests of how the headset's log is cut into lines.
 */
#include "rift_s/rift_s_firmware_log.h"
#include "rift_s/rift_s_firmware_log_switch.h"

#include "util/u_logging.h"

#include "catch_amalgamated.hpp"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

extern "C" {
enum u_logging_level rift_s_log_level = U_LOGGING_ERROR;
}

static std::vector<std::string>
lines_of(rift_s_firmware_lines &l, const std::string &text)
{
	std::vector<std::string> out;
	for (char c : text)
		if (rift_s_firmware_lines_add(&l, c))
			out.push_back(l.line);
	return out;
}

TEST_CASE("The headset's log arrives in pieces and is written in lines")
{
	using Lines = std::vector<std::string>;
	rift_s_firmware_lines l{};
	CHECK(lines_of(l, "[1536033] {UUSB} Susp").empty());
	CHECK(lines_of(l, "end event\r\n\r\n\n[1539") == Lines{"[1536033] {UUSB} Suspend event"});
	CHECK(lines_of(l, "046] Resume\n") == Lines{"[1539046] Resume"});
	// What isn't text can't disturb the log.
	CHECK(lines_of(l, std::string("a\0\x1b\xffz\n", 6)) == Lines{"a...z"});
	// Without an end, as when lines were lost.
	const Lines cut = lines_of(l, std::string(1000, 'x') + "\n");
	REQUIRE(cut.size() == 5);
	size_t all = 0;
	for (const auto &line : cut) {
		CHECK(line.size() < sizeof(l.line));
		all += line.size();
	}
	CHECK(all == 1000);
}

TEST_CASE("A headset that never stops talking can't fill the log")
{
	rift_s_firmware_budget b{};
	const int64_t second = 1000000000, start = 5 * second;
	auto taken = [&](int64_t from, int seconds) {
		int all = 0;
		for (int i = 0; i < seconds * 1000; i++)
			all += rift_s_firmware_budget_take(&b, from + i * (second / 1000));
		return all;
	};
	const int first = taken(start, 1);
	CHECK(first >= 500);
	CHECK(first <= 505);
	const int hour = taken(start + second, 3600);
	CHECK(hour >= 17900);
	CHECK(hour <= 18001);
	CHECK(taken(start + 7200 * second, 1) >= 500); // After a quiet time there is room again.
}

TEST_CASE("The headset's log is only read when somebody switched it on")
{
	const auto folder = std::filesystem::temp_directory_path() / "rifts-headset-log-test";
	std::filesystem::remove_all(folder);
	std::filesystem::create_directories(folder);
#ifdef _WIN32
	_putenv_s("LOCALAPPDATA", folder.string().c_str());
#else
	setenv("XDG_CONFIG_HOME", folder.string().c_str(), 1);
#endif
	CHECK_FALSE(rift_s_firmware_log_is_on());
	CHECK(rift_s_firmware_log_switch(false));
	REQUIRE(rift_s_firmware_log_switch(true));
	CHECK(rift_s_firmware_log_is_on());
	REQUIRE(rift_s_firmware_log_switch(true));
	REQUIRE(rift_s_firmware_log_switch(false));
	CHECK_FALSE(rift_s_firmware_log_is_on());
	std::filesystem::remove_all(folder);
}

TEST_CASE("Reading the headset's log ends at once")
{
	for (int i = 0; i < 3; i++) {
		const auto start = std::chrono::steady_clock::now();
		rift_s_firmware_log_destroy(rift_s_firmware_log_create());
		CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(3));
	}
}
