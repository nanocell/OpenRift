// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Starting the room setup guard on Windows, its commands and the session origin.
 */
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_log.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_roomsetup_guard_process.hpp"
#include "../src/xrt/state_trackers/steamvr_drv/ovrd_chaperone_origin.hpp"
#include "../src/xrt/drivers/rift_s/rift_s_world_control.h"

#include "catch_amalgamated.hpp"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace fs = std::filesystem;

namespace {

fs::path
own_path()
{
	wchar_t path[MAX_PATH];
	return fs::path(std::wstring(path, GetModuleFileNameW(nullptr, path, MAX_PATH)));
}

HANDLE
handle_argument(int index)
{
	return reinterpret_cast<HANDLE>(uintptr_t(strtoull(__argv[index], nullptr, 10)));
}

//! This program also plays the guard: it becomes ready, waits like the real one and notes what it saw.
struct StandIn
{
	StandIn()
	{
		if (own_path().filename() != "monado-roomsetup-guard.exe")
			return;
		std::ofstream result(own_path().parent_path() / "stand-in.txt");
		HANDLE leave[] = {handle_argument(1), handle_argument(3)};
		// An event that the driver process could inherit to us but did not name.
		DWORD flags = 0;
		char leaked[32] = {};
		GetEnvironmentVariableA("GUARD_TEST_HANDLE", leaked, sizeof(leaked));
		const bool has_other = SetEvent(reinterpret_cast<HANDLE>(uintptr_t(strtoull(leaked, nullptr, 10))));
		result << "arguments=" << __argc << " server=" << GetHandleInformation(leave[0], &flags)
		       << " other=" << has_other << std::flush;
		SetEvent(handle_argument(2));
		const DWORD reason = WaitForMultipleObjects(2, leave, FALSE, 20000);
		result << " reason=" << reason << std::flush;
		result.close();
		ExitProcess(0);
	}
} stand_in;

template <typename F>
bool
wait_for(F &&condition)
{
	for (int i = 0; i < 1000; i++) {
		if (condition())
			return true;
		Sleep(10);
	}
	return false;
}

std::string
contents(const fs::path &path)
{
	std::ifstream stream(path, std::ios::binary);
	return {std::istreambuf_iterator<char>(stream), {}};
}

} // namespace

TEST_CASE("The guard is started with exactly its three handles and stops when asked")
{
	const auto guard = own_path().parent_path() / "monado-roomsetup-guard.exe";
	const auto result = own_path().parent_path() / "stand-in.txt";
	fs::remove(result);
	fs::copy_file(own_path(), guard, fs::copy_options::overwrite_existing);

	SECURITY_ATTRIBUTES inherit = {sizeof(inherit), nullptr, TRUE};
	HANDLE other = CreateEventW(&inherit, TRUE, FALSE, nullptr);
	REQUIRE(other);
	SetEnvironmentVariableA("GUARD_TEST_HANDLE", std::to_string(reinterpret_cast<uintptr_t>(other)).c_str());
	{
		RoomSetupGuardProcess process;
		CHECK_FALSE(process.ready());
		REQUIRE(process.start());
		CHECK(wait_for([&] { return process.ready(); }));
		REQUIRE(process.start()); // Keeps the running one.
		CHECK(process.ready());
	}
	// The third argument, the stop event, ended it. The event it was not given stayed untouched.
	CHECK(contents(result) == "arguments=4 server=1 other=0 reason=1");
	CHECK(WaitForSingleObject(other, 0) == WAIT_TIMEOUT);
	CloseHandle(other);
	fs::remove(guard);
	fs::remove(result);
}

TEST_CASE("A missing guard is reported and never ready")
{
	fs::remove(own_path().parent_path() / "monado-roomsetup-guard.exe");
	RoomSetupGuardProcess process;
	CHECK_FALSE(process.start());
	CHECK_FALSE(process.ready());
}

TEST_CASE("A world command from before a restart of the PC is ignored")
{
	constexpr uint64_t day = 86400000000000ull;
	const uint64_t driver_start = 60000000000ull; // One minute after the restart.
	// Sent ten days into the previous uptime.
	CHECK_FALSE(rift_s_world_command_is_new(10 * day, driver_start, 2 * driver_start));
	CHECK(rift_s_world_command_is_new(driver_start + 5, driver_start, 2 * driver_start));
	CHECK_FALSE(rift_s_world_command_is_new(driver_start + 5, driver_start + 5, 2 * driver_start));
}

TEST_CASE("The session origin is prepared and the saved room is kept")
{
	const auto path = own_path().parent_path() / "chaperone_info.vrchap";
	const std::string room = R"({"universeID":"2","standing":{"translation":[1,2,3],"yaw":0.7},"play_area":[2,3]})";
	std::ofstream(path, std::ios::binary) << R"({"jsonid":"chaperone_info","version":5,"universes":[)" + room + "]}";
	REQUIRE(rift_s_prepare_session_origin(path.string()));
	const auto prepared = contents(path);
	CHECK(prepared.find(room) != std::string::npos);
	CHECK(prepared.find(R"("universeID":"3")") != std::string::npos);
	REQUIRE(rift_s_prepare_session_origin(path.string()));
	CHECK(contents(path) == prepared);

	fs::remove(path);
	REQUIRE(rift_s_prepare_session_origin(path.string()));
	CHECK(contents(path).find(R"("universeID":"2")") != std::string::npos);

	std::ofstream(path, std::ios::binary) << "broken json";
	CHECK_FALSE(rift_s_prepare_session_origin(path.string()));
	CHECK(contents(path) == "broken json");
	fs::remove(path);
}
