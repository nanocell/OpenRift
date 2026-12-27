// Copyright 2023, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Wrapper around OS native time functions.
 *
 * These should be preferred over directly using native OS time functions in
 * potentially-portable code. Additionally, in most cases these are preferred
 * over timepoints from @ref time_state for general usage in drivers, etc.
 *
 * @author Christoph Haag <christoph.haag@collabora.com>
 *
 * @ingroup aux_os
 */

#include "xrt/xrt_config_os.h"

#ifdef XRT_OS_WINDOWS

#include "os/os_time.h"

#include <chrono>

namespace {
struct ThreadTimer
{
	HANDLE handle;
	ThreadTimer()
	{
		constexpr DWORD high_resolution = 0x2; // CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, Windows 10 1803.
		handle = CreateWaitableTimerExW(nullptr, nullptr, high_resolution, TIMER_ALL_ACCESS);
	}
	~ThreadTimer()
	{
		if (handle)
			CloseHandle(handle);
	}
};
} // namespace

extern "C" void
os_windows_nanosleep(int64_t nsec)
{
	thread_local ThreadTimer timer;
	LARGE_INTEGER due;
	due.QuadPart = -(nsec / 100);
	if (nsec <= 0) {
		SwitchToThread();
	} else if (timer.handle && due.QuadPart != 0 &&
	           SetWaitableTimer(timer.handle, &due, 0, nullptr, nullptr, FALSE)) {
		WaitForSingleObject(timer.handle, INFINITE);
	} else {
		Sleep((DWORD)((nsec + 999999) / 1000000));
	}
}

extern "C" int64_t
os_realtime_get_ns(void)
{
	auto now = std::chrono::system_clock::now();
	auto nsecs = std::chrono::time_point_cast<std::chrono::nanoseconds>(now);
	auto ret = nsecs.time_since_epoch().count();
	return ret;
}
#endif
