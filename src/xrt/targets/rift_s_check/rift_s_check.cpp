// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  RiftS-Check: runs the driver without SteamVR and prints its log, the poses and the displays.
 *
 * Usage: RiftS-Check.exe [seconds] [--screen] [--wear-cycle <seconds>]
 * --screen lights the panel although nobody wears the headset.
 * --wear-cycle pretends that the headset is put on and taken off, each for that long.
 */
#include "ovrd_windows.hpp"

#include "xrt/xrt_device.h"
#include "xrt/xrt_instance.h"
#include "xrt/xrt_space.h"
#include "xrt/xrt_system.h"

#include "util/u_logging.h"
#include "util/u_private.h"

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace {

std::mutex print_mutex;
int64_t start_ns = 0;

void
print_line(const char *level, const std::string &text)
{
	char line[4096];
	snprintf(line, sizeof(line), "%s", text.c_str());
	u_private_mask(line, sizeof(line)); // People post this publicly.
	std::lock_guard<std::mutex> lock(print_mutex);
	printf("%8.3f %-5s %s\n", double(os_monotonic_get_ns() - start_ns) / 1e9, level, line);
	fflush(stdout);
}

std::string
format(const char *text, va_list args)
{
	va_list copy;
	va_copy(copy, args);
	const int size = vsnprintf(nullptr, 0, text, copy);
	va_end(copy);
	if (size <= 0)
		return {};
	std::string out(size_t(size) + 1, '\0');
	vsnprintf(out.data(), out.size(), text, args);
	out.pop_back();
	return out;
}

std::string
format(const char *text, ...)
{
	va_list args;
	va_start(args, text);
	auto out = format(text, args);
	va_end(args);
	return out;
}

void
log_sink(const char *, int, const char *func, enum u_logging_level level, const char *text, va_list args, void *)
{
	const char *name = level == U_LOGGING_TRACE   ? "TRACE"
	                   : level == U_LOGGING_DEBUG ? "DEBUG"
	                   : level == U_LOGGING_INFO  ? "INFO"
	                   : level == U_LOGGING_WARN  ? "WARN"
	                   : level == U_LOGGING_ERROR ? "ERROR"
	                                              : "RAW";
	print_line(name, std::string(func ? func : "") + ": " + format(text, args));
}

//! What the graphics driver knows about displays, which includes those it hides from Windows. Layouts and
//! numbers are from NVIDIA's public nvapi.h and nvapi_interface.h.
class Nvidia
{
	using Handle = void *;
	struct DisplayId
	{
		uint32_t version, connector, id, flags;
	};
	struct Edid
	{
		uint32_t version;
		uint8_t data[256];
		uint32_t size, id, offset;
	};
	static_assert(sizeof(DisplayId) == 16 && sizeof(Edid) == 272);

	int(__cdecl *enum_gpus)(Handle *, uint32_t *) = nullptr;
	int(__cdecl *get_ids)(Handle, DisplayId *, uint32_t *) = nullptr;
	int(__cdecl *get_edid)(Handle, uint32_t, Edid *) = nullptr;

public:
	Nvidia()
	{
		HMODULE library = LoadLibraryExW(L"nvapi64.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
		if (!library)
			return;
		auto query = reinterpret_cast<void *(__cdecl *)(uint32_t)>(
		    reinterpret_cast<void *>(GetProcAddress(library, "nvapi_QueryInterface")));
		if (!query)
			return;
		auto initialize = reinterpret_cast<int(__cdecl *)()>(query(0x0150e828));
		if (!initialize || initialize() != 0)
			return;
		get_ids = reinterpret_cast<decltype(get_ids)>(query(0x785210a2));
		get_edid = reinterpret_cast<decltype(get_edid)>(query(0x37d32e69));
		enum_gpus = reinterpret_cast<decltype(enum_gpus)>(query(0xe5ac921f));
	}

	bool
	available() const
	{
		return enum_gpus && get_ids && get_edid;
	}

	void
	list(std::set<std::string> &out) const
	{
		Handle gpus[64] = {};
		uint32_t gpu_count = 0;
		if (!available() || enum_gpus(gpus, &gpu_count) != 0)
			return;
		for (uint32_t g = 0; g < gpu_count && g < 64; g++) {
			uint32_t count = 0;
			if (get_ids(gpus[g], nullptr, &count) != 0 || count == 0)
				continue;
			std::vector<DisplayId> ids(count);
			for (auto &id : ids)
				id.version = uint32_t(sizeof(DisplayId)) | (3u << 16);
			if (get_ids(gpus[g], ids.data(), &count) != 0)
				continue;
			for (uint32_t i = 0; i < count && i < ids.size(); i++) {
				const uint32_t flags = ids[i].flags;
				if (!(flags & ((1u << 6) | (1u << 17))))
					continue;
				Edid edid = {};
				edid.version = uint32_t(sizeof(edid)) | (3u << 16);
				std::string model = "unknown model";
				if (get_edid(gpus[g], ids[i].id, &edid) == 0 && edid.size >= 128) {
					const unsigned maker = unsigned(edid.data[8]) << 8 | edid.data[9];
					model = format("%c%c%c %02x%02x", '@' + (maker >> 10 & 31), '@' + (maker >> 5 & 31),
					               '@' + (maker & 31), edid.data[11], edid.data[10]);
				}
				out.insert(format("NVIDIA: %s, id 0x%08x, visible to Windows %s, active %s", model.c_str(),
				                  ids[i].id, flags & (1u << 4) ? "yes" : "no",
				                  flags & (1u << 2) ? "yes" : "no"));
			}
		}
	}
};

void
watch_displays(const std::atomic<bool> &stop)
{
	const Nvidia nvidia;
	if (!nvidia.available())
		print_line("", "No NVIDIA driver interface, only Windows' own view of the displays follows.");
	std::set<std::string> known;
	while (!stop) {
		std::set<std::string> now;
		const auto monitor = rift_s_find_monitor();
		if (monitor.connected)
			now.insert(format("Windows: Rift S, on the desktop %s, set aside for VR %s, %ld x %ld at %ld, %ld, %.2f Hz",
			                  monitor.on_desktop ? "yes" : "no", monitor.specialized ? "yes" : "no",
			                  monitor.rect.right - monitor.rect.left, monitor.rect.bottom - monitor.rect.top,
			                  monitor.rect.left, monitor.rect.top, monitor.refresh_hz));
		nvidia.list(now);
		for (const auto &display : known)
			if (!now.count(display))
				print_line("", "DISPLAY - " + display);
		for (const auto &display : now)
			if (!known.count(display))
				print_line("", "DISPLAY + " + display);
		known = std::move(now);
		for (int i = 0; i < 10 && !stop; i++)
			Sleep(50);
	}
}

void
print_pose(const char *name, struct xrt_device *device, enum xrt_input_name input)
{
	if (!device) {
		print_line("POSE", format("%-5s no device", name));
		return;
	}
	struct xrt_space_relation relation = {};
	const xrt_result_t result = xrt_device_get_tracked_pose(device, input, os_monotonic_get_ns(), &relation);
	const auto &p = relation.pose.position;
	const auto &q = relation.pose.orientation;
	print_line("POSE", format("%-5s result %d flags 0x%02x position %.3f %.3f %.3f rotation %.3f %.3f %.3f %.3f", name,
	                          int(result), unsigned(relation.relation_flags), p.x, p.y, p.z, q.x, q.y, q.z, q.w));
}

int
run_driver(int seconds)
{
	struct xrt_instance *instance = nullptr;
	xrt_result_t result = xrt_instance_create(nullptr, &instance);
	if (result != XRT_SUCCESS) {
		print_line("", format("The driver did not start (%d).", int(result)));
		return 1;
	}
	struct xrt_system *system = nullptr;
	struct xrt_system_devices *devices = nullptr;
	struct xrt_space_overseer *overseer = nullptr;
	result = xrt_instance_create_system(instance, &system, &devices, &overseer, nullptr);
	int code = 1;
	if (result != XRT_SUCCESS || !devices || !devices->static_roles.head) {
		print_line("", format("No headset was started (%d).", int(result)));
	} else if (!std::strstr(devices->static_roles.head->str, "Rift S")) {
		// Without a headset the prober falls back to a simulated one.
		print_line("", std::string("No Rift S was started, only: ") + devices->static_roles.head->str);
	} else {
		code = 0;
		print_line("", std::string("Headset: ") + devices->static_roles.head->str);
		const int64_t end = os_monotonic_get_ns() + int64_t(seconds) * 1000000000;
		while (os_monotonic_get_ns() < end) {
			struct xrt_system_roles roles = XRT_SYSTEM_ROLES_INIT;
			xrt_system_devices_get_roles(devices, &roles);
			print_pose("head", devices->static_roles.head, XRT_INPUT_GENERIC_HEAD_POSE);
			print_pose("left", roles.left < 0 ? nullptr : devices->xdevs[roles.left], XRT_INPUT_TOUCH_GRIP_POSE);
			print_pose("right", roles.right < 0 ? nullptr : devices->xdevs[roles.right],
			           XRT_INPUT_TOUCH_GRIP_POSE);
			const int64_t left_ms = (end - os_monotonic_get_ns()) / 1000000;
			if (left_ms > 0)
				Sleep(DWORD(left_ms < 2000 ? left_ms : 2000));
		}
	}
	xrt_space_overseer_destroy(&overseer);
	xrt_system_devices_destroy(&devices);
	xrt_system_destroy(&system);
	xrt_instance_destroy(&instance);
	return code;
}

} // namespace

int
main(int argc, char **argv)
{
	int seconds = 20;
	for (int i = 1; i < argc; i++) {
		char *end = nullptr;
		const long value = strtol(argv[i], &end, 10);
		if (std::string(argv[i]) == "--screen") {
			// Before anything reads its settings.
			_putenv_s("MONADO_STEAMVR_BENCH", "1");
		} else if (std::string(argv[i]) == "--wear-cycle" && i + 1 < argc && atoi(argv[i + 1]) >= 3 &&
		           atoi(argv[i + 1]) <= 60) {
			_putenv_s("RIFT_S_WEAR_CYCLE_MS", std::to_string(atoi(argv[++i]) * 1000).c_str());
		} else if (end != argv[i] && *end == '\0' && value > 0 && value <= 86400) {
			seconds = int(value);
		} else {
			printf("RiftS-Check [seconds=20] [--screen] [--wear-cycle 3...60]\n");
			return 1;
		}
	}
	if (rift_s_oculus_running()) {
		printf("Oculus is using the headset. Switch to the open driver in RiftS-Setup.exe first.\n");
		return 2;
	}

	start_ns = os_monotonic_get_ns();
	u_log_set_sink(log_sink, nullptr);
	std::atomic<bool> stop{false};
	std::thread watcher([&] { watch_displays(stop); });
	const int code = run_driver(seconds);
	stop = true;
	watcher.join();
	u_log_set_sink(nullptr, nullptr);
	print_line("", "Closed");
	return code;
}
