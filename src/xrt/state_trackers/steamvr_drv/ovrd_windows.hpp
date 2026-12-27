// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Windows specifics of the SteamVR driver: finding the panel and staying out of Oculus's way.
 * @ingroup st_ovrd
 */
#pragma once

#ifdef _WIN32

#include "os/os_time.h" // windows.h
#include <tlhelp32.h>

#include <cstdint>
#include <cwchar>
#include <string>
#include <vector>

//! Where Windows has put the headset's panel.
struct RiftSMonitor
{
	bool connected = false;  //!< A Rift S panel is attached to some output.
	bool on_desktop = false; //!< It is part of the desktop, SteamVR has to open a window on it.
	bool specialized = false; //!< Windows keeps it away from the desktop as a headset.
	RECT rect = {};          //!< Only valid if on_desktop.
	double refresh_hz = 0;
	uint16_t edid_vendor = 0xD23E;  //!< "OVR", in the byte order of the EDID like SteamVR wants it.
	uint16_t edid_product = 0x0012; //!< Rift S.
};

//! QDC_INCLUDE_HMD, also lists headsets that are not part of the desktop. Windows 10 1709.
constexpr UINT32 kQdcIncludeHmd = 0x20;

static inline bool
rift_s_query_display(UINT32 flags, RiftSMonitor &out)
{
	std::vector<DISPLAYCONFIG_PATH_INFO> paths;
	std::vector<DISPLAYCONFIG_MODE_INFO> modes;
	LONG result = ERROR_INSUFFICIENT_BUFFER;
	// The setup can change between the two calls.
	for (int attempt = 0; attempt < 3 && result == ERROR_INSUFFICIENT_BUFFER; attempt++) {
		UINT32 path_count = 0, mode_count = 0;
		result = GetDisplayConfigBufferSizes(flags, &path_count, &mode_count);
		if (result != ERROR_SUCCESS)
			return false;
		paths.resize(path_count);
		modes.resize(mode_count);
		result = QueryDisplayConfig(flags, &path_count, paths.data(), &mode_count, modes.data(), nullptr);
		paths.resize(result == ERROR_SUCCESS ? path_count : 0);
		modes.resize(result == ERROR_SUCCESS ? mode_count : 0);
	}

	for (const auto &path : paths) {
		DISPLAYCONFIG_TARGET_DEVICE_NAME name = {};
		name.header.type = DISPLAYCONFIG_DEVICE_INFO_GET_TARGET_NAME;
		name.header.size = sizeof(name);
		name.header.adapterId = path.targetInfo.adapterId;
		name.header.id = path.targetInfo.id;
		if (!path.targetInfo.targetAvailable || DisplayConfigGetDeviceInfo(&name.header) != ERROR_SUCCESS)
			continue;
		// \\?\DISPLAY#OVR0012#...
		if (std::wcsstr(name.monitorDevicePath, L"#OVR0012#") == nullptr)
			continue;
		out.connected = true;
		if (name.flags.edidIdsValid) {
			out.edid_vendor = name.edidManufactureId;
			out.edid_product = name.edidProductCodeId;
		}
		if (path.targetInfo.refreshRate.Denominator)
			out.refresh_hz = double(path.targetInfo.refreshRate.Numerator) /
			                 path.targetInfo.refreshRate.Denominator;
		if ((path.flags & DISPLAYCONFIG_PATH_ACTIVE) && path.sourceInfo.modeInfoIdx < modes.size()) {
			const auto &mode = modes[path.sourceInfo.modeInfoIdx];
			if (mode.infoType == DISPLAYCONFIG_MODE_INFO_TYPE_SOURCE) {
				out.on_desktop = true;
				out.rect.left = mode.sourceMode.position.x;
				out.rect.top = mode.sourceMode.position.y;
				out.rect.right = out.rect.left + LONG(mode.sourceMode.width);
				out.rect.bottom = out.rect.top + LONG(mode.sourceMode.height);
			}
		}
		return true;
	}
	return false;
}

static inline RiftSMonitor
rift_s_find_monitor()
{
	RiftSMonitor monitor;
	if (rift_s_query_display(QDC_ONLY_ACTIVE_PATHS, monitor) || rift_s_query_display(QDC_ALL_PATHS, monitor))
		return monitor;
	RiftSMonitor hidden;
	if (rift_s_query_display(QDC_ALL_PATHS | kQdcIncludeHmd, hidden)) {
		hidden.on_desktop = false;
		hidden.specialized = true;
		return hidden;
	}
	return monitor;
}

//! Oculus's own server drives the same headset. Two hosts would fight over it.
static inline bool
rift_s_oculus_running()
{
	HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
	if (snapshot == INVALID_HANDLE_VALUE)
		return false;
	PROCESSENTRY32W entry = {};
	entry.dwSize = sizeof(entry);
	bool found = false;
	for (BOOL more = Process32FirstW(snapshot, &entry); more && !found; more = Process32NextW(snapshot, &entry))
		found = _wcsicmp(entry.szExeFile, L"OVRServer_x64.exe") == 0;
	CloseHandle(snapshot);
	return found;
}

#endif // _WIN32
