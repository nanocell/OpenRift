// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The headset's radio over USB, and pairing a controller with it from start to end.
 */
#include "rift_s_headset.hpp"

#include "rift_s_system.hpp"

#include "os/os_hid.h"

extern "C" { // Not every SDK does this itself.
#include <hidsdi.h>
}
#include <setupapi.h>

#include <cerrno>
#include <cwctype>

namespace rift_s {

std::vector<HidPath>
find_radio()
{
	std::vector<HidPath> found;
	GUID guid;
	HidD_GetHidGuid(&guid);
	HDEVINFO set = SetupDiGetClassDevsW(&guid, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
	if (set == INVALID_HANDLE_VALUE)
		return found;
	SP_DEVICE_INTERFACE_DATA iface = {};
	iface.cbSize = sizeof(iface);
	for (DWORD i = 0; SetupDiEnumDeviceInterfaces(set, nullptr, &guid, i, &iface); i++) {
		DWORD size = 0;
		SetupDiGetDeviceInterfaceDetailW(set, &iface, nullptr, 0, &size, nullptr);
		if (size == 0)
			continue;
		std::vector<char> buffer(size);
		auto *detail = reinterpret_cast<SP_DEVICE_INTERFACE_DETAIL_DATA_W *>(buffer.data());
		detail->cbSize = sizeof(*detail);
		if (!SetupDiGetDeviceInterfaceDetailW(set, &iface, detail, size, nullptr, nullptr))
			continue;
		std::wstring path = detail->DevicePath, lower = path;
		for (auto &c : lower)
			c = wchar_t(std::towlower(c));
		if (lower.find(L"vid_2833&pid_0051&mi_06") == std::wstring::npos)
			continue;
		HidPath entry{path, 0};
		// Asking for the capabilities needs no access rights and does not disturb the headset.
		HANDLE file = CreateFileW(path.c_str(), 0, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING,
		                          0, nullptr);
		PHIDP_PREPARSED_DATA parsed = nullptr;
		HIDP_CAPS caps = {};
		if (file != INVALID_HANDLE_VALUE && HidD_GetPreparsedData(file, &parsed)) {
			if (HidP_GetCaps(parsed, &caps) == HIDP_STATUS_SUCCESS)
				entry.feature_length = caps.FeatureReportByteLength;
			HidD_FreePreparsedData(parsed);
		}
		if (file != INVALID_HANDLE_VALUE)
			CloseHandle(file);
		found.push_back(entry);
	}
	SetupDiDestroyDeviceInfoList(set);
	return found;
}

namespace {

void
require_free_radio()
{
	if (system::steamvr_running())
		throw pairing::Error("Close SteamVR first. It uses the headset.");
	if (system::oculus_service() == system::OculusService::Running)
		throw pairing::Error("Oculus is still using the headset. Switch to the open driver first.");
}

} // namespace

Headset::Headset()
{
	require_free_radio();
	const HidPath *best = nullptr;
	const auto paths = find_radio();
	// One HID interface can show up as several collections, the radio is in the one with the reports.
	for (const auto &path : paths)
		if (!best || path.feature_length > best->feature_length)
			best = &path;
	if (!best)
		throw pairing::Error("Windows does not see the Rift S.");
	if (os_hid_open_windows(best->path.c_str(), &hid) != 0)
		throw pairing::Error("The headset could not be opened (error " + std::to_string(errno) + ").");
}

Headset::~Headset()
{
	if (hid)
		os_hid_destroy(hid);
}

pairing::Bytes
Headset::get(uint8_t report)
{
	pairing::Bytes data(200);
	const int size = os_hid_get_feature(hid, report, data.data(), data.size());
	if (size < 0)
		throw pairing::Error("The headset did not answer (error " + std::to_string(errno) + ").");
	data.resize(size_t(size));
	return data;
}

void
Headset::set(const pairing::Bytes &data)
{
	require_free_radio();
	if (os_hid_set_feature(hid, data.data(), data.size()) < 0)
		throw pairing::Error("The headset did not accept a command (error " + std::to_string(errno) +
		                     "). The pairing list may have changed.");
}

PairResult
pair(uint32_t kind, const std::function<void(PairStep)> &step, const std::function<bool()> &stop)
{
	Headset headset;
	pairing::Radio radio(headset);
	pairing::Discovery discovery(radio);
	step(PairStep::Waiting);
	const uint64_t deadline = GetTickCount64() + 90000;
	while (true) {
		if (stop()) {
			discovery.finish();
			return PairResult::Stopped;
		}
		const auto known = radio.paired();
		std::vector<pairing::Controller> candidates;
		bool already = false;
		for (const auto &c : radio.advertising()) {
			if (c.kind != kind || c.id == 0 || c.corrupt)
				continue;
			bool listed = false;
			for (const auto &k : known)
				listed |= k.id == c.id;
			already |= listed;
			if (!listed)
				candidates.push_back(c);
		}
		if (already) {
			discovery.finish();
			return PairResult::Already;
		}
		if (candidates.size() > 1)
			throw pairing::Error("More than one controller is in pairing mode. Leave only one on.");
		if (candidates.size() == 1) {
			step(PairStep::Found);
			radio.pair(candidates[0]);
			discovery.finish();
			return PairResult::Paired;
		}
		if (GetTickCount64() > deadline)
			throw pairing::Error("No controller was found within 90 seconds.");
		Sleep(400);
	}
}

} // namespace rift_s
