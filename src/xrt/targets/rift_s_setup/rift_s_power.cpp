// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Windows' power saving for the USB controller that the headset is plugged into.
 */
#include "rift_s_power.hpp"

#include "rift_s_system.hpp"

typedef unsigned char byte; // os_time.h hides the one of windows.h, WMI needs it.
#include <objbase.h>
#include <initguid.h>
#include <cfgmgr32.h>
#include <powrprof.h>
#include <setupapi.h>
#include <wbemidl.h>
#include <wrl/client.h>

#include <algorithm>
#include <cwctype>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

namespace fs = std::filesystem;
using Microsoft::WRL::ComPtr;

namespace rift_s::power {
namespace {

constexpr GUID kUsbSettings = {0x2a737441, 0x1930, 0x4402, {0x8d, 0x77, 0xb2, 0xbe, 0xbb, 0xa3, 0x08, 0xa3}};
constexpr GUID kLinkPower = {0xd4e98f31, 0x5ffe, 0x4ce1, {0xbe, 0x31, 0x1b, 0x38, 0xb3, 0x84, 0xc0, 0x09}};
constexpr GUID kSelectiveSuspend = {0x48e6b7a6, 0x50f5, 0x4782, {0xa5, 0xd4, 0x53, 0xbb, 0x8f, 0x07, 0xe2, 0x26}};

std::wstring
upper(std::wstring text)
{
	for (auto &c : text)
		c = wchar_t(std::towupper(c));
	return text;
}

/*
 *
 * Power plans.
 *
 */

std::vector<GUID>
power_plans()
{
	std::vector<GUID> plans;
	GUID plan;
	for (ULONG i = 0;; i++) {
		DWORD size = sizeof(plan);
		if (PowerEnumerate(nullptr, nullptr, nullptr, ACCESS_SCHEME, i, reinterpret_cast<UCHAR *>(&plan), &size) !=
		    ERROR_SUCCESS)
			return plans;
		plans.push_back(plan);
	}
}

std::optional<PlanSetting>
read_plan(const GUID &plan, const GUID &setting)
{
	DWORD ac = 0, dc = 0;
	if (PowerReadACValueIndex(nullptr, &plan, &kUsbSettings, &setting, &ac) != ERROR_SUCCESS ||
	    PowerReadDCValueIndex(nullptr, &plan, &kUsbSettings, &setting, &dc) != ERROR_SUCCESS)
		return {};
	return PlanSetting{ac, dc};
}

bool
write_plan(const GUID &plan, const GUID &setting, const PlanSetting &value)
{
	return PowerWriteACValueIndex(nullptr, &plan, &kUsbSettings, &setting, value.plugged_in) == ERROR_SUCCESS &&
	       PowerWriteDCValueIndex(nullptr, &plan, &kUsbSettings, &setting, value.on_battery) == ERROR_SUCCESS;
}

//! Windows only looks at changed values when a plan is activated.
bool
reload_active_plan()
{
	GUID *active = nullptr;
	if (PowerGetActiveScheme(nullptr, &active) != ERROR_SUCCESS)
		return false;
	const bool ok = PowerSetActiveScheme(nullptr, active) == ERROR_SUCCESS;
	LocalFree(active);
	return ok;
}

/*
 *
 * Devices.
 *
 */

std::wstring
instance_id(DEVINST node)
{
	wchar_t id[MAX_DEVICE_ID_LEN] = {};
	return CM_Get_Device_IDW(node, id, MAX_DEVICE_ID_LEN, 0) == CR_SUCCESS ? upper(id) : L"";
}

std::wstring
device_name(DEVINST node)
{
	for (ULONG property : {CM_DRP_FRIENDLYNAME, CM_DRP_DEVICEDESC}) {
		wchar_t text[256] = {};
		ULONG size = sizeof(text) - sizeof(wchar_t);
		if (CM_Get_DevNode_Registry_PropertyW(node, property, nullptr, text, &size, 0) == CR_SUCCESS && text[0])
			return text;
	}
	return L"USB device";
}

//! Fills in the headset's devices and everything up to the controller.
void
find_devices(Status &status)
{
	HDEVINFO set = SetupDiGetClassDevsW(nullptr, L"USB", nullptr, DIGCF_PRESENT | DIGCF_ALLCLASSES);
	if (set == INVALID_HANDLE_VALUE)
		return;
	SP_DEVINFO_DATA info = {};
	info.cbSize = sizeof(info);
	for (DWORD i = 0; SetupDiEnumDeviceInfo(set, i, &info); i++) {
		const std::wstring id = instance_id(info.DevInst);
		// How Windows lists a port in "Link in Compliance Mode". It can be any device's.
		status.failed_link |= id.rfind(L"USB\\VID_0000&PID_0008", 0) == 0;
		if (id.rfind(L"USB\\VID_2833&PID_", 0) != 0)
			continue;
		// Other headsets of this maker have other numbers.
		const std::wstring product = id.substr(17, 4);
		if (product != L"0051" && product != L"2051" && product != L"2052" && product != L"4051")
			continue;
		status.headset = true;
		status.usb3 |= product == L"2051";
		status.main_part |= product == L"0051";
		status.usb2_hub |= product == L"2052";
		status.cameras |= product == L"4051";

		// The USB 2 and USB 3 half can be on different hubs, so walk up from each part.
		DEVINST node = info.DevInst;
		for (int depth = 0; depth < 12; depth++) {
			const std::wstring instance = instance_id(node);
			const bool controller = instance.rfind(L"USB\\", 0) != 0;
			const bool known = std::any_of(status.devices.begin(), status.devices.end(),
			                               [&](const Device &d) { return d.instance == instance; });
			if (!known)
				status.devices.push_back({instance, device_name(node), {}});
			if (controller) {
				status.controller = device_name(node);
				break;
			}
			if (CM_Get_Parent(&node, node, 0) != CR_SUCCESS)
				break;
		}
	}
	SetupDiDestroyDeviceInfoList(set);
}

/*
 *
 * "Allow the computer to turn off this device to save power" in the Device Manager.
 *
 */

struct Text
{
	BSTR value;

	explicit Text(const wchar_t *text) : value(SysAllocString(text)) {}
	Text(const Text &) = delete;
	Text &
	operator=(const Text &) = delete;
	~Text()
	{
		SysFreeString(value);
	}
};

class SwitchOff
{
	bool com = false;
	ComPtr<IWbemServices> services;

public:
	SwitchOff()
	{
		com = SUCCEEDED(CoInitializeEx(nullptr, COINIT_MULTITHREADED));
		ComPtr<IWbemLocator> locator;
		if (FAILED(CoCreateInstance(CLSID_WbemLocator, nullptr, CLSCTX_INPROC_SERVER, IID_IWbemLocator,
		                            reinterpret_cast<void **>(locator.GetAddressOf()))))
			return;
		Text space(L"ROOT\\WMI");
		if (FAILED(locator->ConnectServer(space.value, nullptr, nullptr, nullptr, WBEM_FLAG_CONNECT_USE_MAX_WAIT,
		                                  nullptr, nullptr, services.GetAddressOf())))
			return;
		CoSetProxyBlanket(services.Get(), RPC_C_AUTHN_WINNT, RPC_C_AUTHZ_NONE, nullptr, RPC_C_AUTHN_LEVEL_CALL,
		                  RPC_C_IMP_LEVEL_IMPERSONATE, nullptr, EOAC_NONE);
	}
	SwitchOff(const SwitchOff &) = delete;
	SwitchOff &
	operator=(const SwitchOff &) = delete;
	~SwitchOff()
	{
		services.Reset();
		if (com)
			CoUninitialize();
	}

	/*!
	 * Calls func(instance, allowed) for every device with this setting. If func changes allowed, that is written.
	 * Returns false if the list could not be read to its end or a change failed.
	 */
	template <typename Func>
	bool
	for_each(Func func)
	{
		if (!services)
			return false;
		ComPtr<IEnumWbemClassObject> list;
		Text name(L"MSPower_DeviceEnable");
		if (FAILED(services->CreateInstanceEnum(name.value, WBEM_FLAG_FORWARD_ONLY | WBEM_FLAG_RETURN_IMMEDIATELY,
		                                        nullptr, list.GetAddressOf())))
			return false;
		bool ok = true;
		while (true) {
			ComPtr<IWbemClassObject> object;
			ULONG count = 0;
			const HRESULT result = list->Next(5000, 1, object.GetAddressOf(), &count);
			if (result == WBEM_S_FALSE)
				return ok;
			if (result != WBEM_S_NO_ERROR || count == 0)
				return false;
			VARIANT instance, enable;
			VariantInit(&instance);
			VariantInit(&enable);
			if (SUCCEEDED(object->Get(L"InstanceName", 0, &instance, nullptr, nullptr)) &&
			    instance.vt == VT_BSTR && instance.bstrVal != nullptr &&
			    SUCCEEDED(object->Get(L"Enable", 0, &enable, nullptr, nullptr)) && enable.vt == VT_BOOL) {
				// WMI adds a number to the device instance ID.
				std::wstring id = upper(instance.bstrVal);
				id.resize(std::min(id.size(), id.rfind(L'_')));
				const bool before = enable.boolVal != VARIANT_FALSE;
				bool allowed = before;
				func(id, allowed);
				if (allowed != before) {
					enable.boolVal = allowed ? VARIANT_TRUE : VARIANT_FALSE;
					ok &= SUCCEEDED(object->Put(L"Enable", 0, &enable, 0)) &&
					      SUCCEEDED(services->PutInstance(object.Get(), WBEM_FLAG_UPDATE_ONLY, nullptr,
					                                      nullptr));
				}
			}
			VariantClear(&instance);
			VariantClear(&enable);
		}
	}
};

/*
 *
 * The values from before the first change.
 *
 */

struct Backup
{
	struct Plan
	{
		std::wstring plan, setting;
		PlanSetting value;
	};
	std::vector<Plan> plans;
	std::map<std::wstring, bool> devices;

	bool
	load(const fs::path &path)
	{
		std::wifstream file(path);
		std::wstring line;
		while (std::getline(file, line)) {
			std::wistringstream words(line);
			std::wstring kind;
			words >> kind;
			if (kind == L"plan") {
				Plan plan;
				if (words >> plan.plan >> plan.setting >> plan.value.plugged_in >> plan.value.on_battery)
					plans.push_back(plan);
			} else if (kind == L"device") {
				int allowed;
				std::wstring id;
				if (words >> allowed && std::getline(words >> std::ws, id))
					devices[id] = allowed != 0;
			}
		}
		return !plans.empty() || !devices.empty();
	}

	bool
	save(const fs::path &path) const
	{
		std::wofstream file(path, std::ios::trunc);
		for (const auto &p : plans)
			file << L"plan " << p.plan << L' ' << p.setting << L' ' << p.value.plugged_in << L' '
			     << p.value.on_battery << L'\n';
		for (const auto &[id, allowed] : devices)
			file << L"device " << (allowed ? 1 : 0) << L' ' << id << L'\n';
		file.close();
		return !file.fail();
	}
};

std::wstring
guid_text(const GUID &guid)
{
	wchar_t text[40] = {};
	StringFromGUID2(guid, text, 40);
	return text;
}

fs::path
backup_path()
{
	const fs::path folder = system::data_folder();
	return folder.empty() ? fs::path() : folder / "usb-power-before.txt";
}

enum ChangeResult
{
	Done = 0,
	NoBackup = 2,
	BackupFailed = 3,
	PlanFailed = 4,
	DeviceFailed = 5,
};

int
turn_off(const fs::path &path)
{
	Backup backup;
	backup.load(path);

	Status status;
	find_devices(status);
	const auto plans = power_plans();
	for (const GUID &plan : plans) {
		for (const GUID *setting : {&kLinkPower, &kSelectiveSuspend}) {
			const auto value = read_plan(plan, *setting);
			const bool known = std::any_of(backup.plans.begin(), backup.plans.end(), [&](const Backup::Plan &p) {
				return p.plan == guid_text(plan) && p.setting == guid_text(*setting);
			});
			if (value && !known)
				backup.plans.push_back({guid_text(plan), guid_text(*setting), *value});
		}
	}
	auto ours = [&](const std::wstring &id) {
		return std::any_of(status.devices.begin(), status.devices.end(),
		                   [&](const Device &d) { return d.instance == id; });
	};
	SwitchOff switch_off;
	const bool complete = switch_off.for_each([&](const std::wstring &id, bool &allowed) {
		if (ours(id))
			backup.devices.emplace(id, allowed); // Keeps the first value.
	});
	if (!complete || !backup.save(path))
		return BackupFailed;

	bool plans_ok = !plans.empty();
	for (const GUID &plan : plans)
		for (const GUID *setting : {&kLinkPower, &kSelectiveSuspend})
			if (read_plan(plan, *setting))
				plans_ok &= write_plan(plan, *setting, {0, 0});
	plans_ok &= reload_active_plan();
	const bool devices_ok = switch_off.for_each([&](const std::wstring &id, bool &allowed) {
		if (ours(id))
			allowed = false;
	});
	return !plans_ok ? PlanFailed : !devices_ok ? DeviceFailed : Done;
}

int
restore(const fs::path &path)
{
	Backup backup;
	if (!backup.load(path))
		return NoBackup;

	bool plans_ok = true;
	for (const GUID &plan : power_plans())
		for (const GUID *setting : {&kLinkPower, &kSelectiveSuspend})
			for (const auto &saved : backup.plans)
				if (saved.plan == guid_text(plan) && saved.setting == guid_text(*setting))
					plans_ok &= write_plan(plan, *setting, saved.value);
	plans_ok &= reload_active_plan();
	SwitchOff switch_off;
	const bool devices_ok = switch_off.for_each([&](const std::wstring &id, bool &allowed) {
		const auto saved = backup.devices.find(id);
		if (saved != backup.devices.end())
			allowed = saved->second;
	});
	return !plans_ok ? PlanFailed : !devices_ok ? DeviceFailed : Done;
}

} // namespace

bool
Status::all_off() const
{
	return (!link || link->off()) && (!suspend || suspend->off()) &&
	       std::none_of(devices.begin(), devices.end(),
	                    [](const Device &d) { return d.may_switch_off.value_or(false); });
}

Status
read_status(bool permissions)
{
	Status status;
	find_devices(status);
	GUID *active = nullptr;
	if (PowerGetActiveScheme(nullptr, &active) == ERROR_SUCCESS) {
		status.link = read_plan(*active, kLinkPower);
		status.suspend = read_plan(*active, kSelectiveSuspend);
		for (const GUID &plan : power_plans()) {
			if (IsEqualGUID(plan, *active))
				continue;
			for (const GUID *setting : {&kLinkPower, &kSelectiveSuspend}) {
				const auto value = read_plan(plan, *setting);
				status.other_plans |= value && !value->off();
			}
		}
		LocalFree(active);
	}
	if (status.headset && permissions) {
		SwitchOff().for_each([&](const std::wstring &id, bool &allowed) {
			for (auto &device : status.devices)
				if (device.instance == id)
					device.may_switch_off = allowed;
		});
	}
	return status;
}

const char *
link_power_name(unsigned long value)
{
	switch (value) {
	case 0: return "off";
	case 1: return "minimum";
	case 2: return "moderate";
	case 3: return "maximum";
	default: return "unknown";
	}
}

bool
can_restore()
{
	std::error_code error;
	const auto path = backup_path();
	return !path.empty() && fs::exists(path, error);
}

bool
change(bool restore, std::string &problem)
{
	const auto path = backup_path();
	std::error_code error;
	if (path.empty()) {
		problem = "Windows did not say where to keep the old settings, so nothing was changed.";
		return false;
	}
	fs::create_directories(path.parent_path(), error);
	int code = -1;
	if (!system::run_elevated((restore ? L"--usb-power-restore \"" : L"--usb-power-off \"") + path.wstring() + L"\"",
	                          30000, code, problem))
		return false;
	switch (code) {
	case Done:
		if (restore)
			fs::remove(path, error);
		return true;
	case NoBackup: problem = "There are no earlier settings to put back."; break;
	case BackupFailed: problem = "The old settings could not be saved, so nothing was changed."; break;
	case PlanFailed: problem = "Windows did not accept all changes to the power plans."; break;
	case DeviceFailed: problem = "Windows did not accept the change for all USB devices."; break;
	default: problem = "The change failed (code " + std::to_string(code) + ")."; break;
	}
	return false;
}

int
change_elevated(bool put_back, const std::wstring &backup)
{
	return put_back ? restore(backup) : turn_off(backup);
}

} // namespace rift_s::power
