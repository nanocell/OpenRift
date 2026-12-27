// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Oculus's service and SteamVR's driver registration.
 */
#include "rift_s_system.hpp"

#include "os/os_file.h"

#include "../../state_trackers/steamvr_drv/ovrd_theme.hpp"

#include <cjson/cJSON.h>
#include <shellapi.h>
#include <tlhelp32.h>
#include <winsvc.h>

#include <fstream>
#include <functional>
#include <iterator>
#include <memory>

namespace fs = std::filesystem;

namespace rift_s::system {
namespace {

constexpr wchar_t kService[] = L"OVRService";

struct ServiceCloser
{
	void
	operator()(SC_HANDLE handle) const
	{
		CloseServiceHandle(handle);
	}
};
using Service = std::unique_ptr<std::remove_pointer_t<SC_HANDLE>, ServiceCloser>;

Service
open_service(DWORD access)
{
	Service manager(OpenSCManagerW(nullptr, nullptr, SC_MANAGER_CONNECT));
	return Service(manager ? OpenServiceW(manager.get(), kService, access) : nullptr);
}

DWORD
service_state(SC_HANDLE service)
{
	SERVICE_STATUS status = {};
	return QueryServiceStatus(service, &status) ? status.dwCurrentState : 0;
}

//! How the service starts, SERVICE_NO_CHANGE if that cannot be read.
DWORD
service_start_type(SC_HANDLE service)
{
	DWORD size = 0;
	QueryServiceConfigW(service, nullptr, 0, &size);
	std::vector<uint64_t> buffer(size / sizeof(uint64_t) + 1);
	auto *config = reinterpret_cast<QUERY_SERVICE_CONFIGW *>(buffer.data());
	return size && QueryServiceConfigW(service, config, size, &size) ? config->dwStartType : SERVICE_NO_CHANGE;
}

//! Start or stop the service, also when it is still busy with the opposite.
int
change_service_state(SC_HANDLE service, bool on)
{
	const DWORD wanted = on ? SERVICE_RUNNING : SERVICE_STOPPED;
	const DWORD opposite = on ? SERVICE_STOPPED : SERVICE_RUNNING;
	const uint64_t deadline = GetTickCount64() + 40000; // The caller waits 45 seconds.
	while (GetTickCount64() < deadline) {
		const DWORD state = service_state(service);
		if (state == wanted && (on || !process_running(L"OVRServer_x64.exe")))
			return 0;
		if (state == opposite || (!on && state == SERVICE_PAUSED)) {
			SERVICE_STATUS status = {};
			const BOOL ok = on ? StartServiceW(service, 0, nullptr)
			                   : ControlService(service, SERVICE_CONTROL_STOP, &status);
			const DWORD error = ok ? ERROR_SUCCESS : GetLastError();
			// The state can change between the question and the request.
			if (!ok && error != ERROR_SERVICE_ALREADY_RUNNING && error != ERROR_SERVICE_NOT_ACTIVE &&
			    error != ERROR_SERVICE_CANNOT_ACCEPT_CTRL)
				return 4;
		}
		Sleep(100);
	}
	return 5;
}

fs::path
config_home()
{
	char config[1024];
	return os_file_config_home(config, sizeof(config)) ? fs::path(config) : fs::path();
}

//! How Oculus's service started before we changed it.
fs::path
start_type_file()
{
	return data_folder() / "oculus-service-start.txt";
}

using Json = std::unique_ptr<cJSON, decltype(&cJSON_Delete)>;

Json
read_json(const fs::path &path)
{
	std::ifstream file(path, std::ios::binary);
	std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
	return Json(cJSON_Parse(text.c_str()), cJSON_Delete);
}

std::vector<fs::path>
steamvr_paths(const char *kind)
{
	std::vector<fs::path> out;
	auto registry = read_json(config_home() / "openvr" / "openvrpaths.vrpath");
	const cJSON *entry = nullptr;
	cJSON_ArrayForEach(entry, cJSON_GetObjectItemCaseSensitive(registry.get(), kind))
	{
		if (cJSON_IsString(entry) && entry->valuestring[0])
			out.push_back(fs::u8path(entry->valuestring));
	}
	return out;
}

bool
same_folder(const fs::path &a, const fs::path &b)
{
	std::error_code error;
	return fs::equivalent(a, b, error) && !error;
}

//! A folder as one argument. A backslash before the closing quote would escape it.
std::wstring
quoted(const fs::path &folder)
{
	std::wstring text = folder.wstring();
	if (!text.empty() && text.back() == L'\\')
		text += L'\\';
	return L"\"" + text + L"\"";
}

//! Run a program and wait for it. Returns its exit code or -1.
int
run(const fs::path &program, const std::wstring &arguments)
{
	std::wstring command = L"\"" + program.wstring() + L"\" " + arguments;
	STARTUPINFOW startup = {};
	startup.cb = sizeof(startup);
	PROCESS_INFORMATION info = {};
	if (!CreateProcessW(program.c_str(), command.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr,
	                    program.parent_path().c_str(), &startup, &info))
		return -1;
	DWORD code = DWORD(-1);
	if (WaitForSingleObject(info.hProcess, 30000) == WAIT_OBJECT_0)
		GetExitCodeProcess(info.hProcess, &code);
	CloseHandle(info.hThread);
	CloseHandle(info.hProcess);
	return int(code);
}

/*!
 * Undoes what ovrd_theme_apply.hpp, ovrd_boundary.hpp and ovrd_driver.cpp set. What is removed gets SteamVR's default.
 * Returns whether anything changed.
 */
bool
clean_settings(cJSON *all)
{
	bool changed = false;
	auto item = [](cJSON *section, const char *key) { return cJSON_GetObjectItemCaseSensitive(section, key); };
	auto remove = [&](cJSON *section, const char *key) {
		if (item(section, key)) {
			cJSON_DeleteItemFromObjectCaseSensitive(section, key);
			changed = true;
		}
	};
	cJSON *steamvr = item(all, "steamvr"), *ours = item(all, "driver_monado"), *bounds = item(all, "collisionBounds");

	const cJSON *background = item(steamvr, "background");
	if (cJSON_IsString(background) && rift_s_theme_is_ours(rift_s_theme_from_utf8(background->valuestring)))
		for (const char *key : {"background", "backgroundCameraHeight", "backgroundDomeRadius", "backgroundUseDomeProjection"})
			remove(steamvr, key);
	// The driver switches SteamVR Home off together with the choice that it notes here.
	if (cJSON_IsString(item(ours, "theme")) && cJSON_IsFalse(item(steamvr, "enableHomeApp")))
		remove(steamvr, "enableHomeApp");
	remove(steamvr, "inHMDRoomSetupDebug");

	// 1 more than the strength of the boundary, and 256 more with the line on the floor.
	if (const cJSON *note = item(ours, "hiddenBoundary");
	    cJSON_IsNumber(note) && note->valueint > 0 && note->valueint <= 512 && bounds) {
		const int before = note->valueint - 1;
		if (cJSON *strength = item(bounds, "CollisionBoundsColorGammaA"); cJSON_IsNumber(strength) && strength->valueint == 0)
			cJSON_SetNumberValue(strength, double(before & 255));
		if (before >= 256 && cJSON_IsFalse(item(bounds, "CollisionBoundsGroundPerimeterOn")))
			cJSON_ReplaceItemInObjectCaseSensitive(bounds, "CollisionBoundsGroundPerimeterOn", cJSON_CreateTrue());
	}
	remove(all, "driver_monado");
	return changed;
}

fs::path
own_path()
{
	std::wstring path(32768, L'\0');
	path.resize(GetModuleFileNameW(nullptr, path.data(), DWORD(path.size())));
	return path;
}

//! Changes SteamVR's settings with @p change, which returns whether it changed anything. SteamVR has to be closed.
bool
edit_steamvr_settings(const std::function<bool(cJSON *)> &change, std::string &problem)
{
	for (const auto &folder : steamvr_paths("config")) {
		const auto path = folder / "steamvr.vrsettings";
		std::error_code error;
		if (!fs::exists(path, error))
			continue;
		auto settings = read_json(path);
		if (!cJSON_IsObject(settings.get())) {
			problem = "SteamVR's settings could not be read, so they were left as they are.";
			return false;
		}
		if (!change(settings.get()))
			continue;
		std::unique_ptr<char, decltype(&cJSON_free)> text(cJSON_Print(settings.get()), cJSON_free);
		const auto fresh = fs::path(path) += ".openrift";
		{
			std::ofstream file(fresh, std::ios::binary);
			file << (text ? text.get() : "");
			file.close();
			if (!text || !file) {
				fs::remove(fresh, error);
				problem = "SteamVR's settings could not be saved, so they were left as they are.";
				return false;
			}
		}
		if (!MoveFileExW(fresh.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
			fs::remove(fresh, error);
			problem = "SteamVR's settings could not be saved, so they were left as they are.";
			return false;
		}
	}
	return true;
}

//! Another copy of the driver may have set its picture. It would be gone from SteamVR together with that folder.
bool
move_background(cJSON *all, const fs::path &folder)
{
	cJSON *steamvr = cJSON_GetObjectItemCaseSensitive(all, "steamvr");
	const cJSON *background = cJSON_GetObjectItemCaseSensitive(steamvr, "background");
	if (!cJSON_IsString(background))
		return false;
	const auto before = rift_s_theme_from_utf8(background->valuestring);
	if (!rift_s_theme_is_ours(before) || before.parent_path().parent_path().filename() != "resources")
		return false; // The user's own.
	const auto picture = folder / "resources" / "backgrounds" / before.filename();
	std::error_code error;
	if (before == picture || !fs::exists(picture, error))
		return false;
	return cJSON_ReplaceItemInObjectCaseSensitive(steamvr, "background",
	                                              cJSON_CreateString(rift_s_theme_utf8(picture).c_str()));
}

} // namespace

fs::path
data_folder()
{
	const auto home = config_home();
	return home.empty() ? home : home / "monado";
}

bool
run_elevated(const std::wstring &arguments, unsigned long timeout_ms, int &code, std::string &problem)
{
	const auto program = own_path();
	SHELLEXECUTEINFOW execute = {};
	execute.cbSize = sizeof(execute);
	execute.fMask = SEE_MASK_NOCLOSEPROCESS | SEE_MASK_NOASYNC;
	execute.lpVerb = L"runas";
	execute.lpFile = program.c_str();
	execute.lpParameters = arguments.c_str();
	execute.nShow = SW_HIDE;
	if (!ShellExecuteExW(&execute) || !execute.hProcess) {
		problem = GetLastError() == ERROR_CANCELLED ? "Windows was not given permission, so nothing was changed."
		                                            : "Windows did not start the change.";
		return false;
	}
	DWORD result = DWORD(-1);
	if (WaitForSingleObject(execute.hProcess, timeout_ms) == WAIT_OBJECT_0)
		GetExitCodeProcess(execute.hProcess, &result);
	CloseHandle(execute.hProcess);
	code = int(result);
	return true;
}

bool
process_running(const wchar_t *name)
{
	HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
	if (snapshot == INVALID_HANDLE_VALUE)
		return false;
	PROCESSENTRY32W entry = {};
	entry.dwSize = sizeof(entry);
	bool found = false;
	for (BOOL more = Process32FirstW(snapshot, &entry); more && !found; more = Process32NextW(snapshot, &entry))
		found = _wcsicmp(entry.szExeFile, name) == 0;
	CloseHandle(snapshot);
	return found;
}

bool
steamvr_running()
{
	return process_running(L"vrserver.exe") || process_running(L"vrmonitor.exe") ||
	       process_running(L"vrcompositor.exe");
}

OculusService
oculus_service()
{
	if (process_running(L"OVRServer_x64.exe"))
		return OculusService::Running;
	auto service = open_service(SERVICE_QUERY_STATUS);
	if (!service)
		return OculusService::Missing;
	return service_state(service.get()) == SERVICE_STOPPED ? OculusService::Stopped : OculusService::Running;
}

bool
oculus_switched_off()
{
	std::error_code error;
	return fs::exists(start_type_file(), error);
}

int
switch_oculus_elevated(bool on, unsigned long start_type)
{
	auto service = open_service(SERVICE_QUERY_STATUS | SERVICE_QUERY_CONFIG | SERVICE_CHANGE_CONFIG |
	                            SERVICE_START | SERVICE_STOP);
	if (!service)
		return 2;
	const DWORD previous = service_start_type(service.get());
	if (!ChangeServiceConfigW(service.get(), SERVICE_NO_CHANGE, on ? start_type : SERVICE_DEMAND_START,
	                          SERVICE_NO_CHANGE, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr))
		return 3;
	const int result = change_service_state(service.get(), on);
	// Oculus stays in use then, so it has to start with Windows as before.
	if (result != 0 && !on && previous != SERVICE_NO_CHANGE)
		ChangeServiceConfigW(service.get(), SERVICE_NO_CHANGE, previous, SERVICE_NO_CHANGE, nullptr, nullptr,
		                     nullptr, nullptr, nullptr, nullptr, nullptr);
	return result;
}

bool
switch_oculus(bool on, std::string &problem)
{
	auto service = open_service(SERVICE_QUERY_CONFIG | SERVICE_QUERY_STATUS);
	if (!service) {
		const bool missing = GetLastError() == ERROR_SERVICE_DOES_NOT_EXIST;
		if (!on && missing)
			return true; // Nothing to stop.
		problem = missing ? "The Oculus software is not installed." : "Windows did not show the Oculus service.";
		return false;
	}

	DWORD start_type = SERVICE_AUTO_START;
	bool remembered_now = false;
	std::error_code error;
	if (on) {
		std::ifstream(start_type_file()) >> start_type;
		if (start_type != SERVICE_AUTO_START && start_type != SERVICE_DEMAND_START)
			start_type = SERVICE_AUTO_START;
	} else {
		const DWORD current = service_start_type(service.get());
		// Switching off twice must not overwrite what Oculus had set.
		if (current != SERVICE_NO_CHANGE && !fs::exists(start_type_file(), error)) {
			fs::create_directories(start_type_file().parent_path(), error);
			std::ofstream(start_type_file()) << current;
			remembered_now = true;
		}
		if (current == SERVICE_DEMAND_START && oculus_service() == OculusService::Stopped)
			return true; // Already off, so there is no need for permission.
	}
	// After a failure Oculus may be set up differently before the next try.
	auto forget = [&] {
		if (remembered_now)
			fs::remove(start_type_file(), error);
	};

	int code = -1;
	if (!run_elevated((on ? L"--oculus-on " : L"--oculus-off ") + std::to_wstring(start_type), 45000, code,
	                  problem)) {
		forget();
		return false;
	}
	if (code != 0) {
		problem = std::string("The Oculus service could not be ") + (on ? "started" : "stopped") + " (code " +
		          std::to_string(code) + ").";
		forget();
		return false;
	}
	if (on)
		fs::remove(start_type_file(), error);
	return true;
}

fs::path
steamvr_folder()
{
	std::error_code error;
	for (const auto &path : steamvr_paths("runtime"))
		if (fs::exists(path / "bin" / "win64" / "vrpathreg.exe", error))
			return path;
	return {};
}

std::vector<fs::path>
registered_drivers()
{
	return steamvr_paths("external_drivers");
}

fs::path
driver_folder()
{
	const auto folder = own_path().parent_path();
	return folder.filename() == "win64" && folder.parent_path().filename() == "bin" ? folder.parent_path().parent_path()
	                                                                                : folder;
}

bool
is_registered(const fs::path &folder)
{
	for (const auto &path : registered_drivers())
		if (same_folder(path, folder))
			return true;
	return false;
}

bool
register_driver(bool on, std::string &problem, const fs::path &folder)
{
	const auto steamvr = steamvr_folder();
	if (steamvr.empty()) {
		problem = "SteamVR was not found. Start SteamVR once, close it and try again.";
		return false;
	}
	std::error_code error;
	if (on && !fs::exists(folder / "bin" / "win64" / "driver_monado.dll", error)) {
		problem = "The driver files are missing next to this program.";
		return false;
	}
	const auto tool = steamvr / "bin" / "win64" / "vrpathreg.exe";
	// Older copies of this driver would be loaded instead of or next to this one.
	for (const auto &path : registered_drivers()) {
		const bool ours = same_folder(path, folder);
		if ((ours && !on) || (!ours && fs::exists(path / "bin" / "win64" / "driver_monado.dll", error)))
			run(tool, L"removedriver " + quoted(path));
	}
	if (on && !is_registered(folder))
		run(tool, L"adddriver " + quoted(folder));
	// Its exit code says little, so look at the result.
	if (is_registered(folder) != on) {
		problem = "SteamVR's driver list did not change.";
		return false;
	}
	return true;
}

bool
forget_driver(const fs::path &folder, std::string &problem)
{
	const auto steamvr = steamvr_folder();
	if (is_registered(folder) && !steamvr.empty())
		run(steamvr / "bin" / "win64" / "vrpathreg.exe", L"removedriver " + quoted(folder));
	if (is_registered(folder)) {
		problem = "SteamVR's driver list did not change.";
		return false;
	}
	return true;
}

bool
clean_steamvr_settings(std::string &problem)
{
	return edit_steamvr_settings(clean_settings, problem);
}

bool
follow_background(const fs::path &folder, std::string &problem)
{
	return edit_steamvr_settings([&](cJSON *all) { return move_background(all, folder); }, problem);
}

bool
use_open_driver(std::string &problem, const fs::path &folder)
{
	if (steamvr_running()) {
		problem = "Close SteamVR first.";
		return false;
	}
	const bool was_registered = is_registered(folder);
	// Registering can be undone without any rights, so it goes first.
	if (!register_driver(true, problem, folder))
		return false;
	if (!switch_oculus(false, problem)) {
		std::string ignored;
		if (!was_registered)
			forget_driver(folder, ignored);
		problem += "\nThe Oculus service was left as it was.";
		return false;
	}
	// If this fails, the driver sets the picture itself once the other folder is gone.
	std::string ignored;
	follow_background(folder, ignored);
	return true;
}

bool
use_oculus(std::string &problem)
{
	if (steamvr_running()) {
		problem = "Close SteamVR first.";
		return false;
	}
	std::string first, second;
	const bool removed = register_driver(false, first), started = switch_oculus(true, second);
	problem = first + (first.empty() || second.empty() ? "" : "\n") + second;
	return removed && started;
}

bool
blocked_by_safe_mode()
{
	for (const auto &path : steamvr_paths("config")) {
		auto settings = read_json(path / "steamvr.vrsettings");
		auto *driver = cJSON_GetObjectItemCaseSensitive(settings.get(), "driver_monado");
		if (cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(driver, "blocked_by_safe_mode")))
			return true;
	}
	return false;
}

} // namespace rift_s::system
