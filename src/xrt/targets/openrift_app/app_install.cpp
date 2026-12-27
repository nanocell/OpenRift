// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Installs OpenRift for the current user, and removes it.
 */
#include "app_install.hpp"
#include "app_update.hpp"

#include "rift_s_power.hpp"
#include "rift_s_system.hpp"

#include <objbase.h>
#include <shlobj.h>
#include <wrl/client.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <set>
#include <stdexcept>
#include <vector>

namespace openrift::install {

namespace {

using std::runtime_error;
namespace sys = rift_s::system;
namespace power = rift_s::power;

constexpr int kPayload = 3; //!< The number of the zip file among this program's resources, see app.rc.in for the others.
constexpr wchar_t kEntry[] = L"Software\\Microsoft\\Windows\\CurrentVersion\\Uninstall\\OpenRift";
constexpr wchar_t kCopyName[] = L"OpenRift-uninstall-";

fs::path
own_path()
{
	std::wstring path(32768, L'\0');
	path.resize(GetModuleFileNameW(nullptr, path.data(), DWORD(path.size())));
	return path;
}

fs::path
from_environment(const wchar_t *name)
{
	const wchar_t *value = _wgetenv(name);
	return value ? fs::path(value) : fs::path();
}

fs::path
shortcut_path()
{
	const auto roaming = from_environment(L"APPDATA");
	return roaming.empty() ? roaming : roaming / "Microsoft" / "Windows" / "Start Menu" / "Programs" / "OpenRift.lnk";
}

bool
same(const fs::path &a, const fs::path &b)
{
	std::error_code error;
	return fs::equivalent(a, b, error) && !error;
}

//! For the user. The window shows UTF-8.
std::string
shown(const fs::path &path)
{
	const auto text = path.u8string();
	return {text.begin(), text.end()};
}

std::wstring
quoted(const fs::path &path)
{
	return L"\"" + path.wstring() + L"\"";
}

void
launch(const fs::path &program, const std::wstring &arguments, const fs::path &folder, DWORD flags, const char *problem)
{
	std::wstring command = quoted(program) + (arguments.empty() ? L"" : L" " + arguments);
	STARTUPINFOW startup = {};
	startup.cb = sizeof(startup);
	PROCESS_INFORMATION info = {};
	if (!CreateProcessW(program.c_str(), command.data(), nullptr, nullptr, FALSE, flags, nullptr, folder.c_str(), &startup,
	                    &info))
		throw runtime_error(problem);
	CloseHandle(info.hThread);
	CloseHandle(info.hProcess);
}

//! The app may be open while its folder is replaced or removed.
void
close_app(const fs::path &folder)
{
	const HWND window = FindWindowW(kAppWindow, nullptr);
	DWORD id = 0;
	if (!window || !GetWindowThreadProcessId(window, &id))
		return;
	const HANDLE process = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION | SYNCHRONIZE, FALSE, id);
	if (!process)
		return;
	std::wstring path(32768, L'\0');
	DWORD size = DWORD(path.size());
	path.resize(QueryFullProcessImageNameW(process, 0, path.data(), &size) ? size : 0);
	bool closed = true;
	if (same(fs::path(path).parent_path(), folder)) {
		PostMessageW(window, WM_CLOSE, 0, 0);
		closed = WaitForSingleObject(process, 30000) == WAIT_OBJECT_0;
	}
	CloseHandle(process);
	if (!closed)
		throw runtime_error("OpenRift is still busy. Close it first.");
}

void
make_shortcut(const fs::path &folder)
{
	const auto path = shortcut_path();
	std::error_code error;
	fs::create_directories(path.parent_path(), error);
	const HRESULT com = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
	bool ok = false;
	{
		Microsoft::WRL::ComPtr<IShellLinkW> link;
		Microsoft::WRL::ComPtr<IPersistFile> file;
		ok = !path.empty() &&
		     SUCCEEDED(CoCreateInstance(CLSID_ShellLink, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(link.GetAddressOf()))) &&
		     SUCCEEDED(link->SetPath((folder / "OpenRift.exe").c_str())) &&
		     SUCCEEDED(link->SetWorkingDirectory(folder.c_str())) &&
		     SUCCEEDED(link->SetDescription(L"The open driver for the Rift S")) && SUCCEEDED(link.As(&file)) &&
		     SUCCEEDED(file->Save(path.c_str(), TRUE));
	}
	if (SUCCEEDED(com))
		CoUninitialize();
	if (!ok)
		throw runtime_error("The Start menu entry could not be made.");
}

//! The driver folder in this program, unpacked and checked.
fs::path
unpack_payload(const fs::path &into)
{
	const HRSRC resource = FindResourceW(nullptr, MAKEINTRESOURCEW(kPayload), MAKEINTRESOURCEW(10) /* RT_RCDATA */);
	const HGLOBAL loaded = resource ? LoadResource(nullptr, resource) : nullptr;
	const void *data = loaded ? LockResource(loaded) : nullptr;
	if (!data)
		throw runtime_error("This program has no driver in it. Download OpenRift-Setup.exe again from "
		                    "github.com/nanocell/OpenRift.");
	fs::remove_all(into);
	const auto folder = into / "driver", zip = into / "driver.zip";
	fs::create_directories(folder);
	std::ofstream file(zip, std::ios::binary);
	file.write(static_cast<const char *>(data), std::streamsize(SizeofResource(nullptr, resource)));
	file.close();
	if (!file)
		throw runtime_error("The files could not be unpacked. Is there enough space on the disk?");
	const auto driver = update::unpack_driver(zip, folder);
	update::verify(driver);
	return driver;
}

} // namespace

bool
has_payload()
{
	return FindResourceW(nullptr, MAKEINTRESOURCEW(kPayload), MAKEINTRESOURCEW(10)) != nullptr;
}

void
make_setup(const fs::path &zip, const fs::path &out)
{
	std::ifstream file(zip, std::ios::binary);
	std::vector<char> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
	if (data.empty())
		throw runtime_error("The zip file could not be read.");
	fs::copy_file(own_path(), out, fs::copy_options::overwrite_existing);
	const HANDLE update = BeginUpdateResourceW(out.c_str(), FALSE);
	const bool added = update && UpdateResourceW(update, MAKEINTRESOURCEW(10), MAKEINTRESOURCEW(kPayload),
	                                             MAKELANGID(LANG_NEUTRAL, SUBLANG_NEUTRAL), data.data(), DWORD(data.size()));
	if (!update || !EndUpdateResourceW(update, !added) || !added)
		throw runtime_error("The zip file could not be put into the program.");
}

fs::path
target_folder()
{
	const auto local = from_environment(L"LOCALAPPDATA");
	if (local.empty())
		throw runtime_error("Windows did not say where your programs are.");
	return local / "Programs" / "OpenRift";
}

fs::path
installed_folder()
{
	wchar_t folder[32768] = {};
	DWORD size = sizeof(folder);
	return RegGetValueW(HKEY_CURRENT_USER, kEntry, L"InstallLocation", RRF_RT_REG_SZ, nullptr, folder, &size) ==
	               ERROR_SUCCESS
	           ? fs::path(folder)
	           : fs::path();
}

bool
is_installed(const fs::path &folder)
{
	const auto known = installed_folder();
	return !known.empty() && same(known, folder);
}

void
write_entry(const fs::path &folder)
{
	uintmax_t bytes = 0;
	std::error_code error;
	for (const auto &entry : fs::recursive_directory_iterator(folder, error))
		if (entry.is_regular_file(error))
			bytes += entry.file_size(error);
	const auto version = update::version_of(folder);
	const std::string text = version ? version->text() : "";
	const auto app = folder / "OpenRift.exe";

	HKEY key = nullptr;
	LSTATUS error_code =
	    RegCreateKeyExW(HKEY_CURRENT_USER, kEntry, 0, nullptr, 0, KEY_SET_VALUE, nullptr, &key, nullptr);
	auto set = [&](const wchar_t *name, DWORD type, const void *value, size_t size) {
		if (error_code == ERROR_SUCCESS)
			error_code = RegSetValueExW(key, name, 0, type, static_cast<const BYTE *>(value), DWORD(size));
	};
	auto words = [&](const wchar_t *name, const std::wstring &value) {
		set(name, REG_SZ, value.c_str(), (value.size() + 1) * sizeof(wchar_t));
	};
	auto number = [&](const wchar_t *name, DWORD value) { set(name, REG_DWORD, &value, sizeof(value)); };
	words(L"DisplayName", L"OpenRift");
	words(L"DisplayVersion", std::wstring(text.begin(), text.end()));
	words(L"Publisher", L"Van Aarde Krynauw");
	words(L"URLInfoAbout", L"https://github.com/nanocell/OpenRift");
	words(L"URLUpdateInfo", L"https://github.com/nanocell/OpenRift/releases");
	words(L"DisplayIcon", app.wstring());
	words(L"InstallLocation", folder.wstring());
	words(L"UninstallString", quoted(app) + L" --uninstall");
	number(L"NoModify", 1);
	number(L"NoRepair", 1);
	number(L"EstimatedSize", DWORD(bytes / 1024));
	if (key)
		RegCloseKey(key);
	if (error_code != ERROR_SUCCESS)
		throw runtime_error("The entry in Windows' list of apps could not be made (error " + std::to_string(error_code) + ").");
}

void
install(bool use)
{
	const auto target = target_folder();
	if (const auto users = update::in_use(target); !users.empty())
		throw runtime_error("Close " + users + " first.");
	const auto work = update::work_folder(), into = work / "setup";
	try {
		const auto fresh = unpack_payload(into);
		close_app(target);
		update::replace_files(fresh, target, work / "old");
	} catch (const fs::filesystem_error &) {
		std::error_code error;
		fs::remove_all(into, error);
		throw runtime_error("The files could not be written. Is there enough space on the disk?");
	} catch (const std::exception &) {
		std::error_code error;
		fs::remove_all(into, error);
		throw;
	}
	std::error_code error;
	fs::remove_all(into, error);

	// The files are there now. What does not work from here on can be done again in the app or by installing again.
	const auto version = update::version_of(target);
	std::string words = "ok\nOpenRift " + (version ? version->text() : "") + " is installed.";
	try {
		write_entry(target);
		make_shortcut(target);
	} catch (const std::exception &problem) {
		words += std::string("\n") + problem.what();
	}
	std::string problem;
	if (use && !sys::use_open_driver(problem, target))
		words += "\nSteamVR does not use the open driver yet. " + problem;
	update::leave_result(words);
}

void
start_app(const fs::path &folder)
{
	launch(folder / "OpenRift.exe", L"", folder, 0, "OpenRift is installed, but it did not start.");
}

void
start_uninstaller(const fs::path &folder)
{
	try {
		const auto place = fs::temp_directory_path() / (kCopyName + std::to_wstring(GetCurrentProcessId()));
		fs::create_directories(place);
		const auto copy = place / "OpenRift.exe";
		fs::copy_file(own_path(), copy, fs::copy_options::overwrite_existing);
		launch(copy, L"--uninstall-from " + quoted(folder), place, 0, "The uninstaller did not start.");
	} catch (const fs::filesystem_error &) {
		throw runtime_error("The uninstaller did not start.");
	}
}

bool
other_copy_in_use(const fs::path &folder)
{
	std::error_code error;
	for (const auto &path : sys::registered_drivers())
		if (!same(path, folder) && fs::exists(path / "bin" / "win64" / "driver_monado.dll", error))
			return true;
	return false;
}

bool
remove_files(const fs::path &folder)
{
	auto files = update::files_of(folder);
	files.push_back("files.sha256"); // It lists the others.
	std::set<fs::path> folders;
	bool all = true;
	for (const auto &path : files) {
		std::error_code error;
		// A program that has just ended can be held for a moment.
		for (int i = 0; i < 30; i++) {
			fs::remove(folder / path, error);
			if (!error)
				break;
			Sleep(100);
		}
		all = all && !error;
		for (auto parent = path.parent_path(); !parent.empty(); parent = parent.parent_path())
			folders.insert(parent);
	}
	// The deepest first. Those that still have something in them stay.
	std::error_code error;
	for (auto i = folders.rbegin(); i != folders.rend(); ++i)
		RemoveDirectoryW((folder / *i).c_str());
	RemoveDirectoryW(folder.c_str());
	return all;
}

std::string
uninstall(const fs::path &folder, const Remove &what)
{
	if (!is_installed(folder))
		throw runtime_error("OpenRift is not installed there.");
	if (const auto users = update::in_use(folder); !users.empty())
		throw runtime_error("Close " + users + " first.");
	close_app(folder);
	const bool other = other_copy_in_use(folder);
	std::string problem;
	// Windows asks for permission for these two, so they come while everything is still there.
	if (what.power && !power::change(true, problem))
		throw runtime_error(problem + "\nNothing was removed. Switch that off here to go on without it.");
	if (what.oculus && !other && !sys::switch_oculus(true, problem))
		throw runtime_error(problem + "\nNothing was removed. Switch that off here to go on without it.");
	if (!sys::forget_driver(folder, problem))
		throw runtime_error(problem + "\nNothing was removed.");

	std::string left;
	auto remark = [&](const std::string &text) { left += (left.empty() ? "" : "\n") + text; };
	if (!other && !sys::clean_steamvr_settings(problem))
		remark(problem);
	if (!remove_files(folder))
		remark("Some files could not be deleted. They are in " + shown(folder) + ".");
	std::error_code error;
	fs::remove(shortcut_path(), error);
	if (error)
		remark("The Start menu entry could not be deleted.");
	RegDeleteTreeW(HKEY_CURRENT_USER, kEntry);
	fs::remove_all(what.data ? sys::data_folder() : update::work_folder(), error);
	if (error && what.data)
		remark("Not all of your OpenRift data could be deleted. It is in " + shown(sys::data_folder()) + ".");
	return left;
}

void
clean_up_after_exit()
{
	const auto place = own_path().parent_path();
	if (place.filename().wstring().rfind(kCopyName, 0) != 0)
		return;
	wchar_t system[MAX_PATH] = {};
	GetSystemDirectoryW(system, MAX_PATH);
	const std::wstring folder = quoted(place);
	try {
		launch(fs::path(system) / "cmd.exe",
		       L"/d /c \"for /l %i in (1,1,20) do (rmdir /s /q " + folder + L" 2>nul & if not exist " + folder +
		           L" exit & ping -n 2 127.0.0.1 >nul)\"",
		       system, CREATE_NO_WINDOW, "");
	} catch (const std::exception &) {
		// Then it stays in the folder for temporary files, which Windows cleans up.
	}
}

} // namespace openrift::install
