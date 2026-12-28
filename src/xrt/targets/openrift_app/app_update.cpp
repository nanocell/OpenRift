// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Finds, downloads and installs new versions of the driver folder that the OpenRift app is in.
 */
#include "app_update.hpp"
#include "app_install.hpp"

#include "rift_s_system.hpp"

#include <bcrypt.h>
#include <tlhelp32.h>
#include <winhttp.h>

#include <cjson/cJSON.h>

#include <algorithm>
#include <cctype>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace openrift::update {

namespace {

using std::runtime_error;
namespace sys = rift_s::system;

constexpr wchar_t kLatestRelease[] = L"https://api.github.com/repos/nanocell/OpenRift/releases/latest";
constexpr char kAsset[] = "OpenRift-Standalone.zip";
constexpr size_t kMaxDownload = 500u << 20;

struct HandleCloser
{
	void
	operator()(HANDLE handle) const
	{
		CloseHandle(handle);
	}
};
using Handle = std::unique_ptr<void, HandleCloser>;

std::string
read_all(const fs::path &path)
{
	std::ifstream file(path, std::ios::binary);
	return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

std::string
trimmed(std::string text)
{
	while (!text.empty() && std::isspace((unsigned char)text.back()))
		text.pop_back();
	size_t start = 0;
	while (start < text.size() && std::isspace((unsigned char)text[start]))
		start++;
	return text.substr(start);
}

std::wstring
quoted(const fs::path &path)
{
	return L"\"" + path.wstring() + L"\"";
}

std::wstring
widen(const std::string &ascii)
{
	return {ascii.begin(), ascii.end()};
}

/*
 *
 * Running other programs.
 *
 */

struct Output
{
	int code = -1;
	std::string text;
};

//! This program's environment with some variables set, in the form CreateProcess wants.
std::wstring
environment_with(const std::map<std::wstring, std::wstring> &extra)
{
	std::wstring block;
	wchar_t *all = GetEnvironmentStringsW();
	for (const wchar_t *entry = all; entry && *entry; entry += wcslen(entry) + 1) {
		const std::wstring line = entry;
		const bool replaced = std::any_of(extra.begin(), extra.end(), [&](const auto &e) {
			return line.size() > e.first.size() && line[e.first.size()] == L'=' &&
			       _wcsnicmp(line.c_str(), e.first.c_str(), e.first.size()) == 0;
		});
		if (!replaced)
			block += line + L'\0';
	}
	FreeEnvironmentStringsW(all);
	for (const auto &[name, value] : extra)
		block += name + L"=" + value + L'\0';
	return block + L'\0';
}

//! Runs a program without a window and collects what it prints.
Output
run(const fs::path &program, const std::wstring &arguments, DWORD timeout_ms,
    const std::map<std::wstring, std::wstring> &environment = {})
{
	SECURITY_ATTRIBUTES inherit = {sizeof(inherit), nullptr, TRUE};
	HANDLE read_raw = nullptr, write_raw = nullptr;
	if (!CreatePipe(&read_raw, &write_raw, &inherit, 0))
		return {};
	Handle read(read_raw), write(write_raw);
	SetHandleInformation(read.get(), HANDLE_FLAG_INHERIT, 0);
	Handle nothing(CreateFileW(L"NUL", GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, &inherit, OPEN_EXISTING, 0,
	                           nullptr));

	// Programs that it starts, such as ssh, have to end with it.
	Handle job(CreateJobObjectW(nullptr, nullptr));
	JOBOBJECT_EXTENDED_LIMIT_INFORMATION limit = {};
	limit.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
	SetInformationJobObject(job.get(), JobObjectExtendedLimitInformation, &limit, sizeof(limit));

	STARTUPINFOW startup = {};
	startup.cb = sizeof(startup);
	startup.dwFlags = STARTF_USESTDHANDLES;
	startup.hStdInput = nothing.get();
	startup.hStdOutput = startup.hStdError = write.get();
	PROCESS_INFORMATION info = {};
	std::wstring command = quoted(program) + L" " + arguments, block = environment_with(environment);
	if (!CreateProcessW(program.c_str(), command.data(), nullptr, nullptr, TRUE,
	                    CREATE_NO_WINDOW | CREATE_SUSPENDED | CREATE_UNICODE_ENVIRONMENT, block.data(), nullptr,
	                    &startup, &info))
		return {};
	Handle process(info.hProcess), thread(info.hThread);
	AssignProcessToJobObject(job.get(), process.get());
	ResumeThread(thread.get());
	write.reset();

	Output out;
	std::thread reader([&] {
		char buffer[4096];
		DWORD size = 0;
		while (ReadFile(read.get(), buffer, sizeof(buffer), &size, nullptr) && size > 0)
			out.text.append(buffer, size);
	});
	DWORD code = DWORD(-1);
	if (WaitForSingleObject(process.get(), timeout_ms) == WAIT_OBJECT_0)
		GetExitCodeProcess(process.get(), &code);
	job.reset(); // Also ends what still holds the pipe.
	reader.join();
	out.code = int(code);
	return out;
}

//! Windows has had tar since 2018, and it reads zip files too.
void
unpack(const fs::path &archive, const fs::path &into)
{
	wchar_t folder[MAX_PATH] = {};
	GetSystemDirectoryW(folder, MAX_PATH);
	const auto result = run(fs::path(folder) / "tar.exe", L"-xf " + quoted(archive) + L" -C " + quoted(into), 300000);
	if (result.code != 0)
		throw runtime_error("The download could not be unpacked. " + trimmed(result.text));
}

/*
 *
 * Checksums.
 *
 */

std::string
sha256(const fs::path &path)
{
	BCRYPT_ALG_HANDLE algorithm = nullptr;
	BCRYPT_HASH_HANDLE hash = nullptr;
	std::ifstream file(path, std::ios::binary);
	bool ok = file && BCryptOpenAlgorithmProvider(&algorithm, BCRYPT_SHA256_ALGORITHM, nullptr, 0) >= 0 &&
	          BCryptCreateHash(algorithm, &hash, nullptr, 0, nullptr, 0, 0) >= 0;
	std::vector<char> buffer(1 << 20);
	while (ok && file) {
		file.read(buffer.data(), std::streamsize(buffer.size()));
		ok = !file.bad() &&
		     BCryptHashData(hash, reinterpret_cast<UCHAR *>(buffer.data()), ULONG(file.gcount()), 0) >= 0;
	}
	UCHAR digest[32] = {};
	ok = ok && BCryptFinishHash(hash, digest, sizeof(digest), 0) >= 0;
	if (hash)
		BCryptDestroyHash(hash);
	if (algorithm)
		BCryptCloseAlgorithmProvider(algorithm, 0);
	if (!ok)
		return {};
	std::string text;
	for (const UCHAR byte : digest) {
		text += "0123456789abcdef"[byte >> 4];
		text += "0123456789abcdef"[byte & 15];
	}
	return text;
}

//! The files of a driver folder: checksum by path. Paths that lead out of the folder are left out.
std::map<fs::path, std::string>
listed_files(const fs::path &folder)
{
	std::map<fs::path, std::string> out;
	std::istringstream lines(read_all(folder / "files.sha256"));
	for (std::string line; std::getline(lines, line);) {
		line = trimmed(line);
		if (line.size() < 67)
			continue;
		const fs::path path = fs::path(line.substr(66)).lexically_normal();
		if (path.empty() || path.is_absolute() || path.has_root_name() || path.has_root_directory() ||
		    *path.begin() == ".." || *path.begin() == ".git")
			continue;
		out[path] = line.substr(0, 64);
	}
	return out;
}

/*
 *
 * git.
 *
 */

fs::path
find_git()
{
	std::error_code error;
	std::wstring path(32768, L'\0');
	path.resize(GetEnvironmentVariableW(L"PATH", path.data(), DWORD(path.size())));
	std::wistringstream folders(path);
	for (std::wstring folder; std::getline(folders, folder, L';');)
		if (fs::path(folder).is_absolute() && fs::exists(fs::path(folder) / "git.exe", error))
			return fs::path(folder) / "git.exe";
	for (HKEY root : {HKEY_LOCAL_MACHINE, HKEY_CURRENT_USER}) {
		wchar_t folder[MAX_PATH] = {};
		DWORD size = sizeof(folder);
		if (RegGetValueW(root, L"SOFTWARE\\GitForWindows", L"InstallPath", RRF_RT_REG_SZ, nullptr, folder, &size) ==
		        ERROR_SUCCESS &&
		    fs::exists(fs::path(folder) / "cmd" / "git.exe", error))
			return fs::path(folder) / "cmd" / "git.exe";
	}
	return {};
}

class Git : public Source
{
	const fs::path driver;

	Output
	try_git(const std::wstring &arguments, DWORD timeout_ms = 30000) const
	{
		const auto git = find_git();
		if (git.empty())
			throw runtime_error("This driver folder gets its updates with git, but git was not found on this PC.");
		// Nobody can answer questions, so git has to fail instead of asking.
		return run(git, L"-C " + quoted(driver) + L" " + arguments, timeout_ms,
		           {{L"GIT_TERMINAL_PROMPT", L"0"}, {L"GCM_INTERACTIVE", L"never"}, {L"SSH_ASKPASS_REQUIRE", L"never"}});
	}
	std::string
	git(const std::wstring &arguments, const char *problem, DWORD timeout_ms = 30000) const
	{
		const auto result = try_git(arguments, timeout_ms);
		if (result.code != 0)
			throw runtime_error(std::string(problem) + (result.text.empty() ? "" : "\n" + trimmed(result.text)));
		return result.text;
	}

public:
	explicit Git(fs::path folder) : driver(std::move(folder)) {}

	std::string
	name() const override
	{
		return "GitHub, with git";
	}

	Offer
	latest() override
	{
		git(L"fetch --quiet --no-tags origin package", "GitHub could not be reached with git.", 300000);
		Offer offer;
		offer.id = trimmed(git(L"rev-parse FETCH_HEAD^{commit}", "git did not find the newest package."));
		const auto version = try_git(L"show " + widen(offer.id) + L":version.txt");
		const auto parsed = version.code == 0 ? Version::parse(version.text) : std::nullopt;
		if (!parsed)
			throw runtime_error("The newest package on GitHub has no version number yet.");
		offer.version = *parsed;
		const auto news = try_git(L"show " + widen(offer.id) + L":WHATS-NEW.txt");
		if (news.code == 0) {
			std::istringstream text(news.text);
			offer.news = news_since(text, version_of(driver));
		}
		return offer;
	}

	fs::path
	download(const Offer &offer, const fs::path &into) override
	{
		// Otherwise the folder would lose what somebody has changed in it.
		if (!trimmed(git(L"status --porcelain --untracked-files=no", "git could not check the driver folder.")).empty())
			throw runtime_error("Files in the driver folder were changed by hand, so it is not updated.");
		const auto archive = into / "package.tar", folder = into / "driver";
		git(L"archive --format=tar -o " + quoted(archive) + L" " + widen(offer.id), "git could not unpack the update.",
		    120000);
		fs::create_directories(folder);
		unpack(archive, folder);
		fs::remove(archive);
		return folder;
	}

	std::string
	installed(const std::string &id) override
	{
		// The files are those of the commit already, this only tells git.
		const auto result = try_git(L"reset --quiet --mixed " + widen(id), 60000);
		return result.code == 0 ? "" : "git still has the old version: " + trimmed(result.text);
	}
};

/*
 *
 * Releases.
 *
 */

struct InternetCloser
{
	void
	operator()(HINTERNET handle) const
	{
		WinHttpCloseHandle(handle);
	}
};
using Internet = std::unique_ptr<void, InternetCloser>;

//! Gets @p url in pieces. Returns the HTTP status.
DWORD
get(const std::wstring &url, const std::function<void(const char *, size_t)> &piece)
{
	const runtime_error failed("GitHub could not be reached. Is this PC online?");
	URL_COMPONENTS parts = {};
	parts.dwStructSize = sizeof(parts);
	parts.dwHostNameLength = parts.dwUrlPathLength = parts.dwExtraInfoLength = DWORD(-1);
	if (!WinHttpCrackUrl(url.c_str(), 0, 0, &parts))
		throw failed;
	const std::wstring host(parts.lpszHostName, parts.dwHostNameLength);
	const std::wstring path = std::wstring(parts.lpszUrlPath, parts.dwUrlPathLength) +
	                          std::wstring(parts.lpszExtraInfo, parts.dwExtraInfoLength);
	Internet session(WinHttpOpen(L"OpenRift", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, nullptr, nullptr, 0));
	Internet connection(session ? WinHttpConnect(session.get(), host.c_str(), parts.nPort, 0) : nullptr);
	Internet request(connection ? WinHttpOpenRequest(connection.get(), L"GET", path.c_str(), nullptr, nullptr, nullptr,
	                                                 parts.nScheme == INTERNET_SCHEME_HTTPS ? WINHTTP_FLAG_SECURE : 0)
	                            : nullptr);
	// WinHTTP follows redirects, but by default never from https to http.
	if (!request || !WinHttpSendRequest(request.get(), nullptr, 0, nullptr, 0, 0, 0) ||
	    !WinHttpReceiveResponse(request.get(), nullptr))
		throw failed;
	DWORD status = 0, size = sizeof(status);
	WinHttpQueryHeaders(request.get(), WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, nullptr, &status, &size,
	                    nullptr);
	std::vector<char> buffer(1 << 16);
	while (true) {
		DWORD got = 0;
		if (!WinHttpReadData(request.get(), buffer.data(), DWORD(buffer.size()), &got))
			throw runtime_error("The connection to GitHub ended too early.");
		if (got == 0)
			return status;
		piece(buffer.data(), got);
	}
}

class Releases : public Source
{
	const std::wstring latest_url;
	const std::optional<Version> installed;

public:
	explicit Releases(std::wstring url, std::optional<Version> version = {})
	    : latest_url(std::move(url)), installed(std::move(version))
	{}

	std::string
	name() const override
	{
		return "github.com/nanocell/OpenRift";
	}

	Offer
	latest() override
	{
		std::string text;
		const DWORD status = get(latest_url, [&](const char *data, size_t size) {
			if (text.size() + size > (4u << 20))
				throw runtime_error("GitHub's answer was not understood.");
			text.append(data, size);
		});
		if (status == 404)
			throw runtime_error("There is no public release on GitHub yet.");
		if (status != 200)
			throw runtime_error("GitHub answered with error " + std::to_string(status) + ". Try again later.");
		std::unique_ptr<cJSON, decltype(&cJSON_Delete)> json(cJSON_Parse(text.c_str()), cJSON_Delete);
		auto word = [](const cJSON *object, const char *name) -> std::string {
			const cJSON *item = cJSON_GetObjectItemCaseSensitive(object, name);
			return cJSON_IsString(item) ? item->valuestring : "";
		};
		const auto version = Version::parse(word(json.get(), "tag_name"));
		if (!version)
			throw runtime_error("The newest release on GitHub has no version number.");
		Offer offer;
		offer.version = *version;
		offer.news = release_news(word(json.get(), "body"), installed);
		const cJSON *asset = nullptr;
		cJSON_ArrayForEach(asset, cJSON_GetObjectItemCaseSensitive(json.get(), "assets"))
		{
			if (word(asset, "name") != kAsset)
				continue;
			offer.id = word(asset, "browser_download_url");
			const std::string digest = word(asset, "digest");
			if (digest.rfind("sha256:", 0) == 0)
				offer.sha256 = digest.substr(7);
		}
		if (offer.id.empty())
			throw runtime_error("The newest release on GitHub has no driver to download.");
		return offer;
	}

	fs::path
	download(const Offer &offer, const fs::path &into) override
	{
		const auto archive = into / kAsset, folder = into / "driver";
		std::ofstream file(archive, std::ios::binary);
		size_t total = 0;
		const DWORD status = get(widen(offer.id), [&](const char *data, size_t size) {
			total += size;
			if (total > kMaxDownload || !file.write(data, std::streamsize(size)))
				throw runtime_error("The download could not be saved.");
		});
		file.close();
		if (status != 200 || !file)
			throw runtime_error("The download failed (" + std::to_string(status) + "). Try again later.");
		if (!offer.sha256.empty() && sha256(archive) != offer.sha256)
			throw runtime_error("The download is damaged. Try again.");
		fs::create_directories(folder);
		return unpack_driver(archive, folder);
	}
};

/*
 *
 * Installing.
 *
 */

void
note(const std::string &text)
{
	std::ofstream(work_folder() / "result.txt", std::ios::app) << text << '\n';
}

} // namespace

fs::path
work_folder()
{
	const auto data = sys::data_folder();
	if (data.empty())
		throw runtime_error("Windows did not say where to keep the download.");
	return data / "update";
}

fs::path
unpack_driver(const fs::path &zip, const fs::path &into)
{
	unpack(zip, into);
	fs::remove(zip);
	// The zip file has the driver in a folder of its own.
	if (!fs::exists(into / "files.sha256"))
		for (const auto &entry : fs::directory_iterator(into))
			if (entry.is_directory() && fs::exists(entry.path() / "files.sha256"))
				return entry.path();
	return into;
}

std::vector<fs::path>
files_of(const fs::path &folder)
{
	std::vector<fs::path> out;
	for (const auto &[path, sum] : listed_files(folder))
		out.push_back(path);
	return out;
}

void
leave_result(const std::string &text)
{
	std::error_code error;
	fs::create_directories(work_folder(), error);
	std::ofstream(work_folder() / "result.txt") << text << '\n';
}

std::unique_ptr<Source>
source_for(const fs::path &driver)
{
	std::error_code error;
	if (fs::exists(driver / ".git", error))
		return std::make_unique<Git>(driver);
	return releases_from(kLatestRelease, version_of(driver));
}

std::unique_ptr<Source>
releases_from(const std::wstring &latest_url, const std::optional<Version> &installed)
{
	return std::make_unique<Releases>(latest_url, installed);
}

std::optional<Version>
version_of(const fs::path &driver)
{
	return Version::parse(read_all(driver / "version.txt"));
}

void
verify(const fs::path &folder)
{
	const auto files = listed_files(folder);
	for (const char *needed : {"OpenRift.exe", "driver.vrdrivermanifest", "bin/win64/driver_monado.dll"})
		if (!files.count(fs::path(needed).lexically_normal()))
			throw runtime_error("The update is not complete.");
	for (const auto &[path, sum] : files)
		if (sha256(folder / path) != sum)
			throw runtime_error("The update is damaged: " + path.string());
	for (const auto &entry : fs::recursive_directory_iterator(folder))
		if (entry.is_symlink() || *entry.path().lexically_relative(folder).begin() == ".git")
			throw runtime_error("The update has something in it that does not belong there.");
}

void
replace_files(const fs::path &fresh, const fs::path &driver, const fs::path &backup)
{
	fs::remove_all(backup);
	std::vector<fs::path> moved, added;
	// Renaming works even for some files that are in use, and then the old one can come back.
	auto put_aside = [&](const fs::path &path) {
		fs::create_directories((backup / path).parent_path());
		if (!MoveFileExW((driver / path).c_str(), (backup / path).c_str(), MOVEFILE_COPY_ALLOWED | MOVEFILE_WRITE_THROUGH))
			throw runtime_error("Windows did not let go of " + path.string() + " (error " +
			                    std::to_string(GetLastError()) + ").");
		moved.push_back(path);
	};
	try {
		std::set<fs::path> now;
		for (const auto &entry : fs::recursive_directory_iterator(fresh))
			if (entry.is_regular_file())
				now.insert(entry.path().lexically_relative(fresh));
		const auto before = listed_files(driver);
		for (const auto &path : now) {
			if (fs::exists(driver / path)) {
				if (sha256(driver / path) == sha256(fresh / path))
					continue;
				put_aside(path);
			}
			fs::create_directories((driver / path).parent_path());
			added.push_back(path);
			fs::copy_file(fresh / path, driver / path);
			if (sha256(driver / path) != sha256(fresh / path))
				throw runtime_error(path.string() + " could not be written.");
		}
		for (const auto &[path, sum] : before)
			if (!now.count(path) && fs::exists(driver / path))
				put_aside(path);
	} catch (const std::exception &problem) {
		std::error_code error;
		std::string left;
		for (const auto &path : added)
			fs::remove(driver / path, error);
		for (const auto &path : moved)
			if (!MoveFileExW((backup / path).c_str(), (driver / path).c_str(),
			                 MOVEFILE_COPY_ALLOWED | MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
				left += " " + path.string();
		if (!left.empty())
			throw runtime_error(std::string(problem.what()) + " These files could not be put back, they are in " +
			                    backup.string() + ":" + left);
		throw;
	}
	std::error_code error;
	fs::remove_all(backup, error);
}

fs::path
prepare(Source &source, const Offer &offer)
{
	const auto into = work_folder() / "new";
	try {
		fs::remove_all(into);
		fs::create_directories(into);
		const auto folder = source.download(offer, into);
		verify(folder);
		if (version_of(folder) != offer.version)
			throw runtime_error("The update has another version than expected.");
		return folder;
	} catch (const fs::filesystem_error &) {
		throw runtime_error("The download could not be saved.");
	}
}

void
start_installer(const fs::path &fresh, const fs::path &driver, const Offer &offer)
{
	const auto program = fresh / "OpenRift.exe";
	std::wstring command = quoted(program) + L" --install " + quoted(driver) + L" " +
	                       std::to_wstring(GetCurrentProcessId()) + L" " + widen(offer.id);
	STARTUPINFOW startup = {};
	startup.cb = sizeof(startup);
	PROCESS_INFORMATION info = {};
	std::error_code error;
	fs::remove(work_folder() / "result.txt", error);
	if (!CreateProcessW(program.c_str(), command.data(), nullptr, nullptr, FALSE, 0, nullptr, work_folder().c_str(),
	                    &startup, &info))
		throw runtime_error("The installer did not start (error " + std::to_string(GetLastError()) + ").");
	CloseHandle(info.hThread);
	CloseHandle(info.hProcess);
}

int
run_installer(const fs::path &driver, unsigned long process, const std::string &id)
{
	int code = 0;
	try {
		wchar_t self[32768] = {};
		GetModuleFileNameW(nullptr, self, 32768);
		const auto fresh = fs::path(self).parent_path();
		if (Handle old{OpenProcess(SYNCHRONIZE, FALSE, process)};
		    old && WaitForSingleObject(old.get(), 30000) != WAIT_OBJECT_0)
			throw runtime_error("The app did not close.");
		verify(fresh);
		if (const auto users = in_use(driver); !users.empty())
			throw runtime_error("Close " + users + " first.");
		replace_files(fresh, driver, work_folder() / "old");
		const auto version = version_of(driver);
		note("ok");
		note("Version " + (version ? version->text() : "?") + " is installed.");
		if (const auto remark = source_for(driver)->installed(id); !remark.empty())
			note(remark);
		if (install::is_installed(driver))
			install::write_entry(driver); // Windows' list of apps shows the version.
	} catch (const std::exception &problem) {
		note("failed");
		note(std::string("The update was not installed. ") + problem.what());
		code = 1;
	}
	// The new app, or the old one after a failure.
	const auto app = driver / "OpenRift.exe";
	std::wstring command = quoted(app);
	STARTUPINFOW startup = {};
	startup.cb = sizeof(startup);
	PROCESS_INFORMATION info = {};
	if (CreateProcessW(app.c_str(), command.data(), nullptr, nullptr, FALSE, 0, nullptr, driver.c_str(), &startup, &info)) {
		CloseHandle(info.hThread);
		CloseHandle(info.hProcess);
	}
	return code;
}

std::string
take_result()
{
	try {
		const auto path = work_folder() / "result.txt";
		const std::string text = trimmed(read_all(path));
		std::error_code error;
		fs::remove(path, error);
		// The installer may take a moment to end. What is left goes away the next time.
		for (int i = 0; i < 20 && fs::exists(work_folder() / "new", error); i++) {
			fs::remove_all(work_folder() / "new", error);
			if (error)
				Sleep(100);
		}
		return text;
	} catch (const std::exception &) {
		return {};
	}
}

std::string
in_use(const fs::path &driver)
{
	if (sys::steamvr_running())
		return "SteamVR";
	Handle snapshot(CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0));
	PROCESSENTRY32W entry = {};
	entry.dwSize = sizeof(entry);
	std::error_code error;
	for (BOOL more = Process32FirstW(snapshot.get(), &entry); more; more = Process32NextW(snapshot.get(), &entry)) {
		// The app itself closes for the update.
		if (_wcsicmp(entry.szExeFile, L"OpenRift.exe") == 0)
			continue;
		if (!fs::exists(driver / entry.szExeFile, error) && !fs::exists(driver / "bin" / "win64" / entry.szExeFile, error))
			continue;
		Handle process(OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, entry.th32ProcessID));
		wchar_t path[32768] = {};
		DWORD size = 32768;
		// Another copy of the driver may be running from another folder.
		if (!process || !QueryFullProcessImageNameW(process.get(), 0, path, &size) ||
		    fs::equivalent(fs::path(path).parent_path(), driver, error) ||
		    fs::equivalent(fs::path(path).parent_path(), driver / "bin" / "win64", error))
			return fs::path(entry.szExeFile).string();
	}
	return {};
}

bool
checks_by_itself()
{
	std::error_code error;
	const auto folder = sys::data_folder();
	return !folder.empty() && !fs::exists(folder / "openrift-no-update-checks", error);
}

bool
set_checks_by_itself(bool on)
{
	std::error_code error;
	const auto folder = sys::data_folder(), path = folder / "openrift-no-update-checks";
	if (folder.empty())
		return false;
	if (on) {
		fs::remove(path, error);
		return !error;
	}
	fs::create_directories(folder, error);
	return bool(std::ofstream(path));
}

} // namespace openrift::update
