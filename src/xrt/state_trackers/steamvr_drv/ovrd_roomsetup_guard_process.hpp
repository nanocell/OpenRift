// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
#pragma once
#ifdef __linux__
#include "ovrd_spawn_close.hpp"

#include <dlfcn.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;
static void roomsetup_guard_module() {}
static pid_t roomsetup_wait_child(pid_t pid, int options)
{
	pid_t result;
	do { result = waitpid(pid, nullptr, options); } while (result < 0 && errno == EINTR);
	return result;
}

// Native setup is advertised only after the session-owned guard acknowledges readiness.
class RoomSetupGuardProcess
{
	pid_t pid = -1;
	int acknowledgement = -1;
	bool acknowledged = false;
public:
	~RoomSetupGuardProcess()
	{
		if (acknowledgement >= 0) close(acknowledgement);
		if (pid > 0 && roomsetup_wait_child(pid, WNOHANG) == 0) {
			kill(pid, SIGTERM);
			roomsetup_wait_child(pid, 0);
		}
	}
	bool start()
	{
		if (pid > 0) {
			// Activate can run again on the same driver object. Reuse the live
			// guard instead of orphaning it behind a second child.
			if (roomsetup_wait_child(pid, WNOHANG) == 0) return true;
			pid = -1;
		}
		// ready() may already have reaped the guard and left its pipe open.
		acknowledged = false;
		if (acknowledgement >= 0) { close(acknowledgement); acknowledgement = -1; }
		Dl_info module{};
		char server[4096];
		ssize_t length = readlink("/proc/self/exe", server, sizeof(server) - 1);
		if (length <= 0 || !dladdr(reinterpret_cast<void *>(roomsetup_guard_module), &module)) return false;
		server[length] = 0;
		auto directory = std::filesystem::path(module.dli_fname).parent_path();
		std::string executable = (directory / "monado-roomsetup-guard").string();
		std::string library = (std::filesystem::path(server).parent_path() / "libopenvr_api.so").string();
		std::string parent = std::to_string(getpid());
		int descriptors[2];
		if (pipe2(descriptors, O_CLOEXEC | O_NONBLOCK) != 0) return false;
		posix_spawn_file_actions_t actions;
		posix_spawn_file_actions_init(&actions);
		constexpr int child_acknowledgement = 3;
		posix_spawn_file_actions_adddup2(&actions, descriptors[1], child_acknowledgement);
		// SteamVR also owns IPC descriptors without CLOEXEC. The guard must not
		// retain those connections or shared buffers after a compositor exits.
		roomsetup_spawn_close_from(&actions, child_acknowledgement + 1);
		char destination[] = "3";
		char *arguments[] = {executable.data(), library.data(), parent.data(), destination, nullptr};
		int error = posix_spawn(&pid, executable.c_str(), &actions, nullptr, arguments, environ);
		posix_spawn_file_actions_destroy(&actions);
		close(descriptors[1]);
		if (error) { fprintf(stderr, "monado-roomsetup-guard: spawn %s: %s\n", executable.c_str(), strerror(error)); close(descriptors[0]); pid = -1; return false; }
		acknowledgement = descriptors[0];
		return true;
	}
	bool ready()
	{
		if (pid <= 0) return false;
		if (roomsetup_wait_child(pid, WNOHANG) == pid) { pid = -1; acknowledged = false; }
		if (acknowledgement >= 0) {
			char value = 0;
			ssize_t count = read(acknowledgement, &value, 1);
			if (count == 1) acknowledged = pid > 0 && value == '1';
			if (count == 0) {
				acknowledged = false;
				close(acknowledgement);
				acknowledgement = -1;
			}
		}
		return acknowledged;
	}
};
#elif defined(_WIN32)
#include "os/os_time.h" // windows.h

#include <cstdio>
#include <memory>
#include <string>

// Native setup is advertised only after the session-owned guard acknowledges readiness.
class RoomSetupGuardProcess
{
	HANDLE process = nullptr;
	HANDLE acknowledged = nullptr; //!< Manual reset, set while the guard protects a setup.
	HANDLE stop = nullptr;         //!< Manual reset, asks the guard to finish.
	const wchar_t *const program;
	const DWORD patience; //!< How long to wait for its end before ending it by force, in ms. 0 leaves it to itself.

	static void
	drop(HANDLE &handle)
	{
		if (handle)
			CloseHandle(handle);
		handle = nullptr;
	}

public:
	bool
	running() const
	{
		return process && WaitForSingleObject(process, 0) == WAIT_TIMEOUT;
	}
	//! The process id, 0 without a process.
	DWORD
	id() const
	{
		return process ? GetProcessId(process) : 0;
	}
	//! What it ended with.
	int
	code() const
	{
		DWORD result = DWORD(-1);
		if (process)
			GetExitCodeProcess(process, &result);
		return int(result);
	}
	//! Was the acknowledgement set since the last call?
	bool
	pulse()
	{
		const bool set = acknowledged && WaitForSingleObject(acknowledged, 0) == WAIT_OBJECT_0;
		if (set)
			ResetEvent(acknowledged);
		return set;
	}
	void
	finish()
	{
		if (running()) {
			SetEvent(stop);
			// It cancels an unfinished setup first.
			if (patience && WaitForSingleObject(process, patience) != WAIT_OBJECT_0)
				TerminateProcess(process, 1);
		}
		drop(process);
		drop(acknowledged);
		drop(stop);
	}

	explicit RoomSetupGuardProcess(const wchar_t *p = L"monado-roomsetup-guard.exe", DWORD wait = 2000)
	    : program(p), patience(wait)
	{}
	~RoomSetupGuardProcess()
	{
		finish();
	}
	bool
	start()
	{
		// Activate can run again on the same driver object.
		if (running())
			return true;
		finish();

		static const char anchor = 0;
		HMODULE module = nullptr;
		wchar_t path[MAX_PATH] = {};
		if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
		                            GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
		                        reinterpret_cast<const wchar_t *>(&anchor), &module))
			return false;
		DWORD length = GetModuleFileNameW(module, path, MAX_PATH);
		if (length == 0 || length >= MAX_PATH)
			return false;
		std::wstring directory(path, length);
		directory.resize(directory.find_last_of(L"\\/"));
		const std::wstring executable = directory + L"\\" + program;

		SECURITY_ATTRIBUTES inherit = {sizeof(inherit), nullptr, TRUE};
		HANDLE server = nullptr;
		acknowledged = CreateEventW(&inherit, TRUE, FALSE, nullptr);
		stop = CreateEventW(&inherit, TRUE, FALSE, nullptr);
		if (!acknowledged || !stop ||
		    !DuplicateHandle(GetCurrentProcess(), GetCurrentProcess(), GetCurrentProcess(), &server, SYNCHRONIZE,
		                     TRUE, 0)) {
			finish();
			return false;
		}

		auto number = [](HANDLE handle) { return std::to_wstring(reinterpret_cast<uintptr_t>(handle)); };
		std::wstring command = L"\"" + executable + L"\" " + number(server) + L" " + number(acknowledged) + L" " +
		                       number(stop);

		// SteamVR has inheritable handles of its own, pass on only these three.
		HANDLE handles[] = {server, acknowledged, stop};
		SIZE_T size = 0;
		InitializeProcThreadAttributeList(nullptr, 1, 0, &size);
		auto storage = std::make_unique<char[]>(size);
		auto *attributes = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(storage.get());
		STARTUPINFOEXW startup = {};
		startup.StartupInfo.cb = sizeof(startup);
		PROCESS_INFORMATION info = {};
		BOOL created = FALSE;
		DWORD error = 0;
		if (InitializeProcThreadAttributeList(attributes, 1, 0, &size)) {
			startup.lpAttributeList = attributes;
			if (UpdateProcThreadAttribute(attributes, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, handles,
			                              sizeof(handles), nullptr, nullptr))
				created = CreateProcessW(executable.c_str(), command.data(), nullptr, nullptr, TRUE,
				                         CREATE_NO_WINDOW | EXTENDED_STARTUPINFO_PRESENT, nullptr,
				                         directory.c_str(), &startup.StartupInfo, &info);
			error = GetLastError();
			DeleteProcThreadAttributeList(attributes);
		}
		CloseHandle(server);
		if (!created) {
			ovrd_log("Could not start %ls: error %lu\n", program, error);
			finish();
			return false;
		}
		CloseHandle(info.hThread);
		process = info.hProcess;
		return true;
	}
	bool
	ready()
	{
		return running() && WaitForSingleObject(acknowledged, 0) == WAIT_OBJECT_0;
	}
};
#else
class RoomSetupGuardProcess
{
public:
	bool start() { return false; }
	bool ready() { return false; }
};
#endif
