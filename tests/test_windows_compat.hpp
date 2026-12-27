// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
//! @file
//! @brief The few POSIX calls that the tests use, for building them for Windows.
#pragma once
#ifdef _WIN32
#include "os/os_time.h" // windows.h
#include <direct.h>
#include <io.h>
#include <cstdlib>
#include <cstring>
#include <string>

static inline char *
mkdtemp(char *pattern)
{
	// "/tmp/name-XXXXXX": the caller owns a buffer of exactly this size, so turn it into the equally
	// long "tmp//name-XXXXXX" below the working directory. Windows has no /tmp.
	if (strncmp(pattern, "/tmp/", 5) == 0) {
		memcpy(pattern, "tmp//", 5);
		_mkdir("tmp");
	}
	return _mktemp(pattern) && _mkdir(pattern) == 0 ? pattern : nullptr;
}
static inline int
setenv(const char *name, const char *value, int)
{
	return _putenv_s(name, value);
}
static inline int
unsetenv(const char *name)
{
	return _putenv_s(name, "");
}
#define RTLD_NOW 0
#define RTLD_LOCAL 0
#define RTLD_LAZY 0
static inline void *
dlopen(const char *path, int)
{
	return reinterpret_cast<void *>(LoadLibraryA(path));
}
static inline void *
dlsym(void *handle, const char *name)
{
	return reinterpret_cast<void *>(GetProcAddress(reinterpret_cast<HMODULE>(handle), name));
}
static inline int
dlclose(void *handle)
{
	return FreeLibrary(reinterpret_cast<HMODULE>(handle)) ? 0 : 1;
}
static inline const char *
dlerror()
{
	return "LoadLibrary failed";
}
#endif
