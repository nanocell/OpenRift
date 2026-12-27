// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Small file helpers that hide the differences between POSIX and Windows.
 * @ingroup aux_os
 */
#pragma once

#include "xrt/xrt_config_os.h"

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef XRT_OS_WINDOWS
#include "os/os_time.h" // Brings in windows.h without the byte clash.
#include <direct.h>
#include <io.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * Per-user configuration root: XDG_CONFIG_HOME or ~/.config on POSIX, %LOCALAPPDATA% on Windows.
 * SteamVR keeps openvr/openvrpaths.vrpath below the same root on both systems.
 */
static inline bool
os_file_config_home(char *out, size_t size)
{
#ifdef XRT_OS_WINDOWS
	const char *root = getenv("LOCALAPPDATA");
	int ret = root != NULL && root[0] != '\0' ? snprintf(out, size, "%s", root) : -1;
#else
	const char *config = getenv("XDG_CONFIG_HOME");
	const char *home = getenv("HOME");
	int ret = config != NULL && config[0] != '\0' ? snprintf(out, size, "%s", config)
	          : home != NULL                      ? snprintf(out, size, "%s/.config", home)
	                                              : -1;
#endif
	return ret > 0 && (size_t)ret < size;
}

//! Create one private directory. An existing one is a success.
static inline bool
os_file_make_dir(const char *path)
{
#ifdef XRT_OS_WINDOWS
	return _mkdir(path) == 0 || errno == EEXIST;
#else
	return mkdir(path, 0700) == 0 || errno == EEXIST;
#endif
}

//! Flush file contents to the disk itself.
static inline bool
os_file_sync(int fd)
{
#ifdef XRT_OS_WINDOWS
	return _commit(fd) == 0;
#else
	return fsync(fd) == 0;
#endif
}

//! Replace @p to with @p from in one step. rename() cannot replace an existing file on Windows.
static inline bool
os_file_replace(const char *from, const char *to)
{
#ifdef XRT_OS_WINDOWS
	// SteamVR or a virus scanner can hold the target open for a moment.
	for (int attempt = 0; attempt < 20; attempt++) {
		if (MoveFileExA(from, to, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
			return true;
		}
		DWORD error = GetLastError();
		if (error != ERROR_SHARING_VIOLATION && error != ERROR_ACCESS_DENIED) {
			break;
		}
		Sleep(5);
	}
	return false;
#else
	return rename(from, to) == 0;
#endif
}

#ifdef __cplusplus
}
#endif
