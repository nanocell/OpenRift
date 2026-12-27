// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief The few POSIX file calls that the drivers use, for the Microsoft C library.
 *
 * MinGW ships its own unistd.h, this directory is only searched when building with MSVC or clang-cl.
 */
#pragma once

#include <direct.h>
#include <errno.h>
#include <fcntl.h>
#include <io.h>
#include <process.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#ifndef F_OK
#define F_OK 0
#define W_OK 2
#define R_OK 4
#endif
#ifndef S_ISREG
#define S_ISREG(MODE) (((MODE)&_S_IFMT) == _S_IFREG)
#define S_ISDIR(MODE) (((MODE)&_S_IFMT) == _S_IFDIR)
#endif
#ifndef S_IRWXU
#define S_IRWXU (_S_IREAD | _S_IWRITE)
#endif

#ifdef __cplusplus
extern "C" {
#endif

//! Creates and opens a new file in binary mode, the last six characters of @p pattern must be X.
static inline int
mkstemp(char *pattern)
{
	size_t length = strlen(pattern);
	char *copy = (char *)malloc(length + 1);
	int fd = -1;
	if (copy == NULL) {
		return -1;
	}
	// _mktemp only looks at existing files, so another process can still take the name first.
	for (int attempt = 0; attempt < 16 && fd < 0; attempt++) {
		memcpy(copy, pattern, length + 1);
		if (_mktemp_s(copy, length + 1) != 0) {
			break;
		}
		fd = _open(copy, _O_RDWR | _O_CREAT | _O_EXCL | _O_BINARY | _O_NOINHERIT, _S_IREAD | _S_IWRITE);
		if (fd < 0 && errno != EEXIST) {
			break;
		}
	}
	if (fd >= 0) {
		memcpy(pattern, copy, length + 1);
	}
	free(copy);
	return fd;
}

#ifdef __cplusplus
}
#endif
