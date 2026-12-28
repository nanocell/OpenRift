// Copyright 2020, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Logger code.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup st_ovrd
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdarg.h>

#include "xrt/xrt_compiler.h"
#include "util/u_logging.h"
#include "util/u_private.h"

#ifdef __cplusplus
}
#endif

#include "openvr_driver.h"

static vr::IVRDriverLog *s_pLogFile = NULL;

#ifdef _WIN32
#include "os/os_file.h"
#include <mutex>

/*
 * vrserver has no console, so everything a Linux user would see on stderr goes to
 * %LOCALAPPDATA%\monado\rift-s-driver.log. The previous run is kept as rift-s-driver.old.log.
 */
static FILE *s_logFile = nullptr;
static std::mutex s_logFileMutex;

static inline void
ovrd_log_file_open()
{
	char root[512], path[640], old[640];
	if (!os_file_config_home(root, sizeof(root)))
		return;
	snprintf(path, sizeof(path), "%s/monado", root);
	os_file_make_dir(path);
	snprintf(path, sizeof(path), "%s/monado/rift-s-driver.log", root);
	snprintf(old, sizeof(old), "%s/monado/rift-s-driver.old.log", root);
	std::lock_guard<std::mutex> lock(s_logFileMutex);
	if (s_logFile)
		return;
	os_file_replace(path, old);
	s_logFile = fopen(path, "w");
}

static inline void
ovrd_log_file_write(const char *source, const char *text)
{
	std::lock_guard<std::mutex> lock(s_logFileMutex);
	if (!s_logFile || ftell(s_logFile) > 64 * 1024 * 1024)
		return;
	SYSTEMTIME now;
	GetLocalTime(&now);
	size_t length = strlen(text);
	fprintf(s_logFile, "%02u:%02u:%02u.%03u [%s] %s%s", now.wHour, now.wMinute, now.wSecond, now.wMilliseconds,
	        source, text, length && text[length - 1] == '\n' ? "" : "\n");
	fflush(s_logFile);
}

static inline void
ovrd_log_file_close()
{
	std::lock_guard<std::mutex> lock(s_logFileMutex);
	if (s_logFile)
		fclose(s_logFile);
	s_logFile = nullptr;
}
#endif

static inline void
ovrd_log_sink(const char *, int, const char *func, enum u_logging_level level,
              const char *format, va_list args, void *)
{
#ifdef _WIN32
	{
		char text[1024], source[128];
		va_list copy;
		va_copy(copy, args);
		vsnprintf(text, sizeof(text), format, copy);
		va_end(copy);
		u_private_mask(text, sizeof(text));
		snprintf(source, sizeof(source), "%s %s",
		         level == U_LOGGING_ERROR ? "ERROR" : level == U_LOGGING_WARN ? "WARN" : level == U_LOGGING_INFO ? "INFO" : "DEBUG",
		         func ? func : "monado");
		ovrd_log_file_write(source, text);
	}
#endif
	// Modules log INFO by default, so it stays out of vrserver.txt. DEBUG and TRACE only arrive when
	// a module's level was raised on purpose, for example RIFT_S_LOG=debug.
	if (level == U_LOGGING_INFO || level == U_LOGGING_RAW || !s_pLogFile) {
		return;
	}
	const char *name = level == U_LOGGING_ERROR ? "ERROR"
	                   : level == U_LOGGING_WARN ? "WARN"
	                   : level == U_LOGGING_DEBUG ? "DEBUG"
	                                              : "TRACE";
	char message[1024], line[1152];
	vsnprintf(message, sizeof(message), format, args);
	u_private_mask(message, sizeof(message));
	snprintf(line, sizeof(line), "%s [%s] %s", name, func ? func : "monado", message);
	s_pLogFile->Log(line);
}

static inline void
ovrd_log_init(vr::IVRDriverLog *pDriverLog)
{
	s_pLogFile = pDriverLog;
#ifdef _WIN32
	ovrd_log_file_open();
#endif
	// Register before device workers start; remove after they have joined in Cleanup.
	u_log_set_sink(ovrd_log_sink, nullptr);
}

// Cannot use the XRT_PRINTF_FORMAT macro on a function definition.
static inline void
ovrd_log(const char *fmt, ...) XRT_PRINTF_FORMAT(1, 2);

static inline void
ovrd_log(const char *fmt, ...)
{
	va_list args;
	va_start(args, fmt);

	char buf[1024];
	vsnprintf(buf, sizeof(buf), fmt, args); // vsprintf_s would end the whole process on a long line.
	u_private_mask(buf, sizeof(buf));
#ifdef _WIN32
	ovrd_log_file_write("STEAMVR", buf);
#endif

	if (s_pLogFile)
		s_pLogFile->Log(buf);

	va_end(args);
}

static inline void
ovrd_log_cleanup()
{
	u_log_set_sink(nullptr, nullptr);
	s_pLogFile = nullptr;
#ifdef _WIN32
	ovrd_log_file_close();
#endif
}
