// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What the headset's firmware says about itself, for our log.
 * @ingroup drv_rift_s
 */

#include "rift_s_firmware_log.h"

#include "xrt/xrt_config_os.h"

//! Enough for a start, when all the waiting lines come at once.
#define MOST_LINES_AT_ONCE 500
#define LINES_PER_S 5

bool
rift_s_firmware_budget_take(struct rift_s_firmware_budget *b, int64_t now_ns)
{
	const int64_t line_ns = 1000000000 / LINES_PER_S, all_ns = line_ns * MOST_LINES_AT_ONCE;
	if (!b->started || b->free_ns < now_ns - all_ns) {
		b->started = true;
		b->free_ns = now_ns - all_ns;
	}
	if (b->free_ns + line_ns > now_ns) {
		return false;
	}
	b->free_ns += line_ns;
	return true;
}

bool
rift_s_firmware_lines_add(struct rift_s_firmware_lines *l, char c)
{
	const bool end = c == '\n' || c == '\r';
	if (!end) {
		l->line[l->length++] = c >= ' ' && c <= '~' ? c : '.';
	}
	if (l->length == 0 || (!end && l->length + 1 < sizeof(l->line))) {
		return false;
	}
	l->line[l->length] = '\0';
	l->length = 0;
	return true;
}

#ifdef XRT_OS_WINDOWS

#include "os/os_time.h"
#include "util/u_misc.h"
#include "util/u_time.h"
#include "util/u_tune.h"

#include "rift_s.h"
#include "rift_s_firmware_log_switch.h"

#include <windows.h>
#include <cfgmgr32.h>

#include <stdlib.h>
#include <wchar.h>

//! For GUID_DEVINTERFACE_COMPORT, which needs initguid.h in exactly one file.
static const GUID port_interface = {0x86e0d1e0, 0x8089, 0x11d0, {0x9c, 0xe4, 0x08, 0x00, 0x3e, 0x30, 0x1f, 0x73}};

#define READ_WAIT_MS 200
#define RETRY_NS ((int64_t)U_TIME_1S_IN_NS)
#define SWITCH_NS ((int64_t)U_TIME_1S_IN_NS)
#define REPORT_NS (10 * (int64_t)U_TIME_1S_IN_NS)
//! How long a port that is stuck in Windows may hold up the end.
#define STOP_TRIES 20
#define STOP_WAIT_MS 100

struct rift_s_firmware_log
{
	HANDLE thread;
	HANDLE stop;
};

//! INVALID_HANDLE_VALUE if the headset isn't there or something else, such as Oculus' own service, reads it.
static HANDLE
open_port(DWORD *out_error)
{
	*out_error = ERROR_FILE_NOT_FOUND;
	HANDLE port = INVALID_HANDLE_VALUE;
	ULONG size = 0;
	if (CM_Get_Device_Interface_List_SizeW(&size, (GUID *)&port_interface, NULL,
	                                       CM_GET_DEVICE_INTERFACE_LIST_PRESENT) != CR_SUCCESS ||
	    size < 2) {
		return port;
	}
	wchar_t *list = U_TYPED_ARRAY_CALLOC(wchar_t, size + 1);
	if (list == NULL) {
		return port;
	}
	if (CM_Get_Device_Interface_ListW((GUID *)&port_interface, NULL, list, size, CM_GET_DEVICE_INTERFACE_LIST_PRESENT) ==
	    CR_SUCCESS) {
		for (wchar_t *path = list; *path != 0 && port == INVALID_HANDLE_VALUE; path += wcslen(path) + 1) {
			wchar_t name[512];
			wcsncpy(name, path, 511);
			name[511] = 0;
			_wcslwr(name);
			if (wcsstr(name, L"vid_2833&pid_0051&mi_00") == NULL) {
				continue;
			}
			port = CreateFileW(path, GENERIC_READ, 0, NULL, OPEN_EXISTING, 0, NULL);
			*out_error = port == INVALID_HANDLE_VALUE ? GetLastError() : ERROR_SUCCESS;
		}
	}
	free(list);
	if (port == INVALID_HANDLE_VALUE) {
		return port;
	}

	// Exactly as Oculus' driver sets it, down to the stop bits and to leaving RTS alone. The headset is known to go on
	// working with that.
	DCB settings = {.DCBlength = sizeof(settings)};
	COMMTIMEOUTS wait = {
	    .ReadIntervalTimeout = MAXDWORD, .ReadTotalTimeoutMultiplier = MAXDWORD, .ReadTotalTimeoutConstant = READ_WAIT_MS};
	bool ok = GetCommState(port, &settings);
	if (ok) {
		settings.BaudRate = CBR_115200;
		settings.ByteSize = 8;
		settings.Parity = NOPARITY;
		settings.StopBits = ONE5STOPBITS;
		settings.fOutxDsrFlow = settings.fDsrSensitivity = FALSE;
		settings.fDtrControl = DTR_CONTROL_ENABLE;
		ok = SetCommState(port, &settings);
		if (!ok) { // Some serial drivers refuse 1.5 stop bits with 8 data bits. The headset has no use for either.
			settings.StopBits = ONESTOPBIT;
			ok = SetCommState(port, &settings);
		}
		ok = ok && SetCommTimeouts(port, &wait);
	}
	if (!ok) {
		*out_error = GetLastError();
		CloseHandle(port);
		return INVALID_HANDLE_VALUE;
	}
	return port;
}

static DWORD WINAPI
firmware_log_run(LPVOID ptr)
{
	struct rift_s_firmware_log *log = ptr;
	HANDLE port = INVALID_HANDLE_VALUE;
	struct rift_s_firmware_lines lines = {0};
	struct rift_s_firmware_budget budget = {0};
	int64_t retry_ns = 0, report_ns = 0, switch_ns = 0;
	bool on = false;
	uint32_t left_out = 0;
	DWORD last_error = ERROR_SUCCESS;

	while (WaitForSingleObject(log->stop, 0) == WAIT_TIMEOUT) {
		const int64_t now_ns = os_monotonic_get_ns();
		if (left_out > 0 && now_ns - report_ns >= REPORT_NS) {
			RIFT_S_INFO("Headset says: (%u more lines)", left_out);
			report_ns = now_ns;
			left_out = 0;
		}
		if (now_ns >= switch_ns) {
			switch_ns = now_ns + SWITCH_NS;
			on = rift_s_firmware_log_is_on();
		}
		if (!on && !u_tune_on(U_TUNE_HEADSET_LOG)) {
			if (port != INVALID_HANDLE_VALUE) {
				CloseHandle(port);
				port = INVALID_HANDLE_VALUE;
				RIFT_S_INFO("Headset log closed");
			}
			last_error = ERROR_SUCCESS; // So that a problem is told again when it is switched on again.
			WaitForSingleObject(log->stop, READ_WAIT_MS);
			continue;
		}
		if (port == INVALID_HANDLE_VALUE) {
			if (now_ns >= retry_ns) {
				retry_ns = now_ns + RETRY_NS;
				DWORD error;
				port = open_port(&error);
				if (port != INVALID_HANDLE_VALUE) {
					RIFT_S_INFO("Headset log open");
					lines.length = 0;
				} else if (error != last_error) {
					RIFT_S_INFO("Headset log not readable now, error %lu", (unsigned long)error);
				}
				last_error = error;
			}
			if (port == INVALID_HANDLE_VALUE) {
				WaitForSingleObject(log->stop, READ_WAIT_MS);
				continue;
			}
		}
		char bytes[512];
		DWORD count = 0;
		if (!ReadFile(port, bytes, sizeof(bytes), &count, NULL)) {
			RIFT_S_INFO("Headset log gone, error %lu", (unsigned long)GetLastError());
			CloseHandle(port);
			port = INVALID_HANDLE_VALUE;
			retry_ns = now_ns + RETRY_NS / 4;
			continue;
		}
		if (count == 0 && os_monotonic_get_ns() - now_ns < READ_WAIT_MS / 2 * (int64_t)U_TIME_1MS_IN_NS) {
			WaitForSingleObject(log->stop, READ_WAIT_MS / 2); // The port didn't wait by itself.
		}
		for (DWORD i = 0; i < count; i++) {
			if (!rift_s_firmware_lines_add(&lines, bytes[i])) {
				continue;
			}
			// A headset gone mad may not fill the log. Serial numbers and ids are left out where it is written.
			if (rift_s_firmware_budget_take(&budget, os_monotonic_get_ns())) {
				RIFT_S_INFO("Headset says: %s", lines.line);
			} else {
				left_out++;
			}
		}
	}
	if (port != INVALID_HANDLE_VALUE) {
		CloseHandle(port);
	}
	return 0;
}

struct rift_s_firmware_log *
rift_s_firmware_log_create(void)
{
	struct rift_s_firmware_log *log = U_TYPED_CALLOC(struct rift_s_firmware_log);
	if (log == NULL) {
		return NULL;
	}
	log->stop = CreateEventW(NULL, TRUE, FALSE, NULL);
	log->thread = log->stop != NULL ? CreateThread(NULL, 0, firmware_log_run, log, 0, NULL) : NULL;
	if (log->thread == NULL) {
		if (log->stop != NULL) {
			CloseHandle(log->stop);
		}
		free(log);
		return NULL;
	}
	return log;
}

void
rift_s_firmware_log_destroy(struct rift_s_firmware_log *log)
{
	if (log == NULL) {
		return;
	}
	SetEvent(log->stop);
	for (int i = 0; i < STOP_TRIES; i++) {
		// Again each time, as it only ends what the thread waits for at this moment.
		CancelSynchronousIo(log->thread);
		if (WaitForSingleObject(log->thread, STOP_WAIT_MS) == WAIT_OBJECT_0) {
			CloseHandle(log->thread);
			CloseHandle(log->stop);
			free(log);
			return;
		}
	}
	// The rest must go on, such as saving the room. The thread ends by itself, so its code and data have to stay.
	HMODULE self;
	GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN,
	                   (LPCWSTR)(void *)firmware_log_run, &self);
	RIFT_S_WARN("The headset's log port is stuck, left alone");
}

#else

struct rift_s_firmware_log *
rift_s_firmware_log_create(void)
{
	return NULL;
}

void
rift_s_firmware_log_destroy(struct rift_s_firmware_log *log)
{
	(void)log;
}

#endif
