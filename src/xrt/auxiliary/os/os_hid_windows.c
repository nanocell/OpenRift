// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Windows HID implementation on top of the inbox HID class driver.
 *
 * Follows the semantics of the hidraw version: report numbers in the first byte, byte counts as
 * return values, -1 with errno on failure and ENODEV once the device is gone.
 *
 * @ingroup aux_os
 */

#include "xrt/xrt_config_os.h"

#ifdef XRT_OS_WINDOWS

#include "os/os_hid.h"
#include "os/os_time.h"
#include "util/u_misc.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <hidsdi.h>
#include <hidclass.h>
#include <winioctl.h>

//! The class driver drops the oldest reports once its queue is full. IMU reports arrive every 2 ms.
#define HID_INPUT_BUFFERS 512
//! Bound for a single control or output transfer. A healthy headset answers within a few ms.
#define HID_TRANSFER_TIMEOUT_MS 1000

struct hid_windows
{
	struct os_hid_device base;

	HANDLE file;

	//! Reading and commands can come from different threads, so each owns its event.
	HANDLE read_event;
	OVERLAPPED read_overlapped;
	bool read_pending;
	uint8_t *read_buffer;

	CRITICAL_SECTION command_lock;
	HANDLE command_event;
	uint8_t *command_buffer;

	size_t input_length;
	size_t output_length;
	size_t feature_length;
	size_t command_length;

	//! Declared length of each feature report including its number, 0 if there is none or it is not certain.
	uint16_t feature_report_length[256];
};

static int
fail_with(DWORD error)
{
	switch (error) {
	case ERROR_DEVICE_NOT_CONNECTED:
	case ERROR_NO_SUCH_DEVICE:
	case ERROR_DEV_NOT_EXIST:
	case ERROR_BAD_COMMAND:
	case ERROR_INVALID_HANDLE:
	case ERROR_FILE_NOT_FOUND:
	case ERROR_DELETE_PENDING:
	case ERROR_DEVICE_REMOVED: errno = ENODEV; break;
	case ERROR_OPERATION_ABORTED: errno = EINTR; break;
	case ERROR_SEM_TIMEOUT:
	case ERROR_TIMEOUT:
	case WAIT_TIMEOUT: errno = ETIMEDOUT; break;
	case ERROR_GEN_FAILURE: errno = EPIPE; break; // A stalled control transfer.
	case ERROR_ACCESS_DENIED: errno = EACCES; break;
	case ERROR_INVALID_PARAMETER:
	case ERROR_INVALID_USER_BUFFER: errno = EINVAL; break;
	default: errno = EIO; break;
	}
	return -1;
}

static int
hid_windows_read(struct os_hid_device *ohdev, uint8_t *data, size_t length, int milliseconds)
{
	struct hid_windows *hid = (struct hid_windows *)ohdev;
	DWORD count = 0;

	if (!hid->read_pending) {
		HANDLE event = hid->read_event;
		U_ZERO(&hid->read_overlapped);
		hid->read_overlapped.hEvent = event;
		ResetEvent(event);
		if (!ReadFile(hid->file, hid->read_buffer, (DWORD)hid->input_length, NULL, &hid->read_overlapped)) {
			DWORD error = GetLastError();
			if (error != ERROR_IO_PENDING) {
				return fail_with(error);
			}
		}
		hid->read_pending = true;
	}

	DWORD wait = WaitForSingleObject(hid->read_event, milliseconds < 0 ? INFINITE : (DWORD)milliseconds);
	if (wait == WAIT_TIMEOUT) {
		return 0; // The request stays queued and is picked up by the next call.
	}
	if (wait != WAIT_OBJECT_0) {
		return fail_with(GetLastError());
	}

	hid->read_pending = false;
	if (!GetOverlappedResult(hid->file, &hid->read_overlapped, &count, FALSE)) {
		return fail_with(GetLastError());
	}

	// Devices without numbered reports get an extra zero byte on Windows, hidraw has none.
	const uint8_t *source = hid->read_buffer;
	if (count > 0 && source[0] == 0) {
		source++;
		count--;
	}
	if (count > length) {
		count = (DWORD)length;
	}
	memcpy(data, source, count);
	return (int)count;
}

//! Finish an overlapped command. Never returns while the kernel can still write to our buffers.
static bool
finish_command(struct hid_windows *hid, OVERLAPPED *overlapped, BOOL started, DWORD *out_count)
{
	if (!started && GetLastError() != ERROR_IO_PENDING) {
		return false;
	}
	if (WaitForSingleObject(hid->command_event, HID_TRANSFER_TIMEOUT_MS) != WAIT_OBJECT_0) {
		CancelIoEx(hid->file, overlapped);
		if (!GetOverlappedResult(hid->file, overlapped, out_count, TRUE)) {
			if (GetLastError() == ERROR_OPERATION_ABORTED) {
				SetLastError(ERROR_SEM_TIMEOUT);
			}
			return false;
		}
		return true;
	}
	return GetOverlappedResult(hid->file, overlapped, out_count, FALSE);
}

static void
begin_command(struct hid_windows *hid, OVERLAPPED *overlapped)
{
	U_ZERO(overlapped);
	ResetEvent(hid->command_event);
	overlapped->hEvent = hid->command_event;
}

static int
hid_windows_write(struct os_hid_device *ohdev, const uint8_t *data, size_t length)
{
	struct hid_windows *hid = (struct hid_windows *)ohdev;
	if (length == 0 || length > hid->output_length) {
		errno = EINVAL;
		return -1;
	}

	EnterCriticalSection(&hid->command_lock);
	// Windows only accepts full length reports.
	memset(hid->command_buffer, 0, hid->output_length);
	memcpy(hid->command_buffer, data, length);

	OVERLAPPED overlapped;
	DWORD count = 0;
	begin_command(hid, &overlapped);
	BOOL started = WriteFile(hid->file, hid->command_buffer, (DWORD)hid->output_length, NULL, &overlapped);
	bool ok = finish_command(hid, &overlapped, started, &count);
	DWORD error = ok ? ERROR_SUCCESS : GetLastError();
	LeaveCriticalSection(&hid->command_lock);

	return ok ? (int)length : fail_with(error);
}

//! Ask for a feature report with a buffer of @p request bytes. Needs the command lock.
static bool
get_feature_request(struct hid_windows *hid, uint8_t report_num, size_t request, DWORD *out_count)
{
	memset(hid->command_buffer, 0, hid->command_length);
	hid->command_buffer[0] = report_num;

	OVERLAPPED overlapped;
	begin_command(hid, &overlapped);
	BOOL started = DeviceIoControl(hid->file, IOCTL_HID_GET_FEATURE, hid->command_buffer, (DWORD)request,
	                               hid->command_buffer, (DWORD)request, NULL, &overlapped);
	return finish_command(hid, &overlapped, started, out_count);
}

static int
hid_windows_get_feature(struct os_hid_device *ohdev, uint8_t report_num, uint8_t *data, size_t length)
{
	struct hid_windows *hid = (struct hid_windows *)ohdev;
	if (length == 0) {
		errno = EINVAL;
		return -1;
	}

	EnterCriticalSection(&hid->command_lock);

	// Windows passes the length of our buffer on to the device as the length of the request. A device that
	// is asked for more than a report has ends its answer early, with a short packet. A report that fills its
	// last packet exactly, like the 64 bytes of report 0x4A of the Rift S, has no such end and the transfer
	// fails with ERROR_GEN_FAILURE. So ask for exactly the declared length.
	size_t request = hid->feature_report_length[report_num];
	if (request == 0 || request > hid->command_length) {
		request = hid->feature_length;
	}

	DWORD count = 0;
	bool ok = get_feature_request(hid, report_num, request, &count);
	DWORD error = ok ? ERROR_SUCCESS : GetLastError();
	// The class driver itself may insist on room for the longest report.
	if (!ok && request < hid->feature_length &&
	    (error == ERROR_INVALID_PARAMETER || error == ERROR_INVALID_USER_BUFFER ||
	     error == ERROR_INSUFFICIENT_BUFFER)) {
		ok = get_feature_request(hid, report_num, hid->feature_length, &count);
		error = ok ? ERROR_SUCCESS : GetLastError();
	}
	if (ok) {
		if (count > length) {
			count = (DWORD)length;
		}
		memcpy(data, hid->command_buffer, count);
	}
	LeaveCriticalSection(&hid->command_lock);

	return ok ? (int)count : fail_with(error);
}

static int
hid_windows_get_feature_timeout(struct os_hid_device *ohdev, void *data, size_t length, uint32_t timeout)
{
	int ret = -1;
	uint8_t report_num = ((uint8_t *)data)[0];

	for (uint32_t i = 0; i < timeout; i++) {
		ret = hid_windows_get_feature(ohdev, report_num, (uint8_t *)data, length);
		if (ret != -1 || errno != EPIPE) {
			break;
		}
		os_nanosleep(U_TIME_1MS_IN_NS);
	}

	return ret;
}

static int
hid_windows_set_feature(struct os_hid_device *ohdev, const uint8_t *data, size_t length)
{
	struct hid_windows *hid = (struct hid_windows *)ohdev;
	if (length == 0 || length > hid->command_length) {
		errno = EINVAL;
		return -1;
	}

	EnterCriticalSection(&hid->command_lock);
	// The class driver wants at least the longest feature report and sends the length that the
	// report descriptor gives for this report number.
	memset(hid->command_buffer, 0, hid->command_length);
	memcpy(hid->command_buffer, data, length);
	DWORD size = (DWORD)(length > hid->feature_length ? length : hid->feature_length);

	OVERLAPPED overlapped;
	DWORD count = 0;
	begin_command(hid, &overlapped);
	BOOL started =
	    DeviceIoControl(hid->file, IOCTL_HID_SET_FEATURE, hid->command_buffer, size, NULL, 0, NULL, &overlapped);
	bool ok = finish_command(hid, &overlapped, started, &count);
	DWORD error = ok ? ERROR_SUCCESS : GetLastError();
	LeaveCriticalSection(&hid->command_lock);

	return ok ? (int)length : fail_with(error);
}

static int
hid_windows_get_physical_address(struct os_hid_device *ohdev, uint8_t *data, size_t length)
{
	(void)ohdev;
	(void)data;
	(void)length;
	errno = ENOSYS;
	return -1;
}

static void
hid_windows_destroy(struct os_hid_device *ohdev)
{
	struct hid_windows *hid = (struct hid_windows *)ohdev;

	if (hid->read_pending) {
		DWORD count = 0;
		CancelIoEx(hid->file, &hid->read_overlapped);
		GetOverlappedResult(hid->file, &hid->read_overlapped, &count, TRUE);
	}
	if (hid->file != INVALID_HANDLE_VALUE) {
		CloseHandle(hid->file);
	}
	if (hid->read_event != NULL) {
		CloseHandle(hid->read_event);
	}
	if (hid->command_event != NULL) {
		CloseHandle(hid->command_event);
	}
	DeleteCriticalSection(&hid->command_lock);
	free(hid->read_buffer);
	free(hid->command_buffer);
	free(hid);
}

/*!
 * Add up the fields of every feature report in the report descriptor.
 *
 * Too short a length would cut off data without an error, so a report counts as undeclared if its length is not
 * certain. Windows does not tell the size of the elements of an array, nor where there is padding.
 */
static void
read_feature_report_lengths(struct hid_windows *hid, PHIDP_PREPARSED_DATA preparsed, const HIDP_CAPS *caps)
{
	uint32_t bits[256] = {0};
	bool uncertain[256] = {0};

	USHORT count = caps->NumberFeatureValueCaps;
	if (count > 0) {
		HIDP_VALUE_CAPS *values = U_TYPED_ARRAY_CALLOC(HIDP_VALUE_CAPS, count);
		if (values != NULL && HidP_GetValueCaps(HidP_Feature, values, &count, preparsed) == HIDP_STATUS_SUCCESS) {
			for (USHORT i = 0; i < count; i++) {
				if (!values[i].IsAlias) {
					bits[values[i].ReportID] += (uint32_t)values[i].BitSize * values[i].ReportCount;
				}
			}
		}
		free(values);
	}

	count = caps->NumberFeatureButtonCaps;
	if (count > 0) {
		HIDP_BUTTON_CAPS *buttons = U_TYPED_ARRAY_CALLOC(HIDP_BUTTON_CAPS, count);
		if (buttons != NULL &&
		    HidP_GetButtonCaps(HidP_Feature, buttons, &count, preparsed) == HIDP_STATUS_SUCCESS) {
			for (USHORT i = 0; i < count; i++) {
				if (buttons[i].IsAlias) {
					continue;
				}
				bits[buttons[i].ReportID] +=
				    buttons[i].IsRange
				        ? (uint32_t)(buttons[i].Range.UsageMax - buttons[i].Range.UsageMin) + 1
				        : 1;
				// Bit 1 of a main item: one bit per button if set, an array of usages if not.
				if ((buttons[i].BitField & 2) == 0) {
					uncertain[buttons[i].ReportID] = true;
				}
			}
		}
		free(buttons);
	}

	for (size_t i = 0; i < ARRAY_SIZE(bits); i++) {
		uint32_t length = 1 + bits[i] / 8;
		bool certain = bits[i] > 0 && bits[i] % 8 == 0 && !uncertain[i] && length <= UINT16_MAX;
		hid->feature_report_length[i] = certain ? (uint16_t)length : 0;
	}
}

int
os_hid_open_windows(const wchar_t *path, struct os_hid_device **out_hid)
{
	struct hid_windows *hid = U_TYPED_CALLOC(struct hid_windows);
	PHIDP_PREPARSED_DATA preparsed = NULL;
	HIDP_CAPS caps;
	DWORD error = ERROR_SUCCESS;

	InitializeCriticalSection(&hid->command_lock);
	hid->base.read = hid_windows_read;
	hid->base.write = hid_windows_write;
	hid->base.get_feature = hid_windows_get_feature;
	hid->base.get_feature_timeout = hid_windows_get_feature_timeout;
	hid->base.set_feature = hid_windows_set_feature;
	hid->base.get_physical_address = hid_windows_get_physical_address;
	hid->base.destroy = hid_windows_destroy;

	hid->file = CreateFileW(path, GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
	                        OPEN_EXISTING, FILE_FLAG_OVERLAPPED, NULL);
	if (hid->file == INVALID_HANDLE_VALUE) {
		error = GetLastError();
		goto fail;
	}

	if (!HidD_GetPreparsedData(hid->file, &preparsed)) {
		error = GetLastError();
		goto fail;
	}
	NTSTATUS status = HidP_GetCaps(preparsed, &caps);
	if (status == HIDP_STATUS_SUCCESS) {
		read_feature_report_lengths(hid, preparsed, &caps);
	}
	HidD_FreePreparsedData(preparsed);
	if (status != HIDP_STATUS_SUCCESS) {
		error = ERROR_INVALID_DATA;
		goto fail;
	}

	hid->input_length = caps.InputReportByteLength > 0 ? caps.InputReportByteLength : 1;
	hid->output_length = caps.OutputReportByteLength;
	hid->feature_length = caps.FeatureReportByteLength;
	hid->command_length = 1024;
	if (hid->command_length < hid->output_length) {
		hid->command_length = hid->output_length;
	}
	if (hid->command_length < hid->feature_length) {
		hid->command_length = hid->feature_length;
	}
	hid->read_buffer = U_TYPED_ARRAY_CALLOC(uint8_t, hid->input_length);
	hid->command_buffer = U_TYPED_ARRAY_CALLOC(uint8_t, hid->command_length);
	hid->read_event = CreateEventW(NULL, TRUE, FALSE, NULL);
	hid->command_event = CreateEventW(NULL, TRUE, FALSE, NULL);
	if (hid->read_buffer == NULL || hid->command_buffer == NULL || hid->read_event == NULL ||
	    hid->command_event == NULL) {
		error = ERROR_NOT_ENOUGH_MEMORY;
		goto fail;
	}

	// Best effort, the default is 32 reports.
	HidD_SetNumInputBuffers(hid->file, HID_INPUT_BUFFERS);

	*out_hid = &hid->base;
	return 0;

fail:
	hid_windows_destroy(&hid->base);
	fail_with(error);
	return -errno;
}

#endif // XRT_OS_WINDOWS
