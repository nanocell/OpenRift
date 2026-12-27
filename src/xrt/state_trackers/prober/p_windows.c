// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Device enumeration through the Windows device tree.
 *
 * Only reads what Plug and Play already knows: no device is opened, so probing never disturbs a
 * headset or an unrelated device.
 *
 * @ingroup st_prober
 */

#include "p_prober.h"

#include "os/os_time.h" // windows.h
#include "util/u_misc.h"

#include <initguid.h>
#include <setupapi.h>
#include <cfgmgr32.h>

#include <stdlib.h>
#include <string.h>
#include <wchar.h>

DEFINE_GUID(HID_INTERFACE, 0x4D1E55B2, 0xF16F, 0x11CF, 0x88, 0xCB, 0x00, 0x11, 0x11, 0x00, 0x00, 0x30);
DEFINE_GUID(SENSOR_CAMERA_INTERFACE, 0x24E552D7, 0x6523, 0x47F7, 0xA6, 0x47, 0xD3, 0x46, 0x5B, 0xF1, 0xF5, 0xCA);
DEFINE_GUID(CAMERA_INTERFACE, 0xE5323777, 0xF976, 0x4F5B, 0x9B, 0x55, 0xB9, 0x46, 0x99, 0xC4, 0x6E, 0x44);
DEFINE_GUID(CAPTURE_INTERFACE, 0x65E8773D, 0x8F56, 0x11D0, 0xA3, 0xB9, 0x00, 0xA0, 0xC9, 0x22, 0x31, 0x96);

static bool
is_prefix(const wchar_t *id, const wchar_t *prefix)
{
	return _wcsnicmp(id, prefix, wcslen(prefix)) == 0;
}

//! Read "VID_xxxx&PID_xxxx" and the optional "&MI_xx" of a device instance ID.
static bool
parse_instance(const wchar_t *id, uint16_t *out_vid, uint16_t *out_pid, int *out_iface)
{
	unsigned vid = 0, pid = 0, iface = 0;
	if (!is_prefix(id, L"USB\\VID_") || swscanf(id + 8, L"%4x&", &vid) != 1 || !is_prefix(id + 12, L"&PID_") ||
	    swscanf(id + 17, L"%4x", &pid) != 1) {
		return false;
	}
	*out_vid = (uint16_t)vid;
	*out_pid = (uint16_t)pid;
	*out_iface = -1;
	if (is_prefix(id + 21, L"&MI_") && swscanf(id + 25, L"%2x", &iface) == 1) {
		*out_iface = (int)iface;
	}
	return true;
}

static char *
to_utf8(const wchar_t *text)
{
	int size = WideCharToMultiByte(CP_UTF8, 0, text, -1, NULL, 0, NULL, NULL);
	char *out = U_TYPED_ARRAY_CALLOC(char, size > 0 ? size : 1);
	if (size > 0) {
		WideCharToMultiByte(CP_UTF8, 0, text, -1, out, size, NULL, NULL);
	}
	return out;
}

static struct prober_device *
find_device(struct prober *p, DEVINST node)
{
	for (size_t i = 0; i < p->device_count; i++) {
		if (p->devices[i].base.bus == XRT_BUS_TYPE_USB && p->devices[i].windows_node == node) {
			return &p->devices[i];
		}
	}
	return NULL;
}

/*!
 * Walk from a HID collection or camera up to the USB device it belongs to, noting the number of the
 * USB interface on the way.
 */
static struct prober_device *
find_owner(struct prober *p, DEVINST node, int *out_iface)
{
	*out_iface = 0;
	for (int depth = 0; depth < 5; depth++) {
		wchar_t id[MAX_DEVICE_ID_LEN];
		uint16_t vid, pid;
		int iface;
		if (CM_Get_Device_IDW(node, id, MAX_DEVICE_ID_LEN, 0) == CR_SUCCESS &&
		    parse_instance(id, &vid, &pid, &iface)) {
			if (iface < 0) {
				return find_device(p, node);
			}
			*out_iface = iface;
		}
		if (CM_Get_Parent(&node, node, 0) != CR_SUCCESS) {
			break;
		}
	}
	return NULL;
}

static void
probe_usb_devices(struct prober *p, HDEVINFO set)
{
	SP_DEVINFO_DATA info = {.cbSize = sizeof(info)};
	for (DWORD i = 0; SetupDiEnumDeviceInfo(set, i, &info); i++) {
		wchar_t id[MAX_DEVICE_ID_LEN];
		uint16_t vid, pid;
		int iface;
		if (CM_Get_Device_IDW(info.DevInst, id, MAX_DEVICE_ID_LEN, 0) != CR_SUCCESS ||
		    !parse_instance(id, &vid, &pid, &iface) || iface >= 0) {
			continue;
		}

		struct prober_device *pdev = NULL;
		if (p_dev_get_usb_dev(p, 0, (uint16_t)(i + 1), vid, pid, &pdev) != 0) {
			continue;
		}
		pdev->windows_node = info.DevInst;

		// The last part of the ID is the serial number, or a generated text with '&' in it.
		const wchar_t *serial = wcsrchr(id, L'\\');
		serial = serial != NULL ? serial + 1 : L"";
		pdev->usb.serial = to_utf8(wcschr(serial, L'&') == NULL ? serial : L"");

		// Reading the real strings would mean opening the hub, these IDs identify the parts.
		const wchar_t *manufacturer = L"";
		const wchar_t *product = L"USB device";
		if (vid == 0x2833) {
			manufacturer = L"Oculus VR";
			product = pid == 0x0051 ? L"Rift S" : pid == 0x4051 ? L"Rift S Sensor" : L"Oculus device";
		}
		pdev->usb.manufacturer = to_utf8(manufacturer);
		pdev->usb.product = to_utf8(product);
	}
}

typedef void (*interface_func_t)(struct prober *p, DEVINST node, const wchar_t *path);

static void
for_each_interface(struct prober *p, const GUID *guid, interface_func_t func)
{
	HDEVINFO set = SetupDiGetClassDevsW(guid, NULL, NULL, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
	if (set == INVALID_HANDLE_VALUE) {
		return;
	}

	SP_DEVICE_INTERFACE_DATA iface = {.cbSize = sizeof(iface)};
	for (DWORD i = 0; SetupDiEnumDeviceInterfaces(set, NULL, guid, i, &iface); i++) {
		DWORD size = 0;
		SetupDiGetDeviceInterfaceDetailW(set, &iface, NULL, 0, &size, NULL);
		if (size == 0) {
			continue;
		}
		SP_DEVICE_INTERFACE_DETAIL_DATA_W *detail =
		    (SP_DEVICE_INTERFACE_DETAIL_DATA_W *)U_TYPED_ARRAY_CALLOC(uint8_t, size);
		SP_DEVINFO_DATA info = {.cbSize = sizeof(info)};
		detail->cbSize = sizeof(*detail);
		if (SetupDiGetDeviceInterfaceDetailW(set, &iface, detail, size, NULL, &info)) {
			func(p, info.DevInst, detail->DevicePath);
		}
		free(detail);
	}
	SetupDiDestroyDeviceInfoList(set);
}

static void
add_hid(struct prober *p, DEVINST node, const wchar_t *path)
{
	int iface;
	struct prober_device *pdev = find_owner(p, node, &iface);
	if (pdev == NULL) {
		return;
	}
	U_ARRAY_REALLOC_OR_FREE(pdev->winhids, struct prober_winhid, (pdev->num_winhids + 1));
	struct prober_winhid *winhid = &pdev->winhids[pdev->num_winhids++];
	winhid->hid_iface = iface;
	winhid->path = _wcsdup(path);
}

static void
add_camera(struct prober *p, DEVINST node, const wchar_t *path)
{
	int iface;
	struct prober_device *pdev = find_owner(p, node, &iface);
	if (pdev != NULL && pdev->num_camera_paths < ARRAY_SIZE(pdev->camera_paths)) {
		pdev->camera_paths[pdev->num_camera_paths++] = _wcsdup(path);
	}
}

int
p_windows_probe(struct prober *p)
{
	HDEVINFO set = SetupDiGetClassDevsW(NULL, L"USB", NULL, DIGCF_PRESENT | DIGCF_ALLCLASSES);
	if (set == INVALID_HANDLE_VALUE) {
		return -1;
	}
	probe_usb_devices(p, set);
	SetupDiDestroyDeviceInfoList(set);

	for_each_interface(p, &HID_INTERFACE, add_hid);
	// The Oculus software sets the Rift S cameras up as sensor cameras, which hides them from the usual list.
	for_each_interface(p, &SENSOR_CAMERA_INTERFACE, add_camera);
	for_each_interface(p, &CAMERA_INTERFACE, add_camera);
	// Older camera stacks only register the general capture category.
	for_each_interface(p, &CAPTURE_INTERFACE, add_camera);
	return 0;
}
