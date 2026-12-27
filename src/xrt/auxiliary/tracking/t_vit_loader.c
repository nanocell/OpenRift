// Copyright 2023-2024, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Visual-Inertial Tracking consumer helper.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @author Simon Zeni <simon.zeni@collabora.com>
 * @ingroup aux_tracking
 */

#include "xrt/xrt_config_os.h"
#include "tracking/t_vit_loader.h"
#include "util/u_logging.h"
#include "vit/vit_interface.h"

#include <stdlib.h>

#if defined(XRT_OS_LINUX) || defined(XRT_OS_ANDROID)
#include <dlfcn.h>
#endif

#ifdef XRT_OS_WINDOWS
#include "os/os_time.h" // windows.h

static void *
vit_open(const char *path)
{
	// Resolve the library's own dependencies next to it, not next to vrserver.exe.
	HMODULE module = LoadLibraryExA(path, NULL, LOAD_WITH_ALTERED_SEARCH_PATH);
	if (module == NULL) {
		U_LOG_E("Failed to open VIT library '%s': error %lu", path, GetLastError());
	}
	return (void *)module;
}

static void *
vit_symbol(void *handle, const char *name)
{
	return (void *)GetProcAddress((HMODULE)handle, name);
}

static void
vit_close(void *handle)
{
	FreeLibrary((HMODULE)handle);
}
#else
static void *
vit_open(const char *path)
{
	void *handle = dlopen(path, RTLD_LAZY);
	if (handle == NULL) {
		U_LOG_E("Failed to open VIT library: %s", dlerror());
	}
	return handle;
}

static void *
vit_symbol(void *handle, const char *name)
{
	return dlsym(handle, name);
}

static void
vit_close(void *handle)
{
	dlclose(handle);
}
#endif

static inline bool
vit_get_proc(void *handle, const char *name, void *proc_ptr)
{
	void *proc = vit_symbol(handle, name);
	if (proc == NULL) {
		U_LOG_E("Failed to load symbol %s", name);
		return false;
	}

	*(void **)proc_ptr = proc;
	return true;
}

bool
t_vit_bundle_load(struct t_vit_bundle *vit, const char *path)
{
	vit->handle = vit_open(path);
	if (vit->handle == NULL) {
		return false;
	}

#define GET_PROC(SYM)                                                                                                  \
	do {                                                                                                           \
		if (!vit_get_proc(vit->handle, "vit_" #SYM, &vit->SYM)) {                                              \
			return false;                                                                                  \
		}                                                                                                      \
	} while (0)

	// Get the version first.
	GET_PROC(api_get_version);
	vit->api_get_version(&vit->version.major, &vit->version.minor, &vit->version.patch);

	// Check major version.
	if (vit->version.major != VIT_HEADER_VERSION_MAJOR) {
		U_LOG_E("Incompatible versions: expecting %u.%u.%u but got %u.%u.%u",                 //
		        VIT_HEADER_VERSION_MAJOR, VIT_HEADER_VERSION_MINOR, VIT_HEADER_VERSION_PATCH, //
		        vit->version.major, vit->version.minor, vit->version.patch);
		vit_close(vit->handle);
		return false;
	}

	GET_PROC(tracker_create);
	GET_PROC(tracker_destroy);
	GET_PROC(tracker_has_image_format);
	GET_PROC(tracker_get_supported_extensions);
	GET_PROC(tracker_get_enabled_extensions);
	GET_PROC(tracker_enable_extension);
	GET_PROC(tracker_start);
	GET_PROC(tracker_stop);
	GET_PROC(tracker_reset);
	GET_PROC(tracker_is_running);
	GET_PROC(tracker_push_imu_sample);
	GET_PROC(tracker_push_img_sample);
	GET_PROC(tracker_add_imu_calibration);
	GET_PROC(tracker_add_camera_calibration);
	GET_PROC(tracker_pop_pose);
	GET_PROC(tracker_get_timing_titles);
	GET_PROC(pose_destroy);
	GET_PROC(pose_get_data);
	GET_PROC(pose_get_timing);
	GET_PROC(pose_get_features);
#undef GET_PROC

	// Older backends remain opt-in. Missing optional symbols are not load errors.
	*(void **)&vit->tracker_supports_safe_recreation =
	    vit_symbol(vit->handle, "vit_tracker_supports_safe_recreation");
	*(void **)&vit->pose_get_openrift_numbers = vit_symbol(vit->handle, "vit_pose_get_openrift_numbers");

	return true;
}

void
t_vit_bundle_unload(struct t_vit_bundle *vit)
{
	vit_close(vit->handle);
}
