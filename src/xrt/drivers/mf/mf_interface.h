// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Media Foundation frameserver interface.
 * @ingroup drv_mf
 */
#pragma once

#include "xrt/xrt_frameserver.h"
#include <wchar.h>

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * Open a camera through the inbox Windows camera driver.
 *
 * @param symbolic_link Device interface path of the camera.
 * @ingroup drv_mf
 */
struct xrt_fs *
mf_fs_create(struct xrt_frame_context *xfctx,
             const wchar_t *symbolic_link,
             const char *product,
             const char *manufacturer,
             const char *serial);

#ifdef __cplusplus
}
#endif
