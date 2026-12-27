// Copyright 2020, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  A minimal way to include Windows.h.
 * @author Rylie Pavlik <rylie.pavlik@collabora.com>
 * @ingroup xrt_iface
 */

#pragma once

#include "xrt_config_os.h"

#ifdef XRT_OS_WINDOWS
#ifndef NOBITMAP
#define NOBITMAP
#endif // !NOBITMAP


#ifndef NOHELP
#define NOHELP
#endif // !NOHELP

#ifndef NOMCX
#define NOMCX
#endif // !NOMCX

#ifndef NOMINMAX
#define NOMINMAX
#endif // !NOMINMAX

#ifndef NOSERVICE
#define NOSERVICE
#endif // !NOSERVICE

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif // !WIN32_LEAN_AND_MEAN

#include <windows.h>

// Old 16 bit leftovers that clash with ordinary variable names.
#undef near
#undef far
#undef small
// The SDK headers write FAR and NEAR, which expand to the names that were just removed.
#undef FAR
#undef NEAR
#define FAR
#define NEAR

#endif // XRT_OS_WINDOWS
