// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Leaves out of a log what would identify somebody's devices or the person, since logs get posted publicly.
 * @ingroup aux_util
 */
#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * From now on @ref u_private_mask writes @p name instead of this text, such as a serial number. Values shorter than five
 * characters or longer than 63 are ignored.
 */
void
u_private_add(const char *value, const char *name);

/*!
 * Replaces in place, in one whole line or message:
 * - what was given to @ref u_private_add, in any case
 * - the radio id of a controller, 16 hex digits or a few less if zeros in front were left out, by "<id 1>" and so on, the
 *   same one each time
 * - the headset's radio address, and shorter ids in lines of the headset's firmware about its radio
 * - the user's name in paths
 * Safe from every thread. The text is cut if it doesn't fit into @p size any more.
 */
void
u_private_mask(char *text, size_t size);

#ifdef __cplusplus
}
#endif
