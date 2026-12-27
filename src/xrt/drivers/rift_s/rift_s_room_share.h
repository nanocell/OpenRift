// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tells other programs how recognising the room has moved everything.
 *
 * Until the cameras have recognised the saved room, head and controllers are shown in a guessed frame. When the room is
 * recognised they all turn and move at once. A program that knows by how much can move its own world along, so nothing
 * jumps in the picture. It is written before any pose in the new frame goes out.
 *
 * The slow correction of small drift is left out, because it is meant to be followed.
 */
#pragma once

#include "xrt/xrt_config_os.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef XRT_OS_WINDOWS
#include "os/os_time.h" // windows.h

struct rift_s_room_moves
{
	uint32_t count; //!< Of the corrections so far.
	//! All of them, one after the other: a turn around the vertical axis, y and w of the quaternion, then a move.
	float turn_y, turn_w;
	float x, y, z;
};

struct rift_s_room_share
{
	volatile LONG sequence; //!< Odd while it is written.
	struct rift_s_room_moves moves;
};

//! Whoever comes first creates it. NULL when that fails. It stays until the program ends.
static inline struct rift_s_room_share *
rift_s_room_share_open(void)
{
	HANDLE handle = CreateFileMappingW(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0, sizeof(struct rift_s_room_share),
	                                   L"Local\\rifts_room_moves_1");
	return handle == NULL ? NULL
	                      : (struct rift_s_room_share *)MapViewOfFile(handle, FILE_MAP_ALL_ACCESS, 0, 0,
	                                                                  sizeof(struct rift_s_room_share));
}

//! Only for the tracker, one thread at a time.
static inline void
rift_s_room_share_write(struct rift_s_room_share *share, const struct rift_s_room_moves *moves)
{
	InterlockedIncrement(&share->sequence);
	share->moves = *moves;
	InterlockedIncrement(&share->sequence);
}

//! False when it was being written all the while. The next picture is early enough then.
static inline bool
rift_s_room_share_read(struct rift_s_room_share *share, struct rift_s_room_moves *out)
{
	for (int i = 0; i < 100; i++) {
		const LONG before = InterlockedCompareExchange(&share->sequence, 0, 0);
		*out = share->moves;
		MemoryBarrier();
		if ((before & 1) == 0 && InterlockedCompareExchange(&share->sequence, 0, 0) == before) {
			return true;
		}
	}
	return false;
}
#endif
