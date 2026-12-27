// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
//! @file
//! @brief  Room setup in the headset: forward direction, floor and boundary.
#pragma once

namespace rift_s::room {

//! Setting this event cancels run_setup() in another program, like Esc in its window.
inline constexpr wchar_t kStopEvent[] = L"Local\\openrift_stop_room_setup";

//! Returns the exit code of the program.
int
run_setup();

//! Shows everything for ten seconds without changing the room, and prints what did not work.
int
check();

//! The same over a chequered picture instead of the cameras', and saves what the left eye sees as room-view.bmp.
int
save_view();

} // namespace rift_s::room
