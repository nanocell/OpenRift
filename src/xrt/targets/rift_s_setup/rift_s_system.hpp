// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What the setup program needs to know about, and do to, the rest of the PC.
 */
#pragma once

#include "os/os_time.h" // windows.h

#include <filesystem>
#include <string>
#include <vector>

namespace rift_s::system {

bool
process_running(const wchar_t *name);

//! Is any part of SteamVR that uses the headset running?
bool
steamvr_running();

enum class OculusService
{
	Missing,
	Stopped,
	Running,
};
OculusService
oculus_service();

/*!
 * Stop Oculus's service and keep it from starting with Windows, or put both back. Windows asks for permission.
 * Only one program can drive the headset at a time.
 */
bool
switch_oculus(bool on, std::string &problem);

/*!
 * Run this program again with administrator rights and wait for its exit code. Windows asks for permission.
 * Returns false, and says why, if it did not run.
 */
bool
run_elevated(const std::wstring &arguments, unsigned long timeout_ms, int &code, std::string &problem);

//! Where this driver keeps its files, empty if Windows does not say.
std::filesystem::path
data_folder();

//! Did this driver switch Oculus's service off?
bool
oculus_switched_off();

//! The part of switch_oculus that runs with administrator rights.
int
switch_oculus_elevated(bool on, unsigned long start_type);

//! SteamVR's installation folder, empty if there is none.
std::filesystem::path
steamvr_folder();

//! Folders of additional drivers that SteamVR loads.
std::vector<std::filesystem::path>
registered_drivers();

//! The folder of this driver. This program is in it, or in its bin/win64.
std::filesystem::path
driver_folder();

//! Is this copy of the driver, or the one in @p folder, in SteamVR's list?
bool
is_registered(const std::filesystem::path &folder = driver_folder());

//! Tell SteamVR to load the driver in @p folder and none of its other copies, or to forget them all.
bool
register_driver(bool on, std::string &problem, const std::filesystem::path &folder = driver_folder());

//! Tell SteamVR to forget the driver in @p folder. Another copy stays in the list.
bool
forget_driver(const std::filesystem::path &folder, std::string &problem);

/*!
 * Takes out of SteamVR's settings what the driver has put there: its background, SteamVR Home being off, a boundary that
 * was hidden for a moment, and the driver's own section. SteamVR has to be closed.
 */
bool
clean_steamvr_settings(std::string &problem);

/*!
 * If SteamVR's background is a picture of another copy of the driver, take the same one from the driver in @p folder. The
 * user's own picture stays. SteamVR has to be closed.
 */
bool
follow_background(const std::filesystem::path &folder, std::string &problem);

/*!
 * Hand the headset to this driver, or back to Oculus: SteamVR's list and Oculus's service together. SteamVR has to be
 * closed. Returns false, and says why, if it did not work.
 */
bool
use_open_driver(std::string &problem, const std::filesystem::path &folder = driver_folder());
bool
use_oculus(std::string &problem);

//! SteamVR turns off drivers after a crash until the user turns them on again.
bool
blocked_by_safe_mode();

} // namespace rift_s::system
