// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Installs OpenRift for the current user, and removes it.
 *
 * OpenRift-Setup.exe is OpenRift.exe with the driver folder in it as a zip file. It puts the folder into the user's own
 * programs, so neither installing nor updating needs administrator rights, and adds a Start menu entry and one in
 * Windows' list of apps. From then on it is a driver folder like any other: the app in it updates itself the same way as
 * in the standalone version, which is that same folder without the two entries.
 */
#pragma once

#include "app_model.hpp"

#include <filesystem>
#include <string>

namespace openrift::install {

namespace fs = std::filesystem;

//! Class of the app's window, to find it.
inline constexpr wchar_t kAppWindow[] = L"OpenRiftApp";

//! Is this program an OpenRift-Setup.exe?
bool
has_payload();

//! Writes a copy of this program with @p zip in it to @p out.
void
make_setup(const fs::path &zip, const fs::path &out);

//! Where it gets installed.
fs::path
target_folder();

//! Where Windows' list of apps says that it is, empty if it is not installed.
fs::path
installed_folder();
bool
is_installed(const fs::path &folder);

//! Writes the entry in Windows' list of apps, with the version that is in @p folder.
void
write_entry(const fs::path &folder);

/*!
 * Installs what this program has in it, over an older version if there is one. With @p use, SteamVR gets told to use it
 * and Oculus's service is stopped, for which Windows asks. The installed app shows how that went. Throws
 * std::runtime_error with a text for the user.
 */
void
install(bool use);

//! Starts the app in @p folder.
void
start_app(const fs::path &folder);

//! Windows cannot delete a program that runs. This starts a copy of it from elsewhere, to remove @p folder.
void
start_uninstaller(const fs::path &folder);

//! Has SteamVR another copy of the driver than @p folder in its list? Then Oculus and SteamVR stay as they are.
bool
other_copy_in_use(const fs::path &folder);

struct Remove
{
	bool oculus = false; //!< Start Oculus's service again.
	bool power = false;  //!< Put the USB power settings back.
	bool data = false;   //!< Delete the room, settings, logs and recordings too.
};

//! Removes the installed OpenRift. Returns what the user should know, empty if all went well. Throws before it removed anything.
std::string
uninstall(const fs::path &folder, const Remove &what);

//! Deletes the driver's files that files.sha256 lists, and folders that are empty then. Returns whether all are gone.
bool
remove_files(const fs::path &folder);

//! Deletes the copy that start_uninstaller() made, once this program has ended.
void
clean_up_after_exit();

} // namespace openrift::install
