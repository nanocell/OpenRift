// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Finds, downloads and installs new versions of the driver folder that the OpenRift app is in.
 *
 * There are two places to get them from, both of the same GitHub repository. A driver folder that is a git clone of the
 * branch `package` fetches that branch, with the access to GitHub that git has on this PC. Any other folder uses the
 * repository's releases, which works without an account once the repository is public. There is no key in the app. That
 * goes for the installed OpenRift and for the standalone one, see app_install.hpp.
 *
 * The files are first put in a folder of their own and checked against files.sha256. The new OpenRift.exe in there then
 * replaces the driver's files after this one has closed, because Windows does not replace programs that run.
 */
#pragma once

#include "app_model.hpp"

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace openrift::update {

namespace fs = std::filesystem;

struct Offer
{
	Version version;
	std::vector<std::string> news; //!< See news_since().
	std::string id;                //!< A git commit or the address of a file, for the source.
	std::string sha256;            //!< Of that file, if the source tells.
};

//! All functions throw std::runtime_error with a text for the user.
struct Source
{
	virtual ~Source() = default;
	//! For the user, for example "GitHub, with git".
	virtual std::string
	name() const = 0;
	virtual Offer
	latest() = 0;
	//! Puts the files of @p offer into the empty folder @p into. Returns the folder with the driver in it.
	virtual fs::path
	download(const Offer &offer, const fs::path &into) = 0;
	//! After the files were replaced. Text for the installer's log.
	virtual std::string
	installed(const std::string &)
	{
		return {};
	}
};

//! The one that fits this driver folder.
std::unique_ptr<Source>
source_for(const fs::path &driver);

//! For tests: releases from another server than GitHub's.
std::unique_ptr<Source>
releases_from(const std::wstring &latest_url, const std::optional<Version> &installed = {});

//! What version.txt in a driver folder says. Folders from before 0.49.0 have none.
std::optional<Version>
version_of(const fs::path &driver);

//! Where downloads and the notes of installers go.
fs::path
work_folder();

//! Unpacks a zip file. Returns the folder with the driver in it, which may be one below @p into.
fs::path
unpack_driver(const fs::path &zip, const fs::path &into);

//! The files that files.sha256 lists. Paths that lead out of the folder are left out.
std::vector<fs::path>
files_of(const fs::path &folder);

//! Every file that files.sha256 lists has to be there and be right. Other files may be there too, but no links.
void
verify(const fs::path &folder);

/*!
 * Makes @p driver the same as the verified @p fresh: replaces and adds files, and removes those that only the old
 * files.sha256 lists. The user's own files stay. If anything fails, all files are put back before this throws.
 */
void
replace_files(const fs::path &fresh, const fs::path &driver, const fs::path &backup);

//! Downloads and verifies. Returns the folder with the new driver.
fs::path
prepare(Source &source, const Offer &offer);

//! Starts the installer, which waits for this program to close. Close it right after this.
void
start_installer(const fs::path &fresh, const fs::path &driver, const Offer &offer);

//! The installer, a run of the new OpenRift.exe: --install DRIVER PROCESS ID.
int
run_installer(const fs::path &driver, unsigned long process, const std::string &id);

//! For the next take_result(): a line "ok" or "failed", then text for the user.
void
leave_result(const std::string &text);

//! What the last installer had to say, once. Empty if there was none. Also removes its files.
std::string
take_result();

//! SteamVR, or a program in this driver folder that is running, so that its files cannot be replaced. Empty if none is.
std::string
in_use(const fs::path &driver);

bool
checks_by_itself();
bool
set_checks_by_itself(bool on);

} // namespace openrift::update
