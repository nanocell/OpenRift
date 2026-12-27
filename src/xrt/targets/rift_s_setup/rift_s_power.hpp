// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Windows' power saving for the USB controller that the headset is plugged into.
 */
#pragma once

#include "os/os_time.h" // windows.h

#include <optional>
#include <string>
#include <vector>

namespace rift_s::power {

//! What Windows does to save power in the active power plan. 0 is off.
struct PlanSetting
{
	unsigned long plugged_in = 0;
	unsigned long on_battery = 0;

	bool
	off() const
	{
		return plugged_in == 0 && on_battery == 0;
	}
};

//! A controller, hub or part of the headset that Windows may switch off to save power.
struct Device
{
	std::wstring instance; //!< Device instance ID, in capitals.
	std::wstring name;
	std::optional<bool> may_switch_off; //!< Empty if Windows does not say, or needs administrator rights to.
};

struct Status
{
	bool headset = false;    //!< Is any part of the headset connected?
	bool usb3 = false;       //!< Is the USB 3 half there? The cameras need it.
	bool main_part = false;  //!< The part that answers questions and has the radio.
	bool usb2_hub = false;   //!< The hub of the USB 2 half.
	bool cameras = false;    //!< They are only there once a driver has switched them on.
	bool failed_link = false; //!< Windows shows a USB 3 device somewhere whose connection did not come about.
	std::wstring controller; //!< Name of the USB controller the headset is on.
	std::optional<PlanSetting> link;    //!< USB 3 link power saving. Windows has it for all controllers together.
	std::optional<PlanSetting> suspend; //!< USB selective suspend, also for all controllers together.
	bool other_plans = false; //!< Another power plan than the active one saves power on USB.
	std::vector<Device> devices;        //!< The controller and all between it and the headset.

	//! Nothing that is known here saves power.
	bool
	all_off() const;
};

//! Asking Windows what it may switch off takes long, without @p permissions that stays unknown.
Status
read_status(bool permissions = true);

//! "off", "minimum", ...
const char *
link_power_name(unsigned long value);

//! Is there something to put back?
bool
can_restore();

/*!
 * Turn all power saving of read_status() off, or put back what was set before. Windows asks for permission.
 * The first values are kept in a file, so turning it off twice does not lose them.
 */
bool
change(bool restore, std::string &problem);

//! The part of change() that runs with administrator rights.
int
change_elevated(bool restore, const std::wstring &backup);

} // namespace rift_s::power
