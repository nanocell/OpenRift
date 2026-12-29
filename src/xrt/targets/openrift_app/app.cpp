// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  OpenRift, the app on the PC: the state of the headset, USB and controllers, settings, and updates.
 *
 * Usage: OpenRift.exe
 *        OpenRift.exe --pictures FOLDER   saves every page with made-up states as pictures
 *        OpenRift.exe --make-setup ZIP OUT   makes an OpenRift-Setup.exe that installs the driver folder in ZIP
 *        OpenRift.exe --uninstall   what Windows' list of apps starts
 * The other arguments are for the parts that run with administrator rights and for installing updates.
 */
#include "app_install.hpp"
#include "app_state.hpp"
#include "app_ui.hpp"
#include "app_update.hpp"

#include "rift_s_headset.hpp"
#include "rift_s_room.hpp"
#include "rift_s_system.hpp"

#include "util/u_private.h"

#include "openvr.h"
#include "../../drivers/rift_s/rift_s_firmware_log_switch.h"
#include "../../state_trackers/steamvr_drv/ovrd_dashboard.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_early_start.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_island_sound.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_theme.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_vr_view.hpp"

#define IS_32 // Otherwise dbt.h wants the word "far".
#include <dbt.h>
#include <dwmapi.h>
#include <shellapi.h>
#include <wincodec.h>
#include <windowsx.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <ctime>
#include <memory>

using namespace openrift;
using namespace openrift::colour;
using Microsoft::WRL::ComPtr;
namespace fs = std::filesystem;
namespace sys = rift_s::system;
namespace power = rift_s::power;
namespace pairing = rift_s::pairing;

namespace {

constexpr const wchar_t *kClass = install::kAppWindow, *kSetupClass = L"OpenRiftSetup";
const wchar_t *const kArrow = MAKEINTRESOURCEW(32512), *const kFinger = MAKEINTRESOURCEW(32649);
constexpr UINT kChanged = WM_APP + 1; //!< Something new to show.
constexpr UINT kInstall = WM_APP + 2; //!< Close, the installer waits.
constexpr UINT_PTR kMoveTimer = 1, kUpdateTimer = 2;
constexpr float kSideWidth = 212, kMinWidth = 940, kMinHeight = 640, kSetupWidth = 700, kSetupHeight = 600;

enum class Page
{
	Home,
	Usb,
	Controllers,
	Room,
	Advanced,
	Updates,
};
struct PageInfo
{
	Page page;
	const char *name;
	const wchar_t *glyph;
};
constexpr PageInfo kPages[] = {
    {Page::Home, "Home", icon::kHome},           {Page::Usb, "USB", icon::kUsb},
    {Page::Controllers, "Controllers", icon::kController}, {Page::Room, "Room and theme", icon::kRoom},
    {Page::Advanced, "Advanced", icon::kSettings}, {Page::Updates, "Updates", icon::kUpdate},
};

//! What is chosen in the files that the driver reads.
struct Choices
{
	RiftSTheme theme = RiftSTheme::Island;
	int volume = 0;
	bool close_dashboard = true, vr_view = false, early_start = true, update_checks = true;
	bool headset_log = false; //!< For finding faults only.

	static Choices
	read()
	{
		const auto theme = rift_s_theme_read();
		return {theme ? theme->theme : RiftSTheme::Island,
		        rift_s_island_volume(),
		        rift_s_closes_dashboard(),
		        rift_s_vr_view_forced(),
		        rift_s_starts_early(),
		        update::checks_by_itself(),
		        rift_s_firmware_log_is_on()};
	}
};

enum class UpdateStep
{
	NotChecked,
	Checking,
	Newest,
	Downloading,
	Ready,
	Failed,
};
struct UpdateState
{
	UpdateStep step = UpdateStep::NotChecked;
	update::Offer offer;
	fs::path fresh;      //!< The downloaded folder.
	std::string problem;
	std::string checked; //!< When.
	std::string source;
};

struct Notice
{
	Level level = Level::Good;
	std::string text;
};

//! The window of OpenRift-Setup.exe and of the uninstaller, which has one page of its own.
struct Setup
{
	enum Kind
	{
		None, //!< This is the app.
		Install,
		Uninstall,
		Removed,
	} kind = None;
	fs::path folder;
	std::optional<Version> before; //!< The installed version.
	bool can_oculus = false, can_power = false, can_data = false;
	bool use = true; //!< When installing.
	install::Remove remove;
};

//! Everything that a page shows.
struct View
{
	Setup setup;
	State state;
	Choices choices;
	UpdateState update;
	std::optional<Version> installed;
	std::string busy; //!< What is being done, empty if nothing.
	bool can_stop = false;
	Notice notice;
};

//! What the pages can do. Without a window, for the pictures, nothing happens.
struct Actions
{
	std::function<void(Fix)> fix = [](Fix) {};
	std::function<void()> use_oculus = [] {}, restore_power = [] {}, refresh = [] {}, room_setup = [] {}, stop = [] {},
	                      check_update = [] {}, install_update = [] {}, open_logs = [] {}, open_project = [] {}, close_notice = [] {};
	std::function<void(uint32_t)> pair = [](uint32_t) {};
	std::function<void(const Choices &)> choose = [](const Choices &) {};
	std::function<void(Page)> go = [](Page) {};
	std::function<void()> do_setup = [] {}, close = [] {};
	std::function<void(const Setup &)> choose_setup = [](const Setup &) {};
};

D2D1_COLOR_F
level_colour(Level level)
{
	return level == Level::Good        ? kGood
	       : level == Level::Attention ? kWarn
	       : level == Level::Busy      ? kAccent
	                                   : kFaint;
}

std::string
narrow(const std::wstring &text)
{
	std::string out(text.size() * 3, '\0');
	const int size =
	    WideCharToMultiByte(CP_UTF8, 0, text.data(), int(text.size()), out.data(), int(out.size()), nullptr, nullptr);
	out.resize(size_t(std::max(size, 0)));
	return out;
}

//! Messages with a path in them end up in screenshots, so without the user's name.
std::string
without_names(const std::string &text)
{
	char out[4096];
	snprintf(out, sizeof(out), "%s", text.c_str());
	u_private_mask(out, sizeof(out));
	return out;
}

std::string
clock_text()
{
	const std::time_t now = std::time(nullptr);
	char text[32] = "";
	if (const std::tm *t = std::localtime(&now))
		std::strftime(text, sizeof(text), "%H:%M", t);
	return text;
}

//! "5 minutes ago"
std::string
ago(int64_t seconds)
{
	auto count = [](int64_t n, const char *unit) {
		return std::to_string(n) + " " + unit + (n == 1 ? "" : "s") + " ago";
	};
	return seconds < 60      ? "just now"
	       : seconds < 3600  ? count(seconds / 60, "minute")
	       : seconds < 86400 ? count(seconds / 3600, "hour")
	                         : count(seconds / 86400, "day");
}

/*
 *
 * The pages.
 *
 */

//! Has to exist as long as the zones that it has put into the Ui, because these call it.
class Pages
{
	Ui &ui;
	const View &v;
	const Actions &act;
	ID2D1RenderTarget *target;
	ID2D1Bitmap *splash;
	float x = 0, y = 0, w = 0; //!< Where the next thing goes.

	bool
	free() const
	{
		return v.busy.empty();
	}

	void
	heading(const char *words)
	{
		ui.text(words, {x, y, w, 24}, 15, kSoft, true);
		y += 32;
	}

	//! A line of a card: a mark, a name, and what about it.
	void
	row(Rect r, Level level, const std::string &name, const std::string &value, float name_width = 220,
	    const std::string &tip = "")
	{
		if (!tip.empty()) {
			const Rect mark{r.x + 10, r.y + r.h / 2 - 12, 24, 24};
			ui.symbol(icon::kWarning, mark, 17, level_colour(level));
			ui.tip("tip " + name, r, mark, tip);
		} else if (level == Level::Busy)
			ui.spinner(r.x + 22, r.y + r.h / 2, 7, kAccent);
		else
			ui.dot(r.x + 22, r.y + r.h / 2, 5, level_colour(level));
		ui.text(name, {r.x + 44, r.y, name_width - 8, r.h}, 14, kSoft);
		ui.text(value, {r.x + 44 + name_width, r.y, r.w - 44 - name_width - 18, r.h}, 14, kText);
	}

	struct Row
	{
		Level level;
		std::string name, value, tip = {}; //!< With a tip it gets a warning icon.
	};
	void
	rows(const std::vector<Row> &list, float name_width = 220)
	{
		const float height = 42;
		ui.box({x, y, w, height * float(list.size())}, kCard);
		for (size_t i = 0; i < list.size(); i++) {
			if (i > 0)
				ui.box({x + 18, y, w - 36, 1}, kEdge, 0);
			row({x, y, w, height}, list[i].level, list[i].name, list[i].value, name_width, list[i].tip);
			y += height;
		}
		y += 20;
	}

	//! A square with a symbol, a name, a state and a line about it. Pressing it goes to its page.
	void
	tile(Rect r, const wchar_t *glyph, Level level, const char *name, const std::string &title, const std::string &detail,
	     Page page, int percent = -1)
	{
		const bool lit = ui.zone(std::string("tile ") + name, r, [this, page] { act.go(page); });
		ui.box(r, lit ? rgb(0x2b3545) : kCard);
		ui.box({r.x + 16, r.y + 16, 44, 44}, kBack, 10);
		const Rect mark{r.x + 16, r.y + 16, 44, 44};
		const auto mark_colour = level_colour(level == Level::Neutral ? Level::Busy : level);
		if (glyph == icon::kHeadset)
			ui.vr_headset(mark, mark_colour);
		else
			ui.symbol(glyph, mark, 20, mark_colour);
		ui.text(name, {r.x + 74, r.y + 14, r.w - 90, 18}, 12.5f, kSoft);
		ui.text(title, {r.x + 74, r.y + 32, r.w - 90, 26}, 17, kText, true);
		if (percent >= 0) {
			const Rect bar{r.x + 16, r.bottom() - 18, r.w - 32, 5};
			ui.box(bar, kLit, 2.5f);
			ui.box({bar.x, bar.y, std::max(bar.w * float(percent) / 100, 5.f), bar.h}, percent <= 15 ? kWarn : kGood, 2.5f);
			ui.text(detail, {r.x + 16, r.y + 66, r.w - 32, 20}, 13, kSoft);
		} else {
			ui.wrapped(detail, r.x + 16, r.y + 68, r.w - 32, 13, kSoft);
		}
	}

	void
	picture(Rect r, float radius, float dark, float place = 0.5f)
	{
		// Fills the rectangle, and cuts off what does not fit: the top for a place of 1, the bottom for 0.
		const auto size = splash->GetSize();
		const float scale = std::max(r.w / size.width, r.h / size.height);
		const float sw = r.w / scale, sh = r.h / scale, sx = (size.width - sw) / 2, sy = (size.height - sh) * place;
		ComPtr<ID2D1Factory> factory;
		ComPtr<ID2D1RoundedRectangleGeometry> shape;
		ComPtr<ID2D1Layer> layer;
		target->GetFactory(factory.GetAddressOf());
		factory->CreateRoundedRectangleGeometry({{r.x, r.y, r.right(), r.bottom()}, radius, radius}, shape.GetAddressOf());
		target->CreateLayer(nullptr, layer.GetAddressOf());
		target->PushLayer(D2D1::LayerParameters(D2D1::InfiniteRect(), shape.Get()), layer.Get());
		target->DrawBitmap(splash, D2D1::RectF(r.x, r.y, r.right(), r.bottom()), 1,
		                   D2D1_BITMAP_INTERPOLATION_MODE_LINEAR, D2D1::RectF(sx, sy, sx + sw, sy + sh));
		// Dark on the left, where the words are.
		const D2D1_GRADIENT_STOP stops[] = {{0, rgb(0x151920, dark)}, {0.45f, rgb(0x151920, dark * 0.75f)}, {1, rgb(0x151920, 0)}};
		ComPtr<ID2D1GradientStopCollection> collection;
		ComPtr<ID2D1LinearGradientBrush> shade;
		target->CreateGradientStopCollection(stops, 3, collection.GetAddressOf());
		target->CreateLinearGradientBrush({{r.x, r.y}, {r.right(), r.y}}, collection.Get(), shade.GetAddressOf());
		target->FillRectangle({r.x, r.y, r.right(), r.bottom()}, shade.Get());
		target->PopLayer();
	}

	const char *
	fix_name(Fix fix)
	{
		switch (fix) {
		case Fix::UseOpenDriver: return "Use the open driver";
		case Fix::TurnPowerSavingOff: return "Turn power saving off";
		case Fix::StartSteamVR: return "Start SteamVR";
		default: return "";
		}
	}

	std::string
	usb_state(Level &level)
	{
		const Facts &f = v.state.facts;
		if (!f.headset) {
			level = Level::Neutral;
			return "Not connected";
		}
		if (!f.whole()) {
			level = f.part_missing() ? Level::Attention : Level::Busy;
			return level == Level::Busy ? "Starting" : f.usb3 ? "A part is missing" : "USB 3 half missing";
		}
		level = f.power_known && f.power_saving ? Level::Attention : Level::Good;
		return level == Level::Good ? "All good" : "Power saving on";
	}

	void
	hand_tile(Rect r, const Hand &hand, bool left)
	{
		const Facts &f = v.state.facts;
		const bool live = hand_is_live(hand, f.steamvr_running);
		const char *name = left ? "Left controller" : "Right controller";
		std::string title, detail;
		Level level = Level::Neutral;
		if (hand.paired == false) {
			title = "Not paired";
			detail = "Pair it on the Controllers page.";
			level = Level::Attention;
		} else if (hand.percent >= 0) {
			title = std::to_string(hand.percent) + "%";
			detail = live ? "In use" : "Measured " + ago(hand.age);
			level = hand.percent <= 15 ? Level::Attention : live ? Level::Good : Level::Neutral;
		} else {
			title = hand.paired ? "Paired" : "Not known yet";
			detail = "The battery level comes once SteamVR runs.";
			level = hand.paired ? Level::Good : Level::Neutral;
		}
		tile(r, icon::kController, level, name, title, detail, Page::Controllers,
		     hand.paired == false ? -1 : hand.percent);
	}

	void
	home()
	{
		const Facts &f = v.state.facts;
		const Summary s = summarize(f);
		if (splash) {
			const Rect banner{x, y, w, 112};
			picture(banner, 14, 0, 0.36f);
			y += banner.h + 16;
		}
		const Rect hero{x, y, w, s.fix == Fix::None ? 112.f : 168.f};
		ui.box(hero, kCard, 14);
		if (s.level == Level::Busy)
			ui.spinner(x + 38, y + 43, 10, kAccent);
		else {
			const auto c = level_colour(s.level);
			ui.dot(x + 38, y + 43, 14, c);
			ui.symbol(s.level == Level::Good ? icon::kCheck : s.level == Level::Attention ? icon::kWarning : icon::kInfo,
			          {x + 24, y + 29, 28, 28}, 14, kDark);
			if (s.replug)
				ui.tip("tip hero", hero, {x + 24, y + 29, 28, 62}, kReplugTip); // Below the words.
		}
		ui.text(s.title, {x + 66, y + 22, w - 90, 42}, 25, kText, true);
		ui.wrapped(s.detail, x + 66, y + 66, std::min(w - 90, 560.f), 14, kSoft);
		if (s.fix != Fix::None)
			ui.button("fix", fix_name(s.fix), x + 66, y + 114, true, free(), [this, fix = s.fix] { act.fix(fix); });
		y += hero.h + 16;

		const float half = (w - 16) / 2, height = 116;
		Level usb_level;
		const std::string usb = usb_state(usb_level);
		tile({x, y, half, height}, icon::kHeadset,
		     !f.headset   ? Level::Neutral
		     : !f.whole() ? usb_level
		                  : Level::Good,
		     "Headset", !f.headset ? "Not connected" : f.tracking_fresh ? "Tracking" : f.whole() ? "Connected" : usb,
		     !f.headset         ? "Windows does not see the Rift S."
		     : f.tracking_fresh ? (f.room == "found" ? "Your room is recognized." : "Your room is not recognized yet.")
		     : f.whole()        ? "Rift S, with its USB 2 and USB 3 half."
		     : f.usb3           ? "Not every part of the Rift S is there."
		                        : "Rift S, with its USB 2 half only.",
		     Page::Usb);
		tile({x + half + 16, y, half, height}, icon::kUsb, usb_level, "USB", usb,
		     f.power_known ? (f.power_saving ? "Windows may switch parts of USB off." : "Windows saves no power on it.")
		                   : "Windows does not say whether it saves power.",
		     Page::Usb);
		y += height + 16;
		hand_tile({x, y, half, height}, f.left, true);
		hand_tile({x + half + 16, y, half, height}, f.right, false);
		y += height + 16;

		const Rect driver{x, y, w, 72};
		const bool used = f.registered && !f.oculus_running;
		ui.box(driver, kCard);
		ui.box({x + 16, y + 14, 44, 44}, kBack, 10);
		ui.symbol(icon::kChip, {x + 16, y + 14, 44, 44}, 20, used ? kGood : kAccent);
		ui.text(used ? "Open driver " + (v.installed ? v.installed->text() : std::string("without a version"))
		             : f.oculus_installed ? "Oculus driver"
		                                  : "No driver in use",
		        {x + 74, y + 13, w - 330, 24}, 16, kText, true);
		ui.text(std::string("SteamVR is ") + (!f.steamvr_found ? "not installed" : f.steamvr_running ? "running" : "closed") +
		            ", the Oculus service " +
		            (!f.oculus_installed ? "is not installed" : f.oculus_running ? "is running" : "is stopped"),
		        {x + 74, y + 37, w - 330, 20}, 13, kSoft);
		if (f.registered) {
			const char *words = "Go back to Oculus";
			ui.button("oculus", words, driver.right() - 52 - ui.width_of(words, 14, true), y + 18, false,
			          free() && !f.steamvr_running && f.oculus_installed, [this] { act.use_oculus(); });
		}
		y += driver.h + 20;
	}

	void
	usb()
	{
		const Facts &f = v.state.facts;
		const auto &u = v.state.usb;
		const bool starting = f.headset && !f.whole() && !f.part_missing();
		auto part = [&](bool there, const char *yes, const char *no) {
			return std::pair{there ? Level::Good : !f.headset ? Level::Neutral : starting ? Level::Busy : Level::Attention,
			                 std::string(there ? yes : !f.headset ? "Not connected" : starting ? "Starting" : no)};
		};
		heading("Parts of the headset");
		const auto main = part(f.main_part, "Connected", "Missing"), hub2 = part(f.usb2_hub, "Connected", "Missing"),
		           hub3 = part(f.usb3, "Connected", "Missing, so the cameras cannot work");
		auto tip = [&](bool there) { return std::string(!there && f.part_missing() ? kReplugTip : ""); };
		std::vector<Row> list{{main.first, "Headset", main.second, tip(f.main_part)},
		                      {hub2.first, "USB 2 half", hub2.second, tip(f.usb2_hub)},
		                      {hub3.first, "USB 3 half", hub3.second, tip(f.usb3)},
		                      {f.cameras ? Level::Good : Level::Neutral, "Cameras",
		                       f.cameras ? "On" : "Off, the driver switches them on when SteamVR starts"}};
		if (f.headset)
			list.push_back({Level::Neutral, "USB controller", narrow(u.controller)});
		if (f.failed_link && !f.usb3)
			list.push_back({Level::Attention, "Windows", "Reports a USB 3 connection that did not come about"});
		rows(list);

		heading("Windows' power saving on USB");
		auto plan = [](const std::optional<power::PlanSetting> &setting, auto name) {
			if (!setting)
				return std::pair{Level::Neutral, std::string("Not offered by Windows here")};
			if (setting->off())
				return std::pair{Level::Good, std::string("Off")};
			const std::string plugged = name(setting->plugged_in), battery = name(setting->on_battery);
			if (plugged == battery)
				return std::pair{Level::Attention, plugged == "on" ? std::string("On") : "On, " + plugged};
			return std::pair{Level::Attention, "Plugged in: " + plugged + ". On battery: " + battery};
		};
		const auto link = plan(u.link, power::link_power_name);
		const auto suspend = plan(u.suspend, [](unsigned long value) { return value ? "on" : "off"; });
		std::vector<Row> saving{{link.first, "USB 3 link power saving", link.second},
		                        {suspend.first, "USB selective suspend", suspend.second}};
		if (f.other_plans_save)
			saving.push_back({Level::Attention, "Other power plans", "Save power on USB when Windows changes to them"});
		int unknown = 0;
		for (const auto &device : u.devices) {
			if (!device.may_switch_off)
				unknown++;
			else
				saving.push_back({*device.may_switch_off ? Level::Attention : Level::Good, narrow(device.name),
				                  *device.may_switch_off ? "Windows may switch it off to save power" : "Always on"});
		}
		if (!f.headset)
			saving.push_back({Level::Neutral, "The headset's devices", "Shown when the headset is connected"});
		else if (unknown == int(u.devices.size()))
			saving.push_back({Level::Neutral, "The headset's devices", "Windows does not say"});
		rows(saving, 300);

		const bool anything = f.power_saving || f.other_plans_save;
		float at = x;
		at += ui.button("power off", "Turn power saving off", at, y, anything, free() && f.headset && anything,
		                [this] { act.fix(Fix::TurnPowerSavingOff); }) +
		      12;
		if (v.state.can_restore_power)
			at += ui.button("power back", "Put back the old settings", at, y, false, free(), [this] { act.restore_power(); }) +
			      12;
		ui.button("refresh", "Check again", at, y, false, free(), [this] { act.refresh(); });
		y += 48;
		y += ui.wrapped("Power saving can make the headset drop out. Windows asks for permission to change it, and the settings "
		                "from before are kept, so that you can put them back. The power plan counts for all USB controllers of "
		                "this PC.",
		                x, y, w, 13, kSoft) +
		     20;
	}

	void
	controllers()
	{
		const Facts &f = v.state.facts;
		const float half = (w - 16) / 2;
		for (const bool left : {true, false}) {
			const Rect r{left ? x : x + half + 16, y, half, 244};
			const Hand &hand = left ? f.left : f.right;
			const bool live = hand_is_live(hand, f.steamvr_running);
			ui.box(r, kCard, 14);
			ui.text(left ? "Left" : "Right", {r.x + 20, r.y + 16, r.w - 40, 26}, 18, kText, true);
			const char *state = live                    ? "In use"
			                    : hand.paired == true  ? "Paired"
			                    : hand.paired == false ? "Not paired"
			                                           : "Not in use";
			ui.text(state, {r.x + 20, r.y + 16, r.w - 40, 26}, 14,
			        live || hand.paired == true ? kGood : hand.paired == false ? kWarn : kSoft, true, Align::Right);
			const bool known = hand.percent >= 0;
			ui.text(known ? std::to_string(hand.percent) + "%" : "-", {r.x + 20, r.y + 54, r.w - 40, 48}, 38, kText, true);
			const Rect bar{r.x + 20, r.y + 112, r.w - 40, 8};
			ui.box(bar, kLit, 4);
			if (known)
				ui.box({bar.x, bar.y, std::max(bar.w * float(hand.percent) / 100, 8.f), 8}, hand.percent <= 15 ? kWarn : kGood,
				       4);
			ui.text(!known ? "The battery level comes once SteamVR runs." : live ? "Battery now" : "Measured " + ago(hand.age),
			        {r.x + 20, r.y + 128, r.w - 40, 20}, 13, kSoft);
			const uint32_t kind = left ? pairing::kLeft : pairing::kRight;
			ui.button(left ? "pair left" : "pair right", left ? "Pair the left controller" : "Pair the right controller",
			          r.x + 20, r.y + 186, hand.paired == false,
			          free() && f.main_part && !f.steamvr_running && !f.oculus_running, [this, kind] { act.pair(kind); });
		}
		y += 264;
		const std::string hint = f.steamvr_running    ? "Close SteamVR to pair a controller."
		                         : f.oculus_running   ? "Switch to the open driver on the Home page to pair a controller."
		                         : !f.main_part       ? "Connect the headset to pair a controller."
		                         : !v.state.radio_problem.empty() ? v.state.radio_problem
		                                              : "Pairing starts here and ends with two buttons on the controller: MENU "
		                                                "and Y on the left one, OCULUS and B on the right one. Hold them until "
		                                                "its light flashes.";
		y += ui.wrapped(hint, x, y, w, 14, kSoft) + 20;
	}

	void
	room()
	{
		const Facts &f = v.state.facts;
		heading("Room");
		const Rect setup{x, y, w, 88};
		ui.box(setup, kCard);
		ui.text("Room setup", {x + 20, y + 16, w - 220, 24}, 16, kText, true);
		ui.wrapped(f.steamvr_running ? "Sets the floor, the boundary and where the front is. It goes on in the headset."
		                             : "Sets the floor, the boundary and where the front is. Start SteamVR first.",
		           x + 20, y + 44, w - 240, 13, kSoft);
		const char *words = "Start room setup";
		ui.button("room setup", words, setup.right() - 56 - ui.width_of(words, 14, true), y + 26, true,
		          free() && f.steamvr_running && f.registered, [this] { act.room_setup(); });
		y += setup.h + 24;

		heading("What you see when no game runs");
		struct Theme
		{
			RiftSTheme theme;
			const char *name, *detail;
		};
		const Theme themes[] = {{RiftSTheme::Island, "Island", "Sand, sea and mountains, with animals"},
		                        {RiftSTheme::Still, "Island, still", "The same without movement"},
		                        {RiftSTheme::Grid, "Floor grid", "A dark, calm space"},
		                        {RiftSTheme::Home, "SteamVR Home", "Valve's own surroundings"}};
		const float half = (w - 16) / 2;
		for (int i = 0; i < 4; i++) {
			const auto &t = themes[i];
			const Rect r{x + float(i % 2) * (half + 16), y + float(i / 2) * 84, half, 72};
			const bool chosen = v.choices.theme == t.theme;
			const bool lit = ui.zone(std::string("theme ") + t.name, r, [this, t] {
				Choices c = v.choices;
				c.theme = t.theme;
				act.choose(c);
			});
			ui.box(r, lit ? rgb(0x2b3545) : kCard);
			if (chosen)
				ui.frame(r, kAccent, 2);
			ui.text(t.name, {r.x + 20, r.y + 12, r.w - 60, 24}, 15, kText, true);
			ui.text(t.detail, {r.x + 20, r.y + 37, r.w - 40, 20}, 13, kSoft);
			if (chosen)
				ui.symbol(icon::kCheck, {r.right() - 40, r.y + 12, 24, 24}, 15, kAccent);
		}
		y += 176;

		heading("Sounds of the island");
		const Rect volume{x, y, w, 60};
		ui.box(volume, kCard);
		ui.slider("volume", {x + 14, y, w - 110, 60}, float(v.choices.volume) / 100, [this](float value) {
			Choices c = v.choices;
			c.volume = int(std::lround(std::clamp(value, 0.f, 1.f) * 20)) * 5;
			if (c.volume != v.choices.volume)
				act.choose(c);
		});
		ui.text(v.choices.volume ? std::to_string(v.choices.volume) + "%" : "Off", {volume.right() - 90, y, 70, 60}, 15, kText,
		        true, Align::Right);
		y += 80;
	}

	void
	switch_row(const char *title, const char *detail, bool on, bool Choices::*what)
	{
		const float width = w - 120, height = 44 + ui.wrapped_height(detail, width, 13) + 14;
		const Rect r{x, y, w, height};
		ui.box(r, kCard);
		ui.toggle(title, r, on, [this, what] {
			Choices c = v.choices;
			c.*what = !(c.*what);
			act.choose(c);
		});
		ui.text(title, {x + 20, y + 14, width, 24}, 15, kText, true);
		ui.wrapped(detail, x + 20, y + 42, width, 13, kSoft);
		y += height + 12;
	}

	void
	advanced()
	{
		heading("Ways around what SteamVR does by itself");
		switch_row("Close SteamVR's menu when it opens by itself",
		           "It does when SteamVR starts and after some games have loaded. It stays when you open it yourself.",
		           v.choices.close_dashboard, &Choices::close_dashboard);
		switch_row("Force VR View Window open on start", "That is SteamVR's window on this PC with what the headset shows.",
		           v.choices.vr_view, &Choices::vr_view);
		switch_row("Start the island before your room is recognized",
		           "The boundary is hidden until its place is known, so mind the walls for the first seconds.",
		           v.choices.early_start, &Choices::early_start);
		y += 8;
		heading("Logs");
		y += ui.wrapped("The driver writes down what it does. Nothing is sent anywhere. If you share logs, send only the files that "
		                "end in .log. Others in that folder can have pictures of your room or numbers of your devices in them.", x, y, w, 14, kSoft) + 14;
		ui.button("logs", "Open the folder with the logs", x, y, false, true, [this] { act.open_logs(); });
		y += 56;
		heading("Debug");
		switch_row("Debug: the headset's USB log",
		           "Only for finding out why the headset loses its USB connection, so leave it off otherwise. The driver then "
		           "copies the headset's own log into rift-s-driver.log. It follows within seconds, also while SteamVR runs. "
		           "The headset's menu has a switch of its own under Tuning, and the driver logs while either is on.",
		           v.choices.headset_log, &Choices::headset_log);
	}

	void
	updates()
	{
		const auto &u = v.update;
		const Facts &f = v.state.facts;
		const Rect r{x, y, w, 150};
		ui.box(r, kCard, 14);
		ui.text("Installed version", {x + 24, y + 18, 300, 20}, 13, kSoft);
		ui.text(v.installed ? v.installed->text() : "Unknown", {x + 24, y + 38, 400, 44}, 32, kText, true);
		std::string line;
		D2D1_COLOR_F c = kSoft;
		switch (u.step) {
		case UpdateStep::NotChecked: line = "Not checked for a newer one yet."; break;
		case UpdateStep::Checking: line = "Looking for a newer version..."; break;
		case UpdateStep::Newest: line = "This is the newest version. Checked at " + u.checked + "."; c = kGood; break;
		case UpdateStep::Downloading: line = "Downloading version " + u.offer.version.text() + "..."; break;
		case UpdateStep::Ready:
			line = "Version " + u.offer.version.text() + " is downloaded and ready to install.";
			c = kAccent;
			break;
		case UpdateStep::Failed: line = "The check did not work."; c = kWarn; break;
		}
		const bool working = u.step == UpdateStep::Checking || u.step == UpdateStep::Downloading;
		if (working)
			ui.spinner(x + 32, y + 109, 7, kAccent);
		ui.text(line, {x + (working ? 50.f : 24.f), y + 98, w - 280, 22}, 14, c, u.step == UpdateStep::Ready);
		if (!u.source.empty())
			ui.text("From " + u.source, {x + w - 324, y + 18, 300, 20}, 13, kSoft, false, Align::Right);
		if (u.step == UpdateStep::Ready) {
			const char *words = "Install and restart the app";
			ui.button("install", words, r.right() - 60 - ui.width_of(words, 14, true), y + 92, true,
			          free() && !f.steamvr_running, [this] { act.install_update(); });
		} else {
			const char *words = "Check now";
			ui.button("check", words, r.right() - 60 - ui.width_of(words, 14, true), y + 92, false, free() && !working,
			          [this] { act.check_update(); });
		}
		y += r.h + 16;
		if (u.step == UpdateStep::Ready && f.steamvr_running)
			y += ui.wrapped("Close SteamVR to install it.", x, y, w, 14, kWarn) + 16;
		if (u.step == UpdateStep::Failed)
			y += ui.wrapped(u.problem, x, y, w, 14, kSoft) + 16;
		if (u.step == UpdateStep::Ready && !u.offer.news.empty()) {
			heading("What is new");
			for (const auto &news : u.offer.news) {
				const bool point = news.rfind("- ", 0) == 0;
				if (point)
					ui.dot(x + 8, y + 10, 2.5f, kSoft);
				y += ui.wrapped(point ? news.substr(2) : news, x + (point ? 20.f : 0.f), y, w - 20, point ? 14.f : 15.f,
				                point ? kSoft : kText, !point) +
				     8;
			}
			y += 12;
		}
		switch_row("Look for updates automatically",
		           "When the app starts and every six hours while it is open, but not while SteamVR runs. A new version is "
		           "downloaded, and installed when you press the button.",
		           v.choices.update_checks, &Choices::update_checks);

		y += 8;
		const char *before = "All versions and the source code:", *link = "github.com/nanocell/OpenRift";
		const float at = x + ui.width_of(before, 14) + 6;
		const Rect place{at, y, ui.width_of(link, 14) + 2, 24};
		ui.text(before, {x, y, at - x + 2, 24}, 14, kSoft);
		if (ui.zone("project", place, [this] { act.open_project(); }, 4))
			ui.box({at, y + 21, place.w, 1}, kAccent, 0);
		ui.text(link, place, 14, kAccent);
		y += 24 + 20;
	}

	void
	side(Page page, float height)
	{
		ui.box({0, 0, kSideWidth, height}, kSide, 0);
		ui.text("OpenRift", {24, 20, kSideWidth - 40, 40}, 25, kText, true);
		float at = 84;
		for (const auto &p : kPages) {
			const Rect r{12, at, kSideWidth - 24, 42};
			const bool here = p.page == page, lit = ui.zone(std::string("page ") + p.name, r, [this, q = p.page] { act.go(q); });
			if (here || lit)
				ui.box(r, here ? kAccent : kCard, 8);
			const auto c = here ? kDark : kText;
			ui.symbol(p.glyph, {r.x + 10, r.y, 28, r.h}, 17, c);
			ui.text(p.name, {r.x + 48, r.y, r.w - 70, r.h}, 14.5f, c, here);
			if (p.page == Page::Updates && v.update.step == UpdateStep::Ready)
				ui.dot(r.right() - 16, r.y + r.h / 2, 5, here ? kDark : kAccent);
			at += 46;
		}
		ui.text(v.installed ? "Version " + v.installed->text() : "", {24, height - 60, kSideWidth - 40, 20}, 12.5f, kFaint);
		ui.text("By Van Aarde Krynauw", {24, height - 40, kSideWidth - 40, 20}, 12.5f, kSoft);
	}

	//! At the bottom: what is being done, or how it went.
	float
	bottom_bar(float left, float width, float height)
	{
		const bool busy = !v.busy.empty();
		const std::string &words = busy ? v.busy : v.notice.text;
		if (words.empty())
			return 0;
		const float room = busy && v.can_stop ? 110.f : busy ? 0.f : 50.f;
		const float text_width = width - 76 - room, text_height = ui.wrapped_height(words, text_width, 14);
		const Rect r{left, height - text_height - 28 - 20, width, text_height + 28};
		ui.box({left - 32, r.y - 12, width + 64, height - r.y + 12}, kBack, 0);
		ui.box(r, kLit);
		if (busy)
			ui.spinner(r.x + 28, r.y + r.h / 2, 8, kAccent);
		else
			ui.symbol(v.notice.level == Level::Good ? icon::kCheck : icon::kWarning, {r.x + 12, r.y, 32, r.h}, 17,
			          level_colour(v.notice.level));
		ui.wrapped(words, r.x + 54, r.y + 14, text_width, 14, kText);
		if (busy && v.can_stop)
			ui.button("stop", "Stop", r.right() - 88, r.y + r.h / 2 - 18, true, true, [this] { act.stop(); });
		else if (!busy) {
			const Rect close{r.right() - 42, r.y + r.h / 2 - 15, 30, 30};
			if (ui.zone("close notice", close, [this] { act.close_notice(); }))
				ui.box(close, kFaint, 6);
			ui.symbol(L"\uE711", close, 12, kText);
		}
		return height - r.y + 12;
	}

	void
	setup_switch(const char *title, const char *detail, bool on, const std::function<void(Setup &)> &change)
	{
		const float width = w - 110, height = 38 + ui.wrapped_height(detail, width, 13) + 12;
		const Rect r{x, y, w, height};
		ui.box(r, kCard);
		ui.toggle(title, r, on, [this, change] {
			if (!free())
				return;
			Setup s = v.setup;
			change(s);
			act.choose_setup(s);
		});
		ui.text(title, {x + 18, y + 10, width, 24}, 14.5f, kText, true);
		ui.wrapped(detail, x + 18, y + 36, width, 13, kSoft);
		y += height + 10;
	}

	void
	setup(float width, float height)
	{
		const Setup &s = v.setup;
		const bool playing = v.state.facts.steamvr_running;
		if (splash)
			picture({0, 0, width, 130}, 0, 0.8f, 0.36f);
		ui.text("OpenRift", {32, 30, 400, 70}, 40, kText, true);
		x = 32;
		w = width - 64;
		bottom_bar(x, w, height);
		y = 150;
		const std::string version = v.installed ? v.installed->text() : "";
		auto title = [&](const std::string &words) {
			ui.text(words, {x, y, w, 34}, 22, kText, true);
			y += 42;
		};
		auto words = [&](const std::string &text, D2D1_COLOR_F c = kSoft) { y += ui.wrapped(text, x, y, w, 14, c) + 14; };
		const char *button = "Close";
		switch (s.kind) {
		case Setup::Install:
			title(!s.before              ? "Install version " + version
			      : *s.before == *v.installed ? "Install version " + version + " again"
			      : *s.before < *v.installed  ? "Update from " + s.before->text() + " to " + version
			                                  : "Replace " + s.before->text() + " with the older " + version);
			words("The open driver that runs the Rift S in SteamVR, without the Oculus software. It is installed for you only, "
			      "in " + rift_s_theme_utf8(s.folder) + ".");
			setup_switch("Use it in SteamVR right away",
			             "Tells SteamVR to load the driver. If the Oculus software is on this PC, Windows asks for permission to "
			             "stop its service. You can go back to Oculus in the app.",
			             s.use, [](Setup &c) { c.use = !c.use; });
			button = !s.before || *s.before == *v.installed ? "Install" : *s.before < *v.installed ? "Update" : "Replace";
			break;
		case Setup::Uninstall:
			title("Remove OpenRift");
			words(s.can_data ? "SteamVR gets its own background and its Home back, and does not load the driver any more."
			                 : "SteamVR uses another copy of the driver on this PC. That one stays as it is, with its settings.");
			if (s.can_oculus)
				setup_switch("Go back to Oculus", "Starts the Oculus service again. Windows asks for permission.", s.remove.oculus,
				             [](Setup &c) { c.remove.oculus = !c.remove.oculus; });
			if (s.can_power)
				setup_switch("Put the USB power settings back", "As they were before OpenRift. Windows asks for permission.",
				             s.remove.power, [](Setup &c) { c.remove.power = !c.remove.power; });
			if (s.can_data)
				setup_switch("Delete my data too", "The room that was learned, settings, logs and recordings. This cannot be undone.",
				             s.remove.data, [](Setup &c) { c.remove.data = !c.remove.data; });
			button = "Remove";
			break;
		default:
			title("OpenRift is removed");
			if (!s.remove.data)
				words("Your room, settings and recordings are still on this PC, for when you install it again.");
			break;
		}
		if (s.kind == Setup::Removed) {
			ui.button("close", button, x, y + 6, true, true, [this] { act.close(); });
			return;
		}
		if (playing)
			words("Close SteamVR first.", kWarn);
		const float next = ui.button("go", button, x, y + 6, true, free() && !playing && v.state.facts.read,
		                             [this] { act.do_setup(); });
		ui.button("cancel", "Cancel", x + next + 12, y + 6, false, free(), [this] { act.close(); });
	}

public:
	Pages(Ui &u, const View &view, const Actions &actions, ID2D1RenderTarget *t, ID2D1Bitmap *picture)
	    : ui(u), v(view), act(actions), target(t), splash(picture)
	{
	}

	//! Returns how far the page can be scrolled.
	float
	draw(Page page, float scroll)
	{
		const auto size = target->GetSize();
		target->Clear(kBack);
		if (v.setup.kind != Setup::None) {
			setup(size.width, size.height);
			return 0;
		}
		if (splash && !v.state.facts.read) { // At the start, until there is something to show.
			picture({0, 0, size.width, size.height}, 0, 0.8f);
			ui.text("OpenRift", {60, size.height / 2 - 50, 600, 70}, 54, kText, true);
			ui.spinner(74, size.height / 2 + 50, 10, kAccent);
			return 0;
		}
		side(page, size.height);
		x = kSideWidth + 32;
		w = std::min(size.width - x - 32, 980.f);
		const float bar = bottom_bar(x, w, size.height), top = 76;
		for (const auto &p : kPages)
			if (p.page == page)
				ui.text(p.name, {x, 20, w, 40}, 25, kText, true);
		const Rect inside{kSideWidth, top, size.width - kSideWidth, size.height - top - bar};
		ui.push_clip(inside);
		y = top + 4 - scroll;
		switch (page) {
		case Page::Home: home(); break;
		case Page::Usb: usb(); break;
		case Page::Controllers: controllers(); break;
		case Page::Room: room(); break;
		case Page::Advanced: advanced(); break;
		case Page::Updates: updates(); break;
		}
		ui.pop_clip();
		const float length = y + scroll - top, more = std::max(length - inside.h, 0.f);
		if (more > 0) {
			const float share = inside.h / length;
			ui.box({size.width - 10, top + scroll * share, 5, std::max(inside.h * share, 30.f)}, kLit, 2.5f);
		}
		return more;
	}
};

/*
 *
 * Pictures.
 *
 */

ComPtr<IWICBitmapSource>
load_splash(IWICImagingFactory *wic)
{
	ComPtr<IWICBitmapSource> none;
	HRSRC found = FindResourceW(nullptr, MAKEINTRESOURCEW(2), MAKEINTRESOURCEW(10) /* RT_RCDATA */);
	HGLOBAL loaded = found ? LoadResource(nullptr, found) : nullptr;
	if (!loaded || !wic)
		return none;
	ComPtr<IWICStream> stream;
	ComPtr<IWICBitmapDecoder> decoder;
	ComPtr<IWICBitmapFrameDecode> frame;
	ComPtr<IWICFormatConverter> converted;
	ComPtr<IWICBitmap> kept;
	if (FAILED(wic->CreateStream(stream.GetAddressOf())) ||
	    FAILED(stream->InitializeFromMemory(static_cast<BYTE *>(LockResource(loaded)), SizeofResource(nullptr, found))) ||
	    FAILED(wic->CreateDecoderFromStream(stream.Get(), nullptr, WICDecodeMetadataCacheOnLoad, decoder.GetAddressOf())) ||
	    FAILED(decoder->GetFrame(0, frame.GetAddressOf())) || FAILED(wic->CreateFormatConverter(converted.GetAddressOf())) ||
	    FAILED(converted->Initialize(frame.Get(), GUID_WICPixelFormat32bppPBGRA, WICBitmapDitherTypeNone, nullptr, 0,
	                                 WICBitmapPaletteTypeCustom)) ||
	    FAILED(wic->CreateBitmapFromSource(converted.Get(), WICBitmapCacheOnLoad, kept.GetAddressOf())))
		return none;
	return kept;
}

struct Drawing
{
	ComPtr<ID2D1Factory> d2d;
	ComPtr<IWICImagingFactory> wic;
	ComPtr<IWICBitmapSource> splash;

	Drawing()
	{
		if (FAILED(D2D1CreateFactory(D2D1_FACTORY_TYPE_SINGLE_THREADED, d2d.GetAddressOf())))
			throw std::runtime_error("Direct2D is not available.");
		CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(wic.GetAddressOf()));
		splash = load_splash(wic.Get());
	}
};

State
sample()
{
	State s;
	Facts &f = s.facts;
	f.read = f.steamvr_found = f.registered = f.oculus_installed = true;
	f.headset = f.main_part = f.usb2_hub = f.usb3 = f.power_known = true;
	f.left = {85, 3700, true};
	f.right = {60, 3700, true};
	s.usb.headset = s.usb.usb3 = true;
	s.usb.controller = L"USB 3.1 eXtensible Host Controller";
	s.usb.link = s.usb.suspend = power::PlanSetting{0, 0};
	s.usb.devices = {{L"1", L"USB 3.1 eXtensible Host Controller", false}, {L"2", L"USB Root Hub (USB 3.0)", false}};
	s.can_restore_power = true;
	return s;
}

int
save_pictures(const fs::path &folder)
{
	Drawing drawing;
	Ui ui;
	Actions nothing;
	std::error_code error;
	fs::create_directories(folder, error);
	int failed = 0;
	auto save = [&](const wchar_t *name, Page page, const View &view) {
		const bool in_setup = view.setup.kind != Setup::None;
		const float scale = 2, width = in_setup ? kSetupWidth : 1100, height = in_setup ? kSetupHeight : 760;
		ComPtr<IWICBitmap> bitmap;
		ComPtr<ID2D1RenderTarget> target;
		ComPtr<ID2D1Bitmap> splash;
		drawing.wic->CreateBitmap(UINT(width * scale), UINT(height * scale), GUID_WICPixelFormat32bppPBGRA,
		                          WICBitmapCacheOnLoad, bitmap.GetAddressOf());
		const auto properties = D2D1::RenderTargetProperties(
		    D2D1_RENDER_TARGET_TYPE_SOFTWARE, D2D1::PixelFormat(DXGI_FORMAT_B8G8R8A8_UNORM, D2D1_ALPHA_MODE_PREMULTIPLIED),
		    96 * scale, 96 * scale);
		if (FAILED(drawing.d2d->CreateWicBitmapRenderTarget(bitmap.Get(), properties, target.GetAddressOf()))) {
			failed++;
			return;
		}
		if (drawing.splash)
			target->CreateBitmapFromWicBitmap(drawing.splash.Get(), nullptr, splash.GetAddressOf());
		target->BeginDraw();
		ui.begin(target.Get());
		Pages(ui, view, nothing, target.Get(), splash.Get()).draw(page, 0);
		ui.end();
		HRESULT result = target->EndDraw();

		ComPtr<IWICStream> stream;
		ComPtr<IWICBitmapEncoder> encoder;
		ComPtr<IWICBitmapFrameEncode> frame;
		drawing.wic->CreateStream(stream.GetAddressOf());
		drawing.wic->CreateEncoder(GUID_ContainerFormatPng, nullptr, encoder.GetAddressOf());
		const bool ok = SUCCEEDED(result) &&
		                SUCCEEDED(stream->InitializeFromFilename((folder / name).c_str(), GENERIC_WRITE)) &&
		                SUCCEEDED(encoder->Initialize(stream.Get(), WICBitmapEncoderNoCache)) &&
		                SUCCEEDED(encoder->CreateNewFrame(frame.GetAddressOf(), nullptr)) &&
		                SUCCEEDED(frame->Initialize(nullptr)) && SUCCEEDED(frame->WriteSource(bitmap.Get(), nullptr)) &&
		                SUCCEEDED(frame->Commit()) && SUCCEEDED(encoder->Commit());
		failed += !ok;
	};

	View good;
	good.state = sample();
	good.choices = {RiftSTheme::Island, 60, true, false, true, true};
	good.installed = Version::parse(OPENRIFT_VERSION);
	good.update.step = UpdateStep::Newest;
	good.update.checked = "18:20";
	good.update.source = "GitHub, with git";
	save(L"home-ready.png", Page::Home, good);
	save(L"usb-good.png", Page::Usb, good);
	save(L"controllers.png", Page::Controllers, good);
	save(L"advanced.png", Page::Advanced, good);
	ui.hover = "project";
	save(L"updates-newest.png", Page::Updates, good);
	ui.hover.clear();

	View playing = good;
	playing.state.facts.steamvr_running = playing.state.facts.tracking_fresh = playing.state.facts.cameras = true;
	playing.state.facts.room = "found";
	playing.state.facts.left = {85, 30, {}};
	playing.state.facts.right = {12, 30, {}};
	save(L"home-playing.png", Page::Home, playing);
	save(L"room.png", Page::Room, playing);

	View saving = good;
	saving.state.facts.power_saving = saving.state.facts.other_plans_save = true;
	saving.state.usb.link = power::PlanSetting{2, 3};
	saving.state.usb.devices[1].may_switch_off = true;
	saving.state.can_restore_power = false;
	save(L"home-power-saving.png", Page::Home, saving);
	save(L"usb-power-saving.png", Page::Usb, saving);

	View half = good;
	half.state.facts.usb3 = false;
	half.state.facts.half_seconds = 100;
	save(L"home-half.png", Page::Home, half);
	save(L"usb-half.png", Page::Usb, half);
	ui.hover = "tip hero";
	save(L"home-half-tip.png", Page::Home, half);
	ui.hover = "tip USB 3 half";
	save(L"usb-half-tip.png", Page::Usb, half);
	ui.hover.clear();
	half.state.facts.half_seconds = 5;
	save(L"usb-starting.png", Page::Usb, half);

	View pairing_now = good;
	pairing_now.state.facts.left = {-1, 0, false};
	pairing_now.busy = "Hold MENU and Y together on the left controller until its light flashes.";
	pairing_now.can_stop = true;
	save(L"controllers-pairing.png", Page::Controllers, pairing_now);

	View update = good;
	update.update.step = UpdateStep::Ready;
	update.update.offer.version = *Version::parse("0.50.0");
	update.update.offer.news = {"0.50.0", "- An example of what a new version brings."};
	save(L"updates-ready.png", Page::Updates, update);

	View start = good;
	start.state = {};
	save(L"start.png", Page::Home, start);

	View setup = good;
	setup.setup.kind = Setup::Install;
	setup.setup.folder = L"C:\\Users\\You\\AppData\\Local\\Programs\\OpenRift";
	save(L"setup-install.png", Page::Home, setup);
	setup.setup.kind = Setup::Uninstall;
	setup.setup.can_oculus = setup.setup.can_power = setup.setup.can_data = true;
	setup.setup.remove = {true, true, false};
	save(L"setup-remove.png", Page::Home, setup);
	setup.setup.kind = Setup::Removed;
	save(L"setup-removed.png", Page::Home, setup);
	return failed;
}

/*
 *
 * The window.
 *
 */

class App
{
	HWND window = nullptr;
	Drawing drawing;
	Ui ui;
	ComPtr<ID2D1HwndRenderTarget> target;
	ComPtr<ID2D1Bitmap> splash;
	Actions act;
	View view;
	std::optional<Pages> pages; //!< The last drawing. What its zones do refers to it.
	Page page = Page::Home;
	float scroll = 0, more = 0;
	std::string dragging, down_on;
	bool tracking_mouse = false, timer = false;
	HDEVNOTIFY devices = nullptr;

	// Shared with the threads.
	std::mutex mutex;
	std::string busy;
	bool can_stop = false;
	Notice notice;
	UpdateState update;
	std::atomic<bool> stop{false}, installing{false}, removed{false};
	HANDLE stop_room = CreateEventW(nullptr, TRUE, FALSE, rift_s::room::kStopEvent);

	std::thread job, updater;
	std::atomic<bool> job_runs{false}, updater_runs{false};
	std::unique_ptr<Watcher> watcher;

	void
	changed()
	{
		PostMessageW(window, kChanged, 0, 0);
	}

	void
	say(Notice n)
	{
		std::lock_guard lock(mutex);
		n.text = without_names(n.text);
		notice = std::move(n);
	}

	void
	doing(const std::string &what, bool stoppable)
	{
		{
			std::lock_guard lock(mutex);
			busy = what;
			can_stop = stoppable;
		}
		changed();
	}

	//! Does one thing at a time beside the window. @p work returns what to say, or throws.
	void
	start(const std::string &what, bool stoppable, std::function<std::string()> work)
	{
		if (job_runs || installing)
			return;
		if (job.joinable())
			job.join();
		job_runs = true;
		stop = false;
		ResetEvent(stop_room);
		say({});
		doing(what, stoppable);
		job = std::thread([this, work = std::move(work)] {
			Notice result;
			try {
				result.text = work();
			} catch (const std::exception &problem) {
				result = {Level::Attention, problem.what()};
			}
			say(result);
			job_runs = false;
			watcher->look_again();
			doing("", false);
		});
	}

	static void
	need(bool ok, const std::string &problem)
	{
		if (!ok)
			throw std::runtime_error(problem);
	}

	void
	fix(Fix what)
	{
		switch (what) {
		case Fix::UseOpenDriver:
			start("Switching to the open driver. Windows may ask for permission to stop the Oculus service.", false, [] {
				std::string problem;
				need(sys::use_open_driver(problem), problem);
				return "The open driver is in use. You can start SteamVR.";
			});
			break;
		case Fix::TurnPowerSavingOff:
			start("Turning USB power saving off. Windows asks for permission.", false, [] {
				std::string problem;
				need(power::change(false, problem), problem);
				return "USB power saving is off. Restart Windows once to be sure that every USB device follows.";
			});
			break;
		case Fix::StartSteamVR: open(L"steam://rungameid/250820"); break;
		case Fix::None: break;
		}
	}

	void
	open(const std::wstring &what)
	{
		if (INT_PTR(ShellExecuteW(window, L"open", what.c_str(), nullptr, nullptr, SW_SHOWNORMAL)) <= 32) {
			say({Level::Attention, "Windows could not open that."});
			changed();
		}
	}

	void
	pair(uint32_t kind)
	{
		const bool left = kind == pairing::kLeft;
		start("Preparing the headset...", true, [this, kind, left] {
			struct Pause
			{
				Watcher &watcher;
				explicit Pause(Watcher &w) : watcher(w)
				{
					watcher.pause(true);
				}
				~Pause()
				{
					watcher.pause(false);
				}
			} pause(*watcher);
			const auto result = rift_s::pair(
			    kind,
			    [&](rift_s::PairStep step) {
				    if (step == rift_s::PairStep::Found)
					    doing("Found it, pairing...", false);
				    else
					    doing(left ? "Hold MENU and Y together on the left controller until its light flashes."
					               : "Hold OCULUS and B together on the right controller until its light flashes.",
					          true);
			    },
			    [this] { return stop.load(); });
			const std::string name = left ? "The left controller" : "The right controller";
			return result == rift_s::PairResult::Paired    ? name + " is paired and ready to use."
			       : result == rift_s::PairResult::Already ? name + " is already paired with the headset."
			                                               : std::string("Stopped. Nothing was changed.");
		});
	}

	//! Room setup is a part of RiftS-Setup.exe. Its window would only be in the way, so it gets none.
	void
	room_setup()
	{
		start("Put the headset on, room setup goes on in there.", true, [this] {
			const auto program = sys::driver_folder() / "RiftS-Setup.exe";
			SECURITY_ATTRIBUTES inherit = {sizeof(inherit), nullptr, TRUE};
			HANDLE read = nullptr, write = nullptr;
			need(CreatePipe(&read, &write, &inherit, 0), "Room setup did not start.");
			SetHandleInformation(read, HANDLE_FLAG_INHERIT, 0);
			STARTUPINFOW startup = {};
			startup.cb = sizeof(startup);
			startup.dwFlags = STARTF_USESTDHANDLES;
			startup.hStdOutput = startup.hStdError = write;
			PROCESS_INFORMATION info = {};
			std::wstring command = L"\"" + program.wstring() + L"\" room";
			const BOOL ok = CreateProcessW(program.c_str(), command.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr,
			                               program.parent_path().c_str(), &startup, &info);
			CloseHandle(write);
			std::string text;
			if (ok) {
				char buffer[512];
				for (DWORD size = 0; ReadFile(read, buffer, sizeof(buffer), &size, nullptr) && size > 0;)
					text.append(buffer, size);
				WaitForSingleObject(info.hProcess, INFINITE);
			}
			CloseHandle(read);
			need(ok, "Room setup did not start.");
			DWORD code = 1;
			GetExitCodeProcess(info.hProcess, &code);
			CloseHandle(info.hThread);
			CloseHandle(info.hProcess);
			if (code == 0)
				return std::string("Your room is set.");
			if (stop)
				return std::string("Stopped. Your previous boundary stays.");
			// It says what is wrong if it cannot even begin.
			while (!text.empty() && (text.back() == '\n' || text.back() == '\r'))
				text.pop_back();
			text = text.substr(text.rfind('\n') + 1);
			throw std::runtime_error(text.empty() || text.rfind("Put the headset on", 0) == 0
			                             ? "Room setup did not finish. Your previous boundary stays."
			                             : text);
		});
	}

	void
	check_update()
	{
		if (updater_runs || installing)
			return;
		{
			std::lock_guard lock(mutex);
			if (update.step == UpdateStep::Ready)
				return;
			update.step = UpdateStep::Checking;
		}
		if (updater.joinable())
			updater.join();
		updater_runs = true;
		changed();
		updater = std::thread([this] {
			UpdateState next;
			try {
				const auto driver = sys::driver_folder();
				const auto source = update::source_for(driver);
				next.source = source->name();
				next.offer = source->latest();
				next.checked = clock_text();
				const auto installed = update::version_of(driver);
				if (installed && next.offer.version <= *installed) {
					next.step = UpdateStep::Newest;
				} else {
					next.step = UpdateStep::Downloading;
					{
						std::lock_guard lock(mutex);
						update = next;
					}
					changed();
					next.fresh = update::prepare(*source, next.offer);
					next.step = UpdateStep::Ready;
				}
			} catch (const std::exception &problem) {
				next.step = UpdateStep::Failed;
				next.problem = without_names(problem.what());
			}
			{
				std::lock_guard lock(mutex);
				update = next;
			}
			updater_runs = false;
			changed();
		});
	}

	void
	install_update()
	{
		if (installing)
			return;
		const auto ready = view.update;
		start("Installing version " + ready.offer.version.text() + ". The app starts again in a moment.", false,
		      [this, ready] {
			      const auto users = update::in_use(sys::driver_folder());
			      need(users.empty(), "Close " + users + " first.");
			      update::start_installer(ready.fresh, sys::driver_folder(), ready.offer);
			      installing = true;
			      PostMessageW(window, kInstall, 0, 0);
			      return std::string();
		      });
	}

	void
	do_setup()
	{
		const Setup s = view.setup;
		if (s.kind == Setup::Install) {
			start("Installing. Windows may ask for permission to stop the Oculus service.", false, [this, s] {
				install::install(s.use);
				install::start_app(s.folder);
				installing = true;
				PostMessageW(window, kInstall, 0, 0);
				return std::string();
			});
		} else if (s.kind == Setup::Uninstall) {
			start("Removing OpenRift. Windows may ask for permission.", false, [this, s] {
				const auto left = install::uninstall(s.folder, s.remove);
				removed = true;
				if (!left.empty())
					throw std::runtime_error(left);
				return std::string();
			});
		}
	}

	void
	choose(const Choices &c)
	{
		const Choices before = view.choices;
		bool ok = true;
		if (c.theme != before.theme)
			ok &= rift_s_theme_write(c.theme);
		if (c.volume != before.volume)
			ok &= rift_s_set_island_volume(c.volume);
		if (c.close_dashboard != before.close_dashboard)
			ok &= rift_s_close_dashboard(c.close_dashboard);
		if (c.vr_view != before.vr_view)
			ok &= rift_s_vr_view_force(c.vr_view);
		if (c.early_start != before.early_start)
			ok &= rift_s_start_early(c.early_start);
		if (c.update_checks != before.update_checks)
			ok &= update::set_checks_by_itself(c.update_checks);
		if (c.headset_log != before.headset_log)
			ok &= rift_s_firmware_log_switch(c.headset_log);
		view.choices = Choices::read();
		if (!ok)
			say({Level::Attention, "The choice could not be saved."});
		changed();
	}

	void
	go(Page to)
	{
		page = to;
		scroll = 0;
		InvalidateRect(window, nullptr, FALSE);
	}

	void
	paint()
	{
		if (!target) {
			RECT r;
			GetClientRect(window, &r);
			const float dpi = float(GetDpiForWindow(window));
			if (FAILED(drawing.d2d->CreateHwndRenderTarget(
			        D2D1::RenderTargetProperties(D2D1_RENDER_TARGET_TYPE_DEFAULT, D2D1::PixelFormat(), dpi, dpi),
			        D2D1::HwndRenderTargetProperties(window, {UINT32(r.right), UINT32(r.bottom)}), target.GetAddressOf())))
				return;
			splash.Reset();
			if (drawing.splash)
				target->CreateBitmapFromWicBitmap(drawing.splash.Get(), nullptr, splash.GetAddressOf());
		}
		ui.seconds = double(GetTickCount64() % 1000000) / 1000;
		target->BeginDraw();
		ui.begin(target.Get());
		pages.emplace(ui, view, act, target.Get(), splash.Get());
		more = pages->draw(page, scroll);
		ui.end();
		if (target->EndDraw() == HRESULT(D2DERR_RECREATE_TARGET))
			target.Reset();
		if (scroll > more) {
			scroll = more;
			InvalidateRect(window, nullptr, FALSE);
		}
		if (ui.moving != timer) {
			timer = ui.moving;
			if (timer)
				SetTimer(window, kMoveTimer, 40, nullptr);
			else
				KillTimer(window, kMoveTimer);
		}
	}

	void
	refresh_view()
	{
		view.state = watcher->get();
		std::lock_guard lock(mutex);
		view.busy = busy;
		view.can_stop = can_stop;
		view.notice = notice;
		view.update = update;
		if (removed)
			view.setup.kind = Setup::Removed;
	}

	const Zone *
	zone_at(float x, float y) const
	{
		// What was drawn last is on top.
		for (auto z = ui.zones.rbegin(); z != ui.zones.rend(); ++z)
			if (z->rect.has(x, y))
				return &*z;
		return nullptr;
	}

	const Zone *
	zone_named(const std::string &name) const
	{
		for (const auto &z : ui.zones)
			if (z.name == name)
				return &z;
		return nullptr;
	}

	void
	drag_to(float x)
	{
		if (const Zone *z = zone_named(dragging); z && z->drag)
			std::function(z->drag)((x - z->rect.x - 10) / (z->rect.w - 20));
	}

	void
	mouse(UINT message, LPARAM l)
	{
		const float scale = 96.f / float(GetDpiForWindow(window));
		const float x = float(GET_X_LPARAM(l)) * scale, y = float(GET_Y_LPARAM(l)) * scale;
		const Zone *z = zone_at(x, y);
		const std::string name = z ? z->name : "";
		if (message == WM_LBUTTONDOWN) {
			SetCapture(window);
			ui.pressed = true;
			ui.show_focus = false;
			down_on = name;
			if (z && z->drag) {
				dragging = name;
				drag_to(x);
			}
		} else if (message == WM_LBUTTONUP) {
			ReleaseCapture();
			ui.pressed = false;
			const bool same = !name.empty() && name == down_on && dragging.empty();
			dragging.clear();
			down_on.clear();
			if (same)
				std::function(z->press)(); // A copy, because it may change the list.
		} else {
			if (!tracking_mouse) {
				TRACKMOUSEEVENT track = {sizeof(track), TME_LEAVE, window, 0};
				tracking_mouse = TrackMouseEvent(&track);
			}
			if (!dragging.empty())
				drag_to(x);
			if (ui.hover == name)
				return;
			ui.hover = name;
		}
		InvalidateRect(window, nullptr, FALSE);
	}

	void
	key(WPARAM code)
	{
		const Zone *z = zone_named(ui.focus);
		if (code == VK_TAB && !ui.zones.empty()) {
			const int count = int(ui.zones.size()), at = z ? int(z - ui.zones.data()) : -1;
			const bool back = GetKeyState(VK_SHIFT) < 0;
			const int next = at < 0 ? (back ? count - 1 : 0) : (at + (back ? count - 1 : 1)) % count;
			ui.focus = ui.zones[size_t(next)].name;
			ui.show_focus = true;
		} else if ((code == VK_RETURN || code == VK_SPACE) && z && ui.show_focus) {
			std::function(z->press)();
		} else if ((code == VK_LEFT || code == VK_RIGHT) && z && z->drag && ui.show_focus) {
			std::function(z->drag)(float(view.choices.volume + (code == VK_LEFT ? -5 : 5)) / 100);
		} else if (code == VK_F5) {
			watcher->look_again();
		} else if (code == VK_DOWN || code == VK_UP || code == VK_NEXT || code == VK_PRIOR) {
			const float step = code == VK_DOWN ? 60.f : code == VK_UP ? -60.f : code == VK_NEXT ? 400.f : -400.f;
			scroll = std::clamp(scroll + step, 0.f, more);
		} else {
			return;
		}
		InvalidateRect(window, nullptr, FALSE);
	}

	LRESULT
	handle(UINT message, WPARAM w, LPARAM l)
	{
		switch (message) {
		case WM_PAINT: {
			PAINTSTRUCT ps;
			BeginPaint(window, &ps);
			paint();
			EndPaint(window, &ps);
			return 0;
		}
		case WM_ERASEBKGND: return 1;
		case WM_SIZE:
			if (target)
				target->Resize({LOWORD(l), HIWORD(l)});
			InvalidateRect(window, nullptr, FALSE);
			return 0;
		case WM_DPICHANGED: {
			const RECT &r = *reinterpret_cast<RECT *>(l);
			target.Reset();
			SetWindowPos(window, nullptr, r.left, r.top, r.right - r.left, r.bottom - r.top, SWP_NOZORDER | SWP_NOACTIVATE);
			return 0;
		}
		case WM_GETMINMAXINFO: {
			const UINT dpi = window ? GetDpiForWindow(window) : 96;
			const bool in_setup = view.setup.kind != Setup::None;
			RECT r{0, 0, LONG((in_setup ? kSetupWidth : kMinWidth) * dpi / 96), LONG((in_setup ? kSetupHeight : kMinHeight) * dpi / 96)};
			AdjustWindowRectExForDpi(&r, WS_OVERLAPPEDWINDOW, FALSE, 0, dpi);
			reinterpret_cast<MINMAXINFO *>(l)->ptMinTrackSize = {r.right - r.left, r.bottom - r.top};
			return 0;
		}
		case WM_LBUTTONDOWN:
		case WM_LBUTTONUP:
		case WM_MOUSEMOVE: mouse(message, l); return 0;
		case WM_MOUSELEAVE:
			tracking_mouse = false;
			ui.hover.clear();
			InvalidateRect(window, nullptr, FALSE);
			return 0;
		case WM_MOUSEWHEEL:
			scroll = std::clamp(scroll - float(GET_WHEEL_DELTA_WPARAM(w)) / WHEEL_DELTA * 70, 0.f, more);
			InvalidateRect(window, nullptr, FALSE);
			return 0;
		case WM_KEYDOWN: key(w); return 0;
		case WM_SETCURSOR:
			if (LOWORD(l) == HTCLIENT) {
				const Zone *z = zone_named(ui.hover);
				SetCursor(LoadCursorW(nullptr, z && !z->tip ? kFinger : kArrow));
				return TRUE;
			}
			break;
		case WM_TIMER:
			if (w == kMoveTimer) {
				InvalidateRect(window, nullptr, FALSE);
			} else if (w == kUpdateTimer) {
				// Not while playing. It looks again in a minute then.
				const bool wait = view.state.facts.steamvr_running || !view.state.facts.read;
				if (!wait && view.choices.update_checks && view.setup.kind == Setup::None)
					check_update();
				SetTimer(window, kUpdateTimer, wait ? 60000 : 6 * 3600 * 1000, nullptr);
			}
			return 0;
		case WM_ACTIVATE: // Other programs, such as the menu in the headset, change the same settings.
			view.choices = Choices::read();
			InvalidateRect(window, nullptr, FALSE);
			return 0;
		case WM_DEVICECHANGE:
			if (watcher)
				watcher->look_again();
			return TRUE;
		case WM_POWERBROADCAST:
			if (w == PBT_APMRESUMEAUTOMATIC && watcher)
				watcher->woke_up();
			return TRUE;
		case kChanged:
			refresh_view();
			InvalidateRect(window, nullptr, FALSE);
			return 0;
		case kInstall: DestroyWindow(window); return 0;
		case WM_CLOSE:
			// Pairing and room setup have to end properly first, that takes a moment.
			stop = true;
			SetEvent(stop_room);
			ShowWindow(window, SW_HIDE);
			DestroyWindow(window);
			return 0;
		case WM_DESTROY: PostQuitMessage(0); return 0;
		default: break;
		}
		return DefWindowProcW(window, message, w, l);
	}

	static LRESULT CALLBACK
	procedure(HWND hwnd, UINT message, WPARAM w, LPARAM l)
	{
		if (message == WM_NCCREATE) {
			auto *self = static_cast<App *>(reinterpret_cast<CREATESTRUCTW *>(l)->lpCreateParams);
			self->window = hwnd;
			SetWindowLongPtrW(hwnd, GWLP_USERDATA, LONG_PTR(self));
		}
		auto *self = reinterpret_cast<App *>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
		return self ? self->handle(message, w, l) : DefWindowProcW(hwnd, message, w, l);
	}

public:
	explicit App(const Setup &setup = {})
	{
		view.setup = setup;
		act.do_setup = [this] { do_setup(); };
		act.close = [this] { PostMessageW(window, WM_CLOSE, 0, 0); };
		act.choose_setup = [this](const Setup &s) {
			view.setup = s;
			changed();
		};
		act.fix = [this](Fix f) { fix(f); };
		act.use_oculus = [this] {
			start("Going back to Oculus. Windows asks for permission to start its service.", false, [] {
				std::string problem;
				need(sys::use_oculus(problem), problem);
				return "Oculus is in use again.";
			});
		};
		act.restore_power = [this] {
			start("Putting the power settings back. Windows asks for permission.", false, [] {
				std::string problem;
				need(power::change(true, problem), problem);
				return "The power settings are back to what they were.";
			});
		};
		act.refresh = [this] { watcher->look_again(); };
		act.open_project = [this] { open(L"https://github.com/nanocell/OpenRift"); };
		act.room_setup = [this] { room_setup(); };
		act.stop = [this] {
			stop = true;
			SetEvent(stop_room);
			doing("Stopping...", false);
		};
		act.check_update = [this] { check_update(); };
		act.install_update = [this] { install_update(); };
		act.open_logs = [this] { open(sys::data_folder().wstring()); };
		act.close_notice = [this] {
			say({});
			changed();
		};
		act.pair = [this](uint32_t kind) { pair(kind); };
		act.choose = [this](const Choices &c) { choose(c); };
		act.go = [this](Page to) { go(to); };
	}

	~App()
	{
		stop = true;
		SetEvent(stop_room);
		if (job.joinable())
			job.join();
		if (updater.joinable())
			updater.join();
		watcher.reset();
		CloseHandle(stop_room);
	}

	int
	run()
	{
		WNDCLASSEXW wc = {};
		wc.cbSize = sizeof(wc);
		wc.lpfnWndProc = procedure;
		wc.hInstance = GetModuleHandleW(nullptr);
		wc.hCursor = LoadCursorW(nullptr, kArrow);
		wc.hIcon = LoadIconW(wc.hInstance, MAKEINTRESOURCEW(1));
		wc.lpszClassName = view.setup.kind == Setup::None ? kClass : kSetupClass;
		RegisterClassExW(&wc);
		const UINT dpi = GetDpiForSystem();
		const bool in_setup = view.setup.kind != Setup::None;
		RECT r{0, 0, LONG((in_setup ? kSetupWidth : 1100) * dpi / 96), LONG((in_setup ? kSetupHeight : 760) * dpi / 96)}, desk{};
		AdjustWindowRectExForDpi(&r, WS_OVERLAPPEDWINDOW, FALSE, 0, dpi);
		SystemParametersInfoW(SPI_GETWORKAREA, 0, &desk, 0);
		const int width = std::min(r.right - r.left, desk.right - desk.left),
		          height = std::min(r.bottom - r.top, desk.bottom - desk.top);

		view.choices = Choices::read();
		view.installed = in_setup ? std::nullopt : update::version_of(sys::driver_folder());
		if (!view.installed) // Started from somewhere else than a finished driver folder.
			view.installed = Version::parse(OPENRIFT_VERSION);
		if (const auto result = in_setup ? std::string() : update::take_result(); !result.empty()) {
			const size_t line = result.find('\n');
			notice = {result.rfind("ok", 0) == 0 && result.find('\n', line + 1) == result.npos ? Level::Good : Level::Attention,
			          without_names(line == result.npos ? result : result.substr(line + 1))};
		}

		if (!CreateWindowExW(0, wc.lpszClassName, in_setup ? L"OpenRift Setup" : L"OpenRift", WS_OVERLAPPEDWINDOW, desk.left + (desk.right - desk.left - width) / 2,
		                     desk.top + (desk.bottom - desk.top - height) / 2, width, height, nullptr, nullptr, wc.hInstance,
		                     this))
			return 1;
		const BOOL dark = TRUE;
		DwmSetWindowAttribute(window, 20 /* DWMWA_USE_IMMERSIVE_DARK_MODE */, &dark, sizeof(dark));
		watcher = std::make_unique<Watcher>([this] { changed(); });
		DEV_BROADCAST_DEVICEINTERFACE_W filter = {};
		filter.dbcc_size = sizeof(filter);
		filter.dbcc_devicetype = DBT_DEVTYP_DEVICEINTERFACE;
		devices = RegisterDeviceNotificationW(window, &filter,
		                                      DEVICE_NOTIFY_WINDOW_HANDLE | DEVICE_NOTIFY_ALL_INTERFACE_CLASSES);
		SetTimer(window, kUpdateTimer, 3000, nullptr);
		ShowWindow(window, SW_SHOWNORMAL);
		MSG message;
		while (GetMessageW(&message, nullptr, 0, 0) > 0) {
			TranslateMessage(&message);
			DispatchMessageW(&message);
		}
		if (devices)
			UnregisterDeviceNotification(devices);
		return 0;
	}
};

Setup
setup_to_install()
{
	Setup s;
	s.kind = Setup::Install;
	s.folder = install::target_folder();
	s.before = update::version_of(s.folder);
	return s;
}

Setup
setup_to_remove(const fs::path &folder)
{
	if (!install::is_installed(folder))
		throw std::runtime_error("OpenRift is not installed there.");
	Setup s;
	s.kind = Setup::Uninstall;
	s.folder = folder;
	// Another copy of the driver goes on using all this.
	if (!install::other_copy_in_use(folder)) {
		s.can_oculus = s.remove.oculus = sys::oculus_switched_off() && sys::oculus_service() == sys::OculusService::Stopped;
		s.can_power = s.remove.power = power::can_restore();
		s.can_data = true;
	}
	return s;
}

} // namespace

int WINAPI
wWinMain(HINSTANCE, HINSTANCE, PWSTR, int)
{
	int count = 0;
	wchar_t **raw = CommandLineToArgvW(GetCommandLineW(), &count);
	const std::vector<std::wstring> arguments(raw + 1, raw + std::max(count, 1));
	LocalFree(raw);
	const std::wstring command = arguments.empty() ? L"" : arguments[0];
	auto argument = [&](size_t i) { return i < arguments.size() ? arguments[i] : std::wstring(); };

	// What rift_s_system.cpp and rift_s_power.cpp start with administrator rights.
	if (command == L"--oculus-off" || command == L"--oculus-on")
		return sys::switch_oculus_elevated(command == L"--oculus-on", arguments.size() > 1
		                                                                  ? wcstoul(arguments[1].c_str(), nullptr, 10)
		                                                                  : SERVICE_AUTO_START);
	if (command == L"--usb-power-off" || command == L"--usb-power-restore")
		return power::change_elevated(command == L"--usb-power-restore", argument(1));
	if (command == L"--install")
		return arguments.size() == 4
		           ? update::run_installer(argument(1), wcstoul(arguments[2].c_str(), nullptr, 10), narrow(arguments[3]))
		           : 2;

	const HRESULT com = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
	int code = 1;
	try {
		if (command == L"--pictures") {
			code = save_pictures(argument(1).empty() ? L"." : argument(1));
		} else if (command == L"--make-setup") {
			try {
				install::make_setup(argument(1), argument(2));
				code = 0;
			} catch (const std::exception &) {
				code = 1; // For a script, which must not wait for a message box.
			}
		} else if (command == L"--uninstall") {
			install::start_uninstaller(sys::driver_folder());
			code = 0;
		} else {
			const bool removes = command == L"--uninstall-from", in_setup = removes || install::has_payload();
			const HANDLE only = CreateMutexW(nullptr, TRUE, in_setup ? L"Local\\openrift_setup" : L"Local\\openrift_app");
			if (GetLastError() == ERROR_ALREADY_EXISTS) {
				if (const HWND other = FindWindowW(in_setup ? kSetupClass : kClass, nullptr)) {
					if (IsIconic(other))
						ShowWindow(other, SW_RESTORE);
					SetForegroundWindow(other);
				}
				code = 0;
			} else {
				code = App(removes ? setup_to_remove(argument(1)) : in_setup ? setup_to_install() : Setup()).run();
			}
			if (only)
				CloseHandle(only);
			if (removes)
				install::clean_up_after_exit();
		}
	} catch (const std::exception &problem) {
		MessageBoxA(nullptr, without_names(problem.what()).c_str(), "OpenRift", MB_ICONERROR);
	}
	if (SUCCEEDED(com))
		CoUninitialize();
	return code;
}
