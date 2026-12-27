// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws the OpenRift menu into a picture and knows what is where in it.
 */
#include "rift_s_menu_panel.hpp"

#include "os/os_time.h" // windows.h

#include <objbase.h>

#include <algorithm>
namespace Gdiplus { // Its headers want these, which windows.h was told to leave out.
using std::max;
using std::min;
} // namespace Gdiplus
#include <gdiplus.h>

namespace rift_s::menu {

namespace {

using Gdiplus::Color;
using Gdiplus::PointF;
using Gdiplus::RectF;

const Color kBack(248, 20, 25, 33), kSide(255, 27, 33, 43), kCard(255, 36, 44, 57), kLit(255, 56, 70, 90),
    kAccent(255, 70, 190, 255), kDark(255, 10, 20, 30), kText(255, 255, 255, 255), kSoft(255, 168, 180, 196),
    kGood(255, 80, 215, 130), kWarn(255, 255, 196, 70), kFaint(255, 72, 84, 102);

std::wstring
wide(const std::string &text)
{
	std::wstring out(text.size(), L'\0');
	const int size = MultiByteToWideChar(CP_UTF8, 0, text.data(), int(text.size()), out.data(), int(out.size()));
	out.resize(size_t(std::max(size, 0)));
	return out;
}

void
round_path(Gdiplus::GraphicsPath &path, RectF r, float radius)
{
	const float d = 2 * std::min({radius, r.Width / 2, r.Height / 2});
	path.AddArc(r.X, r.Y, d, d, 180, 90);
	path.AddArc(r.GetRight() - d, r.Y, d, d, 270, 90);
	path.AddArc(r.GetRight() - d, r.GetBottom() - d, d, d, 0, 90);
	path.AddArc(r.X, r.GetBottom() - d, d, d, 90, 90);
	path.CloseFigure();
}

Color
mood_colour(Mood mood)
{
	return mood == Mood::Good ? kGood : mood == Mood::Attention ? kWarn : kFaint;
}

enum class At
{
	Left,
	Middle,
	Right,
};

//! One drawing. Things that can be pressed are noted while they are drawn, so both are always in the same place.
struct Pen
{
	Gdiplus::Graphics &g;
	std::vector<Zone> &zones;
	int hover;

	void
	box(RectF r, Color colour, float radius = 18)
	{
		Gdiplus::GraphicsPath path;
		round_path(path, r, radius);
		Gdiplus::SolidBrush brush(colour);
		g.FillPath(&brush, &path);
	}
	void
	frame(RectF r, Color colour, float width, float radius = 18)
	{
		Gdiplus::GraphicsPath path;
		round_path(path, r, radius);
		Gdiplus::Pen pen(colour, width);
		g.DrawPath(&pen, &path);
	}
	void
	text(const std::string &words, RectF r, float size, Color colour, At at = At::Left, bool strong = false,
	     bool wrap = false, bool from_top = true)
	{
		Gdiplus::FontFamily segoe(strong ? L"Segoe UI Semibold" : L"Segoe UI");
		const bool there = segoe.IsAvailable();
		Gdiplus::Font font(there ? &segoe : Gdiplus::FontFamily::GenericSansSerif(), size, Gdiplus::FontStyleRegular,
		                   Gdiplus::UnitPixel);
		Gdiplus::StringFormat format(Gdiplus::StringFormat::GenericTypographic());
		format.SetAlignment(at == At::Left    ? Gdiplus::StringAlignmentNear
		                    : at == At::Right ? Gdiplus::StringAlignmentFar
		                                      : Gdiplus::StringAlignmentCenter);
		format.SetLineAlignment(wrap && from_top ? Gdiplus::StringAlignmentNear : Gdiplus::StringAlignmentCenter);
		format.SetTrimming(Gdiplus::StringTrimmingEllipsisCharacter);
		format.SetFormatFlags(wrap ? 0 : Gdiplus::StringFormatFlagsNoWrap);
		Gdiplus::SolidBrush brush(colour);
		const std::wstring w = wide(words);
		g.DrawString(w.c_str(), int(w.size()), &font, r, &format, &brush);
	}
	void
	dot(float x, float y, float radius, Color colour)
	{
		Gdiplus::SolidBrush brush(colour);
		g.FillEllipse(&brush, x - radius, y - radius, 2 * radius, 2 * radius);
	}
	//! Notes something that can be pressed. Returns whether the pointer is on it.
	bool
	zone(RectF r, Action action, int value = 0)
	{
		zones.push_back({r.X, r.Y, r.Width, r.Height, action, value});
		return int(zones.size()) - 1 == hover;
	}
	void
	button(const std::string &words, RectF r, Action action, int value, bool strong = false)
	{
		const bool lit = zone(r, action, value);
		box(r, lit ? kAccent : strong ? Color(255, 38, 120, 170) : kLit);
		text(words, r, 34, lit ? kDark : kText, At::Middle, true);
	}
	//! A switch with its label.
	void
	toggle(const std::string &words, RectF r, bool on, Action action)
	{
		const bool lit = zone(r, action);
		box(r, lit ? kLit : kCard);
		text(words, {r.X + 24, r.Y, r.Width - 140, r.Height}, 32, kText);
		const RectF track(r.GetRight() - 100, r.Y + r.Height / 2 - 20, 76, 40);
		box(track, on ? kAccent : kFaint, 20);
		dot(on ? track.GetRight() - 20 : track.X + 20, track.Y + 20, 15, kText);
	}
	//! A value between a minus and a plus.
	void
	stepper(const std::string &words, const std::string &value, RectF r, Action action, bool less, bool more)
	{
		box(r, kCard);
		text(words, {r.X + 24, r.Y, r.Width - 320, r.Height}, 32, kText);
		const float side = r.Height - 20, right = r.GetRight() - 10 - side, left = right - 124 - side;
		for (int way : {-1, 1}) {
			const RectF b(way < 0 ? left : right, r.Y + 10, side, side);
			const bool possible = way < 0 ? less : more;
			const bool lit = possible && zone(b, action, way);
			box(b, lit ? kAccent : possible ? kLit : kSide, 14);
			Gdiplus::Pen pen(lit ? kDark : possible ? kText : kFaint, 5);
			const float x = b.X + side / 2, y = b.Y + side / 2, h = side / 4;
			g.DrawLine(&pen, x - h, y, x + h, y);
			if (way > 0)
				g.DrawLine(&pen, x, y - h, x, y + h);
		}
		text(value, {left + side, r.Y, 124, r.Height}, 32, kText, At::Middle, true);
	}
};

constexpr float kNav = 270, kTop = 104, kLeft = kNav + 40, kRight = Panel::kWidth - 40, kBottom = Panel::kHeight - 36;

void
status_page(Pen &p, const Model &m)
{
	const std::pair<const char *, Line> lines[] = {
	    {"Headset", m.headset},          {"Room", m.room},
	    {"Boundary", boundary_line(m.boundary)}, {"Left controller", m.left},
	    {"Right controller", m.right},   {"Picture", m.picture},
	    {"Game", m.game},
	};
	float y = kTop + 6;
	for (const auto &[name, line] : lines) {
		const RectF r(kLeft, y, kRight - kLeft, 82);
		p.box(r, kCard);
		p.dot(r.X + 34, r.Y + r.Height / 2, 10, mood_colour(line.mood));
		p.text(name, {r.X + 64, r.Y, 260, r.Height}, 32, kSoft);
		p.text(line.text, {r.X + 316, r.Y, r.Width - 336, r.Height}, 32, kText);
		y += 92;
	}
}

void
tracking_page(Pen &p, const Model &m)
{
	const Tracking &t = m.tracking;
	const float width = kRight - kLeft;
	if (!t.there) {
		p.text("The driver has not said anything about head tracking yet. Put the headset on and wait a few seconds. If you "
		       "have just updated the driver, restart SteamVR.",
		       {kLeft, kTop + 10, width, 160}, 32, kSoft, At::Left, false, true);
		return;
	}
	float y = kTop + 2;
	for (const auto &[name, line] : tracking_lines(t)) {
		const RectF r(kLeft, y, width, 56);
		p.box(r, kCard, 14);
		p.dot(r.X + 30, r.Y + r.Height / 2, 9, mood_colour(line.mood));
		p.text(name, {r.X + 56, r.Y, 420, r.Height}, 28, kSoft);
		p.text(line.text, {r.X + 480, r.Y, r.Width - 494, r.Height}, line.text.size() > 32 ? 23.f : 28.f, t.old() ? kSoft : kText,
		       At::Left);
		y += 62;
	}
	y += 4;
	const RectF table(kLeft, y, width, 238);
	p.box(table, kCard, 14);
	struct Column
	{
		const char *title;
		float x, width;
	};
	const Column columns[] = {{"Camera", 24, 190}, {"Points", 210, 100}, {"Turned by", 320, 140}, {"Sure to", 470, 130},
	                          {"Views", 610, 100}, {"Error (before)", 710, 196}};
	for (const Column &c : columns)
		p.text(c.title, {table.X + c.x, y + 8, c.width, 34}, 24, kSoft, c.x < 100 ? At::Left : At::Right);
	y += 42;
	for (size_t i = 0; i < t.cameras.size(); i++) {
		const TrackingCamera &c = t.cameras[i];
		const std::string error = c.before && c.after ? shown(c.after, 1) + " (" + shown(c.before, 1) + ") px" : "-";
		const std::string values[] = {kCameraNames[i], shown(c.points), shown(c.turn, 2, "\u00b0"),
		                              shown(c.sure, 2, "\u00b0"), shown(c.views), error};
		for (size_t k = 0; k < std::size(columns); k++)
			p.text(values[k], {table.X + columns[k].x, y, columns[k].width, 38}, 26,
			       values[k] == "-" ? kFaint : t.old() ? kSoft : kText, k == 0 ? At::Left : At::Right);
		y += 38;
	}
	const std::string below = t.old() ? "This is from " + age_words(t.age) + " ago. The driver only measures while head tracking runs."
	                                  : angles_words(t);
	p.text(below, {kLeft, table.GetBottom() + 8, width, kBottom - table.GetBottom() - 4}, 26, t.old() ? kWarn : kSoft, At::Left,
	       false, true);
}

void
theme_page(Pen &p, const Model &m, Gdiplus::Image *const (&pictures)[2])
{
	const float gap = 24, width = (kRight - kLeft - 2 * gap) / 3, image = width / 1.6f, height = image + 92;
	const std::pair<RiftSTheme, const char *> themes[] = {
	    {RiftSTheme::Island, "Island"}, {RiftSTheme::Grid, "Floor grid"}, {RiftSTheme::Home, "SteamVR Home"}};
	p.text("What you see when no game runs", {kLeft, kTop + 6, kRight - kLeft, 50}, 32, kSoft);
	float x = kLeft;
	const float y = kTop + 80;
	for (int i = 0; i < 3; i++) {
		const auto [theme, name] = themes[i];
		const RectF r(x, y, width, height), top(x, y, width, image);
		const bool lit = p.zone(r, Action::Theme, int(theme)), chosen = m.theme == theme || (i == 0 && m.theme == RiftSTheme::Still);
		p.box(r, lit ? kLit : kCard);
		Gdiplus::GraphicsPath path;
		round_path(path, r, 18);
		p.g.SetClip(&path);
		if (i < 2 && pictures[i]) {
			p.g.DrawImage(pictures[i], top);
		} else {
			Gdiplus::LinearGradientBrush sky(RectF(top.X, top.Y - 1, top.Width, top.Height + 2), Color(255, 46, 62, 92),
			                                 Color(255, 96, 84, 120), Gdiplus::LinearGradientModeVertical);
			p.g.FillRectangle(&sky, top);
			const float c = top.X + width / 2, b = top.GetBottom() - 38;
			const PointF house[] = {{c - 62, b - 52}, {c, b - 106}, {c + 62, b - 52}, {c + 46, b - 52}, {c + 46, b},
			                        {c - 46, b},      {c - 46, b - 52}};
			Gdiplus::SolidBrush wall(Color(255, 222, 228, 238)), door(Color(255, 70, 74, 108));
			p.g.FillPolygon(&wall, house, 7);
			p.g.FillRectangle(&door, c - 13, b - 40, 26.f, 40.f);
		}
		p.g.ResetClip();
		p.text(name, {r.X + 10, top.GetBottom(), width - 20, 92}, 34, kText, At::Middle, true);
		if (chosen)
			p.frame({r.X + 3, r.Y + 3, r.Width - 6, r.Height - 6}, kAccent, 6);
		else if (lit)
			p.frame({r.X + 2, r.Y + 2, r.Width - 4, r.Height - 4}, kSoft, 3);
		x += width + gap;
	}
	p.stepper("Sounds of the island", m.island_volume ? std::to_string(m.island_volume) + "%" : "Off",
	          {kLeft, y + height + 24, kRight - kLeft, 92}, Action::IslandVolume, m.island_volume > 0, m.island_volume < 100);
	p.text("Your choice shows after a few seconds, or when you leave the game. Restart SteamVR if it does not appear.",
	       {kLeft, y + height + 132, kRight - kLeft, 100}, 28, kSoft, At::Left, false, true);
}

//! The room from above, forward is up.
void
map(Pen &p, const Model &m, RectF r)
{
	p.box(r, kCard);
	const auto &b = m.boundary;
	if (!b.drawable()) {
		p.text(!b.room_known ? "The boundary comes back when your room is recognized. Look around slowly."
		       : b.skipped() ? "There is no boundary. You skipped it in Room setup."
		                     : "There is no boundary yet. Paint one in Room setup.",
		       {r.X + 30, r.Y + 20, r.Width - 60, r.Height - 40}, 32, kSoft, At::Middle, false, true, false);
		return;
	}
	double low_x = 1e9, high_x = -1e9, low_z = 1e9, high_z = -1e9;
	for (const auto &q : b.outline) {
		low_x = std::min(low_x, q.x);
		high_x = std::max(high_x, q.x);
		low_z = std::min(low_z, q.z);
		high_z = std::max(high_z, q.z);
	}
	const double scale = std::min((r.Width - 70) / std::max(high_x - low_x, 1.0), (r.Height - 70) / std::max(high_z - low_z, 1.0));
	const double middle_x = (low_x + high_x) / 2, middle_z = (low_z + high_z) / 2;
	auto at = [&](Point q) {
		return PointF(float(r.X + r.Width / 2 + (q.x - middle_x) * scale),
		              float(r.Y + r.Height / 2 + (q.z - middle_z) * scale));
	};
	Gdiplus::GraphicsPath clip;
	round_path(clip, r, 18);
	p.g.SetClip(&clip);

	std::vector<PointF> outline;
	for (const auto &q : b.outline)
		outline.push_back(at(q));
	const auto &c = m.guardian.colour;
	const BYTE strength = BYTE(std::clamp(m.guardian.strength, 0, 100) * 255 / 100);
	Gdiplus::GraphicsPath floor;
	floor.AddPolygon(outline.data(), int(outline.size()));
	Gdiplus::SolidBrush ground(Color(255, 46, 57, 74));
	p.g.FillPath(&ground, &floor);
	{
		// Where the walls appear: a band along the inside of the boundary, as wide as the distance.
		const auto state = p.g.Save();
		p.g.SetClip(&floor, Gdiplus::CombineModeIntersect);
		Gdiplus::Pen band(Color(BYTE(strength / 5), BYTE(c.r), BYTE(c.g), BYTE(c.b)),
		                  float(2 * m.guardian.distance_cm / 100.0 * scale));
		band.SetLineJoin(Gdiplus::LineJoinRound);
		p.g.DrawPath(&band, &floor);
		p.g.Restore(state);
	}
	Gdiplus::Pen line(Color(strength, BYTE(c.r), BYTE(c.g), BYTE(c.b)), 6);
	line.SetLineJoin(Gdiplus::LineJoinRound);
	p.g.DrawPath(&line, &floor);

	for (const auto &hand : m.hands)
		if (hand.seen) {
			const PointF q = at(hand.at);
			p.dot(q.X, q.Y, 9, kSoft);
		}
	if (m.head.seen) {
		const PointF q = at(m.head.at);
		const float s = float(std::sin(m.head.yaw)), co = float(std::cos(m.head.yaw));
		// Yaw turns to the left from -z, which is up.
		auto turned = [&](float right, float ahead) {
			return PointF(q.X + right * co - ahead * s, q.Y - right * s - ahead * co);
		};
		const PointF arrow[] = {turned(0, 34), turned(-17, 8), turned(17, 8)};
		Gdiplus::SolidBrush brush(kText);
		p.g.FillPolygon(&brush, arrow, 3);
		p.dot(q.X, q.Y, 15, kText);
	}
	p.g.ResetClip();
}

void
guardian_page(Pen &p, const Model &m)
{
	const float width = 510, right = kLeft + width + 24;
	const auto &g = m.guardian;
	float y = kTop + 6;
	char value[32];
	snprintf(value, sizeof(value), "%.1f m", g.distance_cm / 100.0);
	p.stepper("Shows within", value, {kLeft, y, width, 92}, Action::Distance, stepped_distance(g.distance_cm, -1) < g.distance_cm,
	          stepped_distance(g.distance_cm, 1) > g.distance_cm);
	y += 106;
	p.stepper("Strength", std::to_string(g.strength) + "%", {kLeft, y, width, 92}, Action::Strength,
	          stepped_strength(g.strength, -1) < g.strength, stepped_strength(g.strength, 1) > g.strength);
	y += 106;
	{
		const RectF r(kLeft, y, width, 92);
		p.box(r, kCard);
		p.text("Color", {r.X + 24, r.Y, 130, r.Height}, 32, kText);
		for (size_t i = 0; i < kColours.size(); i++) {
			const RectF b(r.X + 146 + float(i) * 72, r.Y + 10, 70, 72);
			const bool lit = p.zone(b, Action::Colour, int(i));
			const auto &c = kColours[i];
			const float x = b.X + 35, middle = b.Y + 36;
			if (g.colour == c || lit)
				p.dot(x, middle, 32, g.colour == c ? kText : kFaint);
			if (g.colour == c)
				p.dot(x, middle, 27, kCard);
			p.dot(x, middle, 22, Color(255, BYTE(c.r), BYTE(c.g), BYTE(c.b)));
		}
	}
	y += 106;
	p.toggle("Always show floor line", {kLeft, y, width, 92}, g.floor_line, Action::FloorLine);
	y += 106;
	p.toggle("Preview around me", {kLeft, y, width, 92}, m.preview, Action::Preview);
	y += 106;
	p.button("Set up the room again", {kLeft, y, width, 92}, Action::Open, int(Page::Room));

	map(p, m, {right, kTop + 6, kRight - right, 516});
	const Line line = boundary_line(m.boundary);
	const RectF below(right, kTop + 536, kRight - right, 92);
	p.box(below, kCard);
	p.dot(below.X + 30, below.Y + 46, 10, mood_colour(line.mood));
	p.text(line.text, {below.X + 54, below.Y, below.Width - 64, below.Height}, line.mood == Mood::Good ? 32.f : 27.f,
	       kText, At::Left, false, true, false);
}

void
room_page(Pen &p, const Model &)
{
	const char *const steps[] = {"Forward: face the way you want to look in games.",
	                             "Floor: put a controller on the floor.",
	                             "Boundary: paint your free space, or skip it."};
	p.text("You see your real room through the cameras while you set it up. It takes about a minute.",
	       {kLeft, kTop + 10, kRight - kLeft, 100}, 34, kText, At::Left, false, true);
	float y = kTop + 126;
	for (int i = 0; i < 3; i++) {
		const RectF r(kLeft, y, kRight - kLeft, 82);
		p.box(r, kCard);
		p.dot(r.X + 46, r.Y + 41, 25, kLit);
		p.text(std::to_string(i + 1), {r.X + 21, r.Y, 50, 80}, 32, kText, At::Middle, true);
		p.text(steps[i], {r.X + 96, r.Y, r.Width - 110, 82}, 32, kText);
		y += 94;
	}
	p.text("A game keeps running meanwhile, so pause it first. To stop halfway, take the headset off for a minute: your "
	       "room then stays as it was.",
	       {kLeft, y + 12, kRight - kLeft, 100}, 30, kSoft, At::Left, false, true);
	p.button("Start", {kRight - 330, kBottom - 104, 330, 100}, Action::StartRoomSetup, 0, true);
}

void
advanced_page(Pen &p, const Model &m)
{
	float y = kTop + 2;
	auto choice = [&](const char *name, bool on, Action action, const char *about) {
		p.toggle(name, {kLeft, y, kRight - kLeft, 84}, on, action);
		p.text(about, {kLeft, y + 92, kRight - kLeft, 76}, 27, kSoft, At::Left, false, true);
		y += 184;
	};
	choice("Close SteamVR's menu when it opens by itself", m.close_dashboard, Action::CloseDashboard,
	       "It opens when SteamVR starts and after some games have loaded. It stays when you open it yourself.");
	choice("Force VR View Window open on start", m.force_vr_view, Action::ForceVrView,
	       "SteamVR's window on your PC, which shows what you see in the headset, opens at every start.");
	choice("Start the island before your room is recognized", m.early_start, Action::EarlyStart,
	       "Your boundary is hidden until its place is known. When this is off, you see \"...\" until then.");
	const float half = (kRight - kLeft - 24) / 2;
	const int changed = m.tuning.unusual();
	p.button(changed ? "Tuning (" + std::to_string(changed) + " changed) ..." : "Tuning ...",
	         {kLeft, kBottom - 96, half, 92}, Action::Open, int(Page::Tune));
	p.button("Record the cameras ...", {kLeft + half + 24, kBottom - 96, half, 92}, Action::Open, int(Page::Record));
}

//! Values of the driver to try out, in two sets.
void
tune_page(Pen &p, const Model &m)
{
	const Tuning &t = m.tuning;
	const float width = kRight - kLeft;
	if (t.list.empty()) {
		p.text("The driver has nothing to try out here. If you have just updated it, restart SteamVR.",
		       {kLeft, kTop + 10, width, 100}, 32, kSoft, At::Left, false, true);
		return;
	}
	for (int i = 0; i < 2; i++) {
		const RectF r(kLeft + float(i) * 204, kTop + 2, 194, 76);
		const bool lit = p.zone(r, Action::TuneSet, i), here = t.active == i;
		p.box(r, here ? kAccent : lit ? kLit : kCard);
		p.text("Set " + std::to_string(i + 1), r, 34, here ? kDark : kText, At::Middle, true);
		if (t.applied_set == i)
			p.dot(r.GetRight() - 24, r.Y + 24, 8, here ? kDark : kGood);
	}
	if (t.changed())
		p.button("All back to normal", {kRight - 330, kTop + 2, 330, 76}, Action::TuneAllNormal, 0);

	float y = kTop + 92;
	const int first = std::clamp(t.page, 0, t.pages() - 1) * Tuning::kRows;
	for (int i = first; i < std::min(first + Tuning::kRows, int(t.list.size())); i++) {
		const Tunable &one = t.list[size_t(i)];
		const double value = t.value(one);
		const bool changed = !one.is_normal(value), waits = t.waits(one);
		const RectF r(kLeft, y, width, 76);
		p.box(r, kCard);
		if (waits) {
			p.box({r.X, r.Y + 8, 8, r.Height - 16}, kWarn, 4);
			const double used = t.in_use(one);
			p.text("Not applied. In use: " + (one.is_switch() ? std::string(used > 0.5 ? "On" : "Off") : one.text(used)),
			       {r.X + 22, r.Y + 40, 454, 30}, 24, kWarn);
		}
		p.text(one.label, {r.X + 22, r.Y, 454, waits ? 44 : r.Height}, 28, kText);
		const float side = 72, left = r.X + 484, right = left + 236;
		if (one.is_switch()) {
			const bool on = value > 0.5;
			const RectF b(left, r.Y + 2, 236 + side, side);
			const bool lit = p.zone(b, on ? Action::TuneLess : Action::TuneMore, i);
			if (lit)
				p.box(b, kLit, 14);
			p.text(on ? "On" : "Off", {b.X + 24, b.Y, 100, b.Height}, 32, waits ? kWarn : kText, At::Left, true);
			const RectF track(b.GetRight() - 96, b.Y + side / 2 - 20, 76, 40);
			p.box(track, on ? kAccent : kFaint, 20);
			p.dot(on ? track.GetRight() - 20 : track.X + 20, track.Y + 20, 15, kText);
		} else {
			for (int way : {-1, 1}) {
				const RectF b(way < 0 ? left : right, r.Y + 2, side, side);
				const bool possible = one.stepped(value, way) != value;
				const bool lit = possible && p.zone(b, way < 0 ? Action::TuneLess : Action::TuneMore, i);
				p.box(b, lit ? kAccent : possible ? kLit : kSide, 14);
				p.text(way < 0 ? "\u2212" : "+", b, 44, lit ? kDark : possible ? kText : kFaint, At::Middle, true);
			}
			p.text(one.text(value), {left + side, r.Y, 164, r.Height}, 32, waits ? kWarn : kText, At::Middle, true);
		}
		if (changed)
			p.button("Reset", {r.GetRight() - 128, r.Y + 2, 126, side}, Action::TuneNormal, i);
		y += 82;
	}
	const auto [words, good] = t.words();
	p.dot(kLeft + 12, kBottom - 114, 10, good ? kGood : kWarn);
	p.text(words, {kLeft + 36, kBottom - 152, width - 36, 74}, 27, good ? kSoft : kText, At::Left, false, true, false);
	const float below = kBottom - 74;
	if (t.can_apply())
		p.button("Apply", {kLeft, below, 250, 74}, Action::TuneApply, 0, true);
	if (t.waiting())
		p.button("Drop changes", {kLeft + 266, below, 290, 74}, Action::TuneDrop, 0);
	if (t.pages() > 1) {
		if (t.page > 0)
			p.button("<", {kRight - 300, below, 90, 72}, Action::TunePage, t.page - 1);
		p.text(std::to_string(t.page + 1) + " / " + std::to_string(t.pages()), {kRight - 210, below, 120, 72}, 30, kSoft,
		       At::Middle);
		if (t.page + 1 < t.pages())
			p.button(">", {kRight - 90, below, 90, 72}, Action::TunePage, t.page + 1);
	}
}

void
record_page(Pen &p, const Model &m)
{
	const float width = kRight - kLeft, half = (width - 24) / 2;
	p.text("Records what the headset's cameras and motion sensor see, to find out why the view moves. "
	       "The pictures show your room and your hands. They stay on this PC.",
	       {kLeft, kTop + 6, width, 130}, 30, kText, At::Left, false, true);
	const std::tuple<const char *, const char *, Action, int64_t> kinds[] = {
	    {"Guided", "Nine steps in 4 minutes, with a beep at each. Sit at a table with both controllers on it.",
	     Action::RecordGuided, kGuidedNeeds},
	    {"Free", "Just records the next 3 minutes, for example in a game where the view moves.", Action::RecordFree, kFreeNeeds}};
	float x = kLeft;
	for (const auto &[name, words, action, needs] : kinds) {
		const RectF r(x, kTop + 146, half, 256);
		p.box(r, kCard);
		p.text(words, {r.X + 24, r.Y + 18, r.Width - 48, 130}, 28, kSoft, At::Left, false, true);
		const RectF b(r.X + 24, r.GetBottom() - 104, r.Width - 48, 84);
		if (m.recordings.free_bytes >= needs)
			p.button(name, b, action, 0, true);
		else
			p.text("Needs " + gigabytes(needs) + " free on disk", b, 30, kWarn, At::Middle, true);
		x += half + 24;
	}
	p.text("Guided waits for the Oculus button, Free starts after 5 seconds. Press that button to stop early. They "
	       "take up to 9.7 and 7.8 GB.",
	       {kLeft, kTop + 418, width, 84}, 28, kSoft, At::Left, false, true);
	p.text(recordings_line(m.recordings), {kLeft, kBottom - 96, width - 330, 92}, 28, kText, At::Left, false, true,
	       false);
	if (m.recordings.count > 0)
		p.button(m.confirm_delete ? "Really delete?" : "Delete all", {kRight - 310, kBottom - 92, 310, 84},
		         Action::DeleteRecordings, 0);
}

} // namespace

struct Panel::Art
{
	ULONG_PTR token = 0;
	std::unique_ptr<Gdiplus::Bitmap> canvas;
	std::unique_ptr<Gdiplus::Image> pictures[2];
};

Panel::Panel(const std::filesystem::path &pictures) : art(std::make_unique<Art>())
{
	Gdiplus::GdiplusStartupInput input;
	Gdiplus::GdiplusStartup(&art->token, &input, nullptr);
	art->canvas = std::make_unique<Gdiplus::Bitmap>(kWidth, kHeight, PixelFormat32bppPARGB);
	const wchar_t *const names[] = {L"island.png", L"grid.png"};
	for (int i = 0; i < 2; i++) {
		art->pictures[i] = std::make_unique<Gdiplus::Image>((pictures / names[i]).c_str());
		if (art->pictures[i]->GetLastStatus() != Gdiplus::Ok)
			art->pictures[i].reset(); // The page has a plain picture then.
	}
}

Panel::~Panel()
{
	const ULONG_PTR token = art->token;
	art.reset();
	Gdiplus::GdiplusShutdown(token);
}

namespace {

//! From the premultiplied blue, green, red, opacity of a bitmap.
std::vector<uint8_t>
read(Gdiplus::Bitmap &bitmap)
{
	const int width = int(bitmap.GetWidth()), height = int(bitmap.GetHeight());
	std::vector<uint8_t> out(size_t(width) * height * 4);
	Gdiplus::BitmapData data;
	const Gdiplus::Rect all(0, 0, width, height);
	if (bitmap.LockBits(&all, Gdiplus::ImageLockModeRead, PixelFormat32bppPARGB, &data) != Gdiplus::Ok)
		return out;
	for (int y = 0; y < height; y++) {
		const uint8_t *from = static_cast<const uint8_t *>(data.Scan0) + ptrdiff_t(y) * data.Stride;
		uint8_t *to = &out[size_t(y) * width * 4];
		for (int x = 0; x < width; x++, from += 4, to += 4) {
			to[0] = from[2];
			to[1] = from[1];
			to[2] = from[0];
			to[3] = from[3];
		}
	}
	bitmap.UnlockBits(&data);
	return out;
}

void
prepare(Gdiplus::Graphics &g)
{
	g.SetSmoothingMode(Gdiplus::SmoothingModeAntiAlias);
	g.SetTextRenderingHint(Gdiplus::TextRenderingHintAntiAlias);
	g.SetInterpolationMode(Gdiplus::InterpolationModeHighQualityBicubic);
	g.SetPixelOffsetMode(Gdiplus::PixelOffsetModeHalf);
	g.Clear(Color(0, 0, 0, 0));
}

} // namespace

void
Panel::draw(const Model &m, int hover)
{
	areas.clear();
	Gdiplus::Graphics g(art->canvas.get());
	prepare(g);
	Pen p{g, areas, hover};
	const RectF all(0, 0, float(kWidth), float(kHeight));
	p.box(all, kBack, 40);
	{
		Gdiplus::GraphicsPath path;
		round_path(path, all, 40);
		g.SetClip(&path);
		Gdiplus::SolidBrush side(kSide);
		g.FillRectangle(&side, 0.f, 0.f, kNav, float(kHeight));
		g.ResetClip();
	}
	p.text("OpenRift", {32, 20, kNav - 40, 72}, 46, kText, At::Left, true);

	const std::pair<Page, const char *> pages[] = {
	    {Page::Status, "Status"}, {Page::Tracking, "Tracking"}, {Page::Theme, "Theme"}, {Page::Guardian, "Guardian"}, {Page::Room, "Room setup"},
	    {Page::Advanced, "Advanced"}};
	float y = kTop + 6;
	for (const auto &[page, name] : pages) {
		const RectF r(16, y, kNav - 32, 84);
		const bool lit = p.zone(r, Action::Open, int(page));
		const bool here = m.page == page || (page == Page::Advanced && (m.page == Page::Record || m.page == Page::Tune));
		if (here || lit)
			p.box(r, here ? kAccent : kLit);
		p.text(name, {r.X + 24, r.Y, r.Width - 30, r.Height}, 34, here ? kDark : kText, At::Left, true);
		if (here)
			p.text(m.page == Page::Tune ? "Tuning" : name, {kLeft, 20, 500, 72}, 42, kText, At::Left, true);
		y += 92;
	}
	p.text("Press the Oculus button to close.", {32, kBottom - 84, kNav - 56, 84}, 26, kSoft, At::Left, false, true);
	p.text(m.clock, {kRight - 260, 20, 160, 72}, 34, kSoft, At::Right);
	{
		const RectF r(kRight - 72, 20, 72, 72);
		const bool lit = p.zone(r, Action::Close);
		p.box(r, lit ? kAccent : kCard);
		Gdiplus::Pen pen(lit ? kDark : kText, 5);
		g.DrawLine(&pen, r.X + 24, r.Y + 24, r.X + 48, r.Y + 48);
		g.DrawLine(&pen, r.X + 48, r.Y + 24, r.X + 24, r.Y + 48);
	}

	switch (m.page) {
	case Page::Status: status_page(p, m); break;
	case Page::Tracking: tracking_page(p, m); break;
	case Page::Theme: {
		Gdiplus::Image *const pictures[2] = {art->pictures[0].get(), art->pictures[1].get()};
		theme_page(p, m, pictures);
		break;
	}
	case Page::Guardian: guardian_page(p, m); break;
	case Page::Room: room_page(p, m); break;
	case Page::Advanced: advanced_page(p, m); break;
	case Page::Record: record_page(p, m); break;
	case Page::Tune: tune_page(p, m); break;
	}
	if (!m.problem.empty()) {
		const RectF r(kLeft + 250, 24, 440, 64);
		p.box(r, kWarn);
		p.text(m.problem, r, 28, kDark, At::Middle, true);
	}
	g.Flush(Gdiplus::FlushIntentionSync);
	picture = read(*art->canvas);
}

int
Panel::zone_at(double x, double y) const
{
	for (size_t i = 0; i < areas.size(); i++) {
		const Zone &z = areas[i];
		if (x >= z.x && x < z.x + z.width && y >= z.y && y < z.y + z.height)
			return int(i);
	}
	return -1;
}

bool
Panel::save(const std::filesystem::path &path) const
{
	const CLSID png = {0x557cf406, 0x1a04, 0x11d3, {0x9a, 0x73, 0x00, 0x00, 0xf8, 0x1e, 0xf3, 0x2e}};
	return art->canvas->Save(path.c_str(), &png, nullptr) == Gdiplus::Ok;
}

std::vector<uint8_t>
Panel::sign(const std::string &title, const std::string &text, const std::string &time, bool recording,
            const std::filesystem::path &save_as) const
{
	Gdiplus::Bitmap bitmap(kSignWidth, kSignHeight, PixelFormat32bppPARGB);
	{
		Gdiplus::Graphics g(&bitmap);
		prepare(g);
		std::vector<Zone> none;
		Pen p{g, none, -1};
		const RectF r = text.empty() ? RectF(150, 60, 600, 100) : RectF(0, 0, float(kSignWidth), float(kSignHeight));
		p.box(r, kBack, 30);
		if (recording)
			p.dot(r.X + 46, r.Y + 50, 16, Color(255, 235, 60, 60));
		p.text(title, {r.X + 84, r.Y + 10, r.Width - 230, 80}, 42, kText, At::Left, true);
		p.text(time, {r.GetRight() - 150, r.Y + 10, 120, 80}, 40, kSoft, At::Right, true);
		if (!text.empty())
			p.text(text, {r.X + 40, r.Y + 96, r.Width - 80, 110}, 34, kText, At::Left, false, true);
		g.Flush(Gdiplus::FlushIntentionSync);
	}
	if (!save_as.empty()) {
		const CLSID png = {0x557cf406, 0x1a04, 0x11d3, {0x9a, 0x73, 0x00, 0x00, 0xf8, 0x1e, 0xf3, 0x2e}};
		bitmap.Save(save_as.c_str(), &png, nullptr);
	}
	return read(bitmap);
}

std::vector<uint8_t>
Panel::floor_line(const Boundary &boundary, const Guardian &look, int size, double metres) const
{
	Gdiplus::Bitmap bitmap(size, size, PixelFormat32bppPARGB);
	{
		Gdiplus::Graphics g(&bitmap);
		prepare(g);
		const double scale = size / metres;
		std::vector<PointF> outline;
		for (const auto &p : boundary.outline)
			outline.emplace_back(float(size / 2.0 + p.x * scale), float(size / 2.0 + p.z * scale));
		if (outline.size() >= 3) {
			const auto &c = look.colour;
			const BYTE strength = BYTE(std::clamp(look.strength, 0, 100) * 255 / 100);
			Gdiplus::SolidBrush inside(Color(BYTE(strength / 10), BYTE(c.r), BYTE(c.g), BYTE(c.b)));
			g.FillPolygon(&inside, outline.data(), int(outline.size()));
			Gdiplus::Pen line(Color(strength, BYTE(c.r), BYTE(c.g), BYTE(c.b)), float(0.04 * scale));
			line.SetLineJoin(Gdiplus::LineJoinRound);
			g.DrawPolygon(&line, outline.data(), int(outline.size()));
		}
	}
	return read(bitmap);
}

} // namespace rift_s::menu
