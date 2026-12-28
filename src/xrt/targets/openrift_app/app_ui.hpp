// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws the OpenRift app with Direct2D. Everything is in units of 1/96 inch, so it is sharp on every screen.
 *
 * A page is drawn anew each time. Whatever can be pressed is noted while it is drawn, together with what it does, so the
 * picture and the places to press always agree.
 */
#pragma once

#include "os/os_time.h" // windows.h

#include <d2d1.h>
#include <dwrite.h>
#include <wrl/client.h>

#include <functional>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace openrift {

namespace colour {
inline constexpr D2D1_COLOR_F
rgb(unsigned value, float alpha = 1)
{
	return {float(value >> 16 & 255) / 255, float(value >> 8 & 255) / 255, float(value & 255) / 255, alpha};
}
// Those of the menu in the headset.
inline constexpr D2D1_COLOR_F kBack = rgb(0x1a1f28), kSide = rgb(0x151920), kCard = rgb(0x242c39), kLit = rgb(0x38465a),
                              kEdge = rgb(0x303a4a), kAccent = rgb(0x46beff), kDark = rgb(0x0a141e), kText = rgb(0xffffff),
                              kSoft = rgb(0xa8b4c4), kGood = rgb(0x50d782), kWarn = rgb(0xffc446), kFaint = rgb(0x56647a);
} // namespace colour

//! Glyphs that both Segoe MDL2 Assets (Windows 10) and Segoe Fluent Icons (Windows 11) have.
namespace icon {
//! kHeadset is drawn by Ui::vr_headset().
inline constexpr wchar_t kHome[] = L"\uE80F", kUsb[] = L"\uE88E", kController[] = L"\uE7FC", kRoom[] = L"\uE909",
                         kSettings[] = L"\uE713", kUpdate[] = L"\uE895", kCheck[] = L"\uE73E", kWarning[] = L"\uE7BA",
                         kHeadset[] = L"", kChip[] = L"\uE950", kPlay[] = L"\uE768", kFolder[] = L"\uE8B7",
                         kInfo[] = L"\uE946";
} // namespace icon

struct Rect
{
	float x = 0, y = 0, w = 0, h = 0;

	float
	right() const
	{
		return x + w;
	}
	float
	bottom() const
	{
		return y + h;
	}
	bool
	has(float px, float py) const
	{
		return px >= x && px < x + w && py >= y && py < y + h;
	}
	Rect
	inset(float dx, float dy) const
	{
		return {x + dx, y + dy, w - 2 * dx, h - 2 * dy};
	}
};

enum class Align
{
	Left,
	Middle,
	Right,
};

struct Zone
{
	Rect rect;
	std::string name;
	std::function<void()> press;
	std::function<void(float)> drag; //!< For sliders: 0 at the left end, 1 at the right.
	bool tip = false;                //!< Only shows a tooltip.
};

class Ui
{
	template <typename T> using ComPtr = Microsoft::WRL::ComPtr<T>;
	ComPtr<IDWriteFactory> write;
	ComPtr<IDWriteTextFormat> symbols;
	std::wstring symbol_font;
	std::map<std::tuple<float, bool>, ComPtr<IDWriteTextFormat>> formats;
	std::map<float, ComPtr<IDWriteTextFormat>> symbol_formats;
	ComPtr<ID2D1SolidColorBrush> brush;
	ID2D1RenderTarget *target = nullptr;
	std::string tip_words; //!< The tooltip to draw on top of everything, if any.
	Rect tip_at{};

	ComPtr<IDWriteTextLayout>
	layout(const std::string &text, float size, bool strong, float width, float height, bool wrap);

public:
	std::vector<Zone> zones;
	std::string hover, focus; //!< Names of zones.
	bool show_focus = false;
	bool pressed = false;
	Rect clip{};              //!< Zones outside of it cannot be pressed.
	double seconds = 0;       //!< For what moves.
	bool moving = false;      //!< Set while drawing something that moves.

	Ui();
	void
	begin(ID2D1RenderTarget *t);
	void
	end();

	void
	box(Rect r, D2D1_COLOR_F c, float radius = 10);
	void
	frame(Rect r, D2D1_COLOR_F c, float width = 1, float radius = 10);
	void
	dot(float x, float y, float radius, D2D1_COLOR_F c);
	//! One line, in the middle of the height of @p r. Too long text ends in "...".
	void
	text(const std::string &words, Rect r, float size, D2D1_COLOR_F c, bool strong = false, Align align = Align::Left);
	//! Several lines from the top. Returns the height.
	float
	wrapped(const std::string &words, float x, float y, float width, float size, D2D1_COLOR_F c, bool strong = false);
	float
	wrapped_height(const std::string &words, float width, float size, bool strong = false);
	float
	width_of(const std::string &words, float size, bool strong = false);
	void
	symbol(const wchar_t *glyph, Rect r, float size, D2D1_COLOR_F c);
	//! The fonts only have headphones.
	void
	vr_headset(Rect r, D2D1_COLOR_F c);
	void
	spinner(float x, float y, float radius, D2D1_COLOR_F c);

	//! Notes something that can be pressed. Returns whether the pointer is on it.
	bool
	zone(const std::string &name, Rect r, std::function<void()> press, float radius = 10);
	//! Shows @p words next to @p at while the pointer or the keyboard is on @p r.
	void
	tip(const std::string &name, Rect r, Rect at, const std::string &words);
	//! Buttons are as wide as their words. Returns the width.
	float
	button(const std::string &name, const std::string &words, float x, float y, bool strong, bool enabled,
	       std::function<void()> press);
	static constexpr float kButtonHeight = 36;
	void
	toggle(const std::string &name, Rect row, bool on, std::function<void()> press);
	void
	slider(const std::string &name, Rect r, float value, std::function<void(float)> drag);

	void
	push_clip(Rect r);
	void
	pop_clip();
};

} // namespace openrift
