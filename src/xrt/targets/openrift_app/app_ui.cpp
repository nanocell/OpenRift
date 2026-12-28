// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws the OpenRift app with Direct2D.
 */
#include "app_ui.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openrift {

namespace {

std::wstring
wide(const std::string &text)
{
	std::wstring out(text.size(), L'\0');
	const int size = MultiByteToWideChar(CP_UTF8, 0, text.data(), int(text.size()), out.data(), int(out.size()));
	out.resize(size_t(std::max(size, 0)));
	return out;
}

D2D1_ROUNDED_RECT
rounded(Rect r, float radius)
{
	radius = std::min({radius, r.w / 2, r.h / 2});
	return {{r.x, r.y, r.right(), r.bottom()}, radius, radius};
}

} // namespace

Ui::Ui()
{
	if (FAILED(DWriteCreateFactory(DWRITE_FACTORY_TYPE_SHARED, __uuidof(IDWriteFactory),
	                               reinterpret_cast<IUnknown **>(write.GetAddressOf()))))
		throw std::runtime_error("DirectWrite is not available.");
	ComPtr<IDWriteFontCollection> fonts;
	write->GetSystemFontCollection(fonts.GetAddressOf());
	symbol_font = L"Segoe MDL2 Assets";
	UINT32 index = 0;
	BOOL there = FALSE;
	if (fonts && SUCCEEDED(fonts->FindFamilyName(L"Segoe Fluent Icons", &index, &there)) && there)
		symbol_font = L"Segoe Fluent Icons";
}

void
Ui::begin(ID2D1RenderTarget *t)
{
	target = t;
	zones.clear();
	tip_words.clear();
	moving = false;
	brush.Reset();
	target->CreateSolidColorBrush(colour::kText, brush.GetAddressOf());
	target->SetTextAntialiasMode(D2D1_TEXT_ANTIALIAS_MODE_GRAYSCALE);
	const auto size = target->GetSize();
	clip = {0, 0, size.width, size.height};
}

void
Ui::end()
{
	if (!tip_words.empty()) {
		const auto size = target->GetSize();
		const float width = std::ceil(width_of(tip_words, 14)) + 28, height = 36;
		Rect r{std::max(std::min(tip_at.x, size.width - width - 8), 8.f), tip_at.bottom() + 4, width, height};
		if (r.bottom() > size.height - 8)
			r.y = tip_at.y - 4 - height;
		box(r, colour::kDark, 8);
		frame(r, colour::kWarn, 1, 8);
		text(tip_words, r, 14, colour::kText, false, Align::Middle);
	}
	brush.Reset();
	target = nullptr;
}

Microsoft::WRL::ComPtr<IDWriteTextLayout>
Ui::layout(const std::string &text, float size, bool strong, float width, float height, bool wrap)
{
	auto &format = formats[{size, strong}];
	if (!format)
		write->CreateTextFormat(L"Segoe UI", nullptr, strong ? DWRITE_FONT_WEIGHT_SEMI_BOLD : DWRITE_FONT_WEIGHT_NORMAL,
		                        DWRITE_FONT_STYLE_NORMAL, DWRITE_FONT_STRETCH_NORMAL, size, L"en-us",
		                        format.GetAddressOf());
	ComPtr<IDWriteTextLayout> out;
	const std::wstring w = wide(text);
	if (!format || FAILED(write->CreateTextLayout(w.c_str(), UINT32(w.size()), format.Get(), std::max(width, 1.f),
	                                              std::max(height, 1.f), out.GetAddressOf())))
		throw std::runtime_error("Text could not be laid out.");
	if (!wrap) {
		out->SetWordWrapping(DWRITE_WORD_WRAPPING_NO_WRAP);
		out->SetParagraphAlignment(DWRITE_PARAGRAPH_ALIGNMENT_CENTER);
		DWRITE_TRIMMING trimming = {DWRITE_TRIMMING_GRANULARITY_CHARACTER, 0, 0};
		ComPtr<IDWriteInlineObject> dots;
		write->CreateEllipsisTrimmingSign(format.Get(), dots.GetAddressOf());
		out->SetTrimming(&trimming, dots.Get());
	}
	return out;
}

void
Ui::box(Rect r, D2D1_COLOR_F c, float radius)
{
	brush->SetColor(c);
	target->FillRoundedRectangle(rounded(r, radius), brush.Get());
}

void
Ui::frame(Rect r, D2D1_COLOR_F c, float width, float radius)
{
	brush->SetColor(c);
	target->DrawRoundedRectangle(rounded(r.inset(width / 2, width / 2), radius), brush.Get(), width);
}

void
Ui::dot(float x, float y, float radius, D2D1_COLOR_F c)
{
	brush->SetColor(c);
	target->FillEllipse({{x, y}, radius, radius}, brush.Get());
}

void
Ui::text(const std::string &words, Rect r, float size, D2D1_COLOR_F c, bool strong, Align align)
{
	const auto l = layout(words, size, strong, r.w, r.h, false);
	l->SetTextAlignment(align == Align::Left    ? DWRITE_TEXT_ALIGNMENT_LEADING
	                    : align == Align::Right ? DWRITE_TEXT_ALIGNMENT_TRAILING
	                                            : DWRITE_TEXT_ALIGNMENT_CENTER);
	brush->SetColor(c);
	target->DrawTextLayout({r.x, r.y}, l.Get(), brush.Get());
}

float
Ui::wrapped(const std::string &words, float x, float y, float width, float size, D2D1_COLOR_F c, bool strong)
{
	const auto l = layout(words, size, strong, width, 10000, true);
	brush->SetColor(c);
	target->DrawTextLayout({x, y}, l.Get(), brush.Get());
	DWRITE_TEXT_METRICS metrics = {};
	l->GetMetrics(&metrics);
	return metrics.height;
}

float
Ui::wrapped_height(const std::string &words, float width, float size, bool strong)
{
	DWRITE_TEXT_METRICS metrics = {};
	layout(words, size, strong, width, 10000, true)->GetMetrics(&metrics);
	return metrics.height;
}

float
Ui::width_of(const std::string &words, float size, bool strong)
{
	DWRITE_TEXT_METRICS metrics = {};
	layout(words, size, strong, 10000, 100, false)->GetMetrics(&metrics);
	return metrics.width;
}

void
Ui::symbol(const wchar_t *glyph, Rect r, float size, D2D1_COLOR_F c)
{
	auto &format = symbol_formats[size];
	if (!format) {
		write->CreateTextFormat(symbol_font.c_str(), nullptr, DWRITE_FONT_WEIGHT_NORMAL, DWRITE_FONT_STYLE_NORMAL,
		                        DWRITE_FONT_STRETCH_NORMAL, size, L"en-us", format.GetAddressOf());
		format->SetTextAlignment(DWRITE_TEXT_ALIGNMENT_CENTER);
		format->SetParagraphAlignment(DWRITE_PARAGRAPH_ALIGNMENT_CENTER);
	}
	brush->SetColor(c);
	target->DrawText(glyph, UINT32(wcslen(glyph)), format.Get(), {r.x, r.y, r.right(), r.bottom()}, brush.Get());
}

void
Ui::vr_headset(Rect r, D2D1_COLOR_F c)
{
	const float x = r.x + r.w / 2, y = r.y + r.h / 2;
	frame({x - 13, y - 5, 26, 15}, c, 1.6f, 5);
	brush->SetColor(c);
	// The strap over the head, and the nose.
	ComPtr<ID2D1Factory> factory;
	ComPtr<ID2D1PathGeometry> path;
	ComPtr<ID2D1GeometrySink> sink;
	target->GetFactory(factory.GetAddressOf());
	if (FAILED(factory->CreatePathGeometry(path.GetAddressOf())) || FAILED(path->Open(sink.GetAddressOf())))
		return;
	sink->BeginFigure({x - 10, y - 5}, D2D1_FIGURE_BEGIN_HOLLOW);
	sink->AddBezier({{x - 8, y - 13}, {x + 8, y - 13}, {x + 10, y - 5}});
	sink->EndFigure(D2D1_FIGURE_END_OPEN);
	sink->BeginFigure({x - 4, y + 9}, D2D1_FIGURE_BEGIN_HOLLOW);
	sink->AddBezier({{x - 2, y + 4}, {x + 2, y + 4}, {x + 4, y + 9}});
	sink->EndFigure(D2D1_FIGURE_END_OPEN);
	sink->Close();
	target->DrawGeometry(path.Get(), brush.Get(), 1.6f);
}

void
Ui::spinner(float x, float y, float radius, D2D1_COLOR_F c)
{
	moving = true;
	for (int i = 0; i < 8; i++) {
		const double angle = i * 3.14159265 / 4, age = std::fmod(seconds * 8 - i + 800, 8) / 8;
		c.a = float(1 - 0.85 * age);
		dot(x + radius * float(std::cos(angle)), y + radius * float(std::sin(angle)), radius / 4.5f, c);
	}
}

bool
Ui::zone(const std::string &name, Rect r, std::function<void()> press, float radius)
{
	// Only the part that can be seen.
	Rect seen{std::max(r.x, clip.x), std::max(r.y, clip.y)};
	seen.w = std::min(r.right(), clip.right()) - seen.x;
	seen.h = std::min(r.bottom(), clip.bottom()) - seen.y;
	if (seen.w > 0 && seen.h > 0)
		zones.push_back({seen, name, std::move(press), {}});
	if (show_focus && focus == name)
		frame(r.inset(-3, -3), colour::kText, 2, radius + 3);
	return hover == name;
}

void
Ui::tip(const std::string &name, Rect r, Rect at, const std::string &words)
{
	const size_t before = zones.size();
	const bool lit = zone(name, r, [] {});
	if (zones.size() == before)
		return; // Scrolled away.
	zones.back().tip = true;
	if (lit || (show_focus && focus == name)) {
		tip_words = words;
		tip_at = at;
	}
}

float
Ui::button(const std::string &name, const std::string &words, float x, float y, bool strong, bool enabled,
           std::function<void()> press)
{
	const float width = std::ceil(width_of(words, 14, true)) + 36;
	const Rect r{x, y, width, kButtonHeight};
	if (!enabled) {
		box(r, colour::kCard, 8);
		frame(r, colour::kEdge, 1, 8);
		text(words, r, 14, colour::kFaint, true, Align::Middle);
		return width;
	}
	const bool lit = zone(name, r, std::move(press), 8);
	auto back = strong ? colour::kAccent : colour::kLit;
	if (lit)
		back = strong ? colour::rgb(pressed ? 0x2aa4e6 : 0x7bd2ff) : colour::rgb(pressed ? 0x2e3a4b : 0x465871);
	box(r, back, 8);
	text(words, r, 14, strong ? colour::kDark : colour::kText, true, Align::Middle);
	return width;
}

void
Ui::toggle(const std::string &name, Rect row, bool on, std::function<void()> press)
{
	const bool lit = zone(name, row, std::move(press));
	const Rect track{row.right() - 64, row.y + row.h / 2 - 12, 44, 24};
	box(track, on ? colour::kAccent : lit ? colour::kFaint : colour::kLit, 12);
	dot(on ? track.right() - 12 : track.x + 12, track.y + 12, 8, on ? colour::kDark : colour::kText);
}

void
Ui::slider(const std::string &name, Rect r, float value, std::function<void(float)> drag)
{
	const float x = r.x + 10, width = r.w - 20, y = r.y + r.h / 2, at = x + width * std::clamp(value, 0.f, 1.f);
	const size_t before = zones.size();
	const bool lit = zone(name, r, [] {});
	if (zones.size() > before)
		zones.back().drag = std::move(drag);
	box({x, y - 3, width, 6}, colour::kLit, 3);
	box({x, y - 3, at - x, 6}, colour::kAccent, 3);
	dot(at, y, lit ? 10.f : 8.f, colour::kText);
}

void
Ui::push_clip(Rect r)
{
	clip = r;
	target->PushAxisAlignedClip({r.x, r.y, r.right(), r.bottom()}, D2D1_ANTIALIAS_MODE_ALIASED);
}

void
Ui::pop_clip()
{
	target->PopAxisAlignedClip();
	const auto size = target->GetSize();
	clip = {0, 0, size.width, size.height};
}

} // namespace openrift
