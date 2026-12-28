// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What room setup shows in the headset: pictures, a dialog and a pointer.
 */
#include "rift_s_room_view.hpp"
#include "rift_s_system.hpp"

#include "util/u_private.h"

#include <d3d11.h>
#include <dxgi1_2.h>

#include <cstdio>
#include <cstring>

namespace rift_s::room {

namespace {

void
put(uint8_t *pixel, int r, int g, int b, double a)
{
	// Colours are stored multiplied by the opacity, so that nothing of them is left where it is zero.
	a = std::clamp(a, 0.0, 1.0);
	pixel[0] = uint8_t(std::lround(r * a));
	pixel[1] = uint8_t(std::lround(g * a));
	pixel[2] = uint8_t(std::lround(b * a));
	pixel[3] = uint8_t(std::lround(255 * a));
}

//! 1 inside a line of this half width, falling to 0 over one pixel. All in pixels.
double
coverage(double distance, double half_width)
{
	return std::clamp(half_width + 0.5 - std::abs(distance), 0.0, 1.0);
}

} // namespace

const char *program = "room";
bool keep_log = false;

void
note(const char *format, ...)
{
	static FILE *file = [] {
		const auto folder = system::data_folder();
		return folder.empty() ? nullptr
		                      : _wfopen((folder / (std::string("rift-s-") + program + ".log")).c_str(), keep_log ? L"a" : L"w");
	}();
	if (!file)
		return;
	SYSTEMTIME now;
	GetLocalTime(&now);
	fprintf(file, "%02d:%02d:%02d.%03d ", now.wHour, now.wMinute, now.wSecond, now.wMilliseconds);
	char text[4096];
	va_list arguments;
	va_start(arguments, format);
	vsnprintf(text, sizeof(text), format, arguments);
	va_end(arguments);
	u_private_mask(text, sizeof(text)); // Logs get posted publicly.
	fprintf(file, "%s\n", text);
	fflush(file);
}

vr::HmdMatrix34_t
matrix(const Frame &f)
{
	vr::HmdMatrix34_t m;
	for (int row = 0; row < 3; row++) {
		m.m[row][0] = float(f.x[row]);
		m.m[row][1] = float(f.y[row]);
		m.m[row][2] = float(f.z[row]);
		m.m[row][3] = float(f.at[row]);
	}
	return m;
}

Frame
frame(const vr::HmdMatrix34_t &m)
{
	Frame f;
	for (int row = 0; row < 3; row++) {
		f.x[row] = m.m[row][0];
		f.y[row] = m.m[row][1];
		f.z[row] = m.m[row][2];
		f.at[row] = m.m[row][3];
	}
	return f;
}


/*
 * Overlays
 */

Graphics::Graphics(vr::IVRSystem *system)
{
	// SteamVR can only take textures from the graphics card that it draws with.
	int32_t index = -1;
	system->GetDXGIOutputInfo(&index);
	IDXGIFactory1 *factory = nullptr;
	IDXGIAdapter1 *adapter = nullptr;
	if (index >= 0 && SUCCEEDED(CreateDXGIFactory1(__uuidof(IDXGIFactory1), reinterpret_cast<void **>(&factory))))
		factory->EnumAdapters1(UINT(index), &adapter);
	const HRESULT result =
	    D3D11CreateDevice(adapter, adapter ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE, nullptr,
	                      D3D11_CREATE_DEVICE_BGRA_SUPPORT, nullptr, 0, D3D11_SDK_VERSION, &device, nullptr, &context);
	note("graphics: adapter %d, result 0x%08lx", index, (unsigned long)result);
	if (adapter)
		adapter->Release();
	if (factory)
		factory->Release();
}

Graphics::~Graphics()
{
	if (context)
		context->Release();
	if (device)
		device->Release();
}

Picture::Picture(vr::IVROverlay *o, Graphics &g, const std::string &key, uint32_t order) : overlay(o), graphics(g), name(key)
{
	const int error =
	    overlay->CreateOverlay((std::string("rift_s.") + program + "." + key).c_str(), "OpenRift", &handle);
	check("create", error);
	if (error != 0)
		handle = vr::k_ulOverlayHandleInvalid;
	overlay->SetOverlaySortOrder(handle, order);
	flag(vr::VROverlayFlags_IsPremultiplied);
}

Picture::~Picture()
{
	if (handle != vr::k_ulOverlayHandleInvalid)
		overlay->DestroyOverlay(handle);
	if (texture)
		texture->Release();
}

void
Picture::check(const char *what, int error)
{
	if (error != 0 && error != last_error)
		note("%s: %s failed, error %d", name.c_str(), what, error);
	if (error != 0)
		last_error = error;
}

ID3D11Texture2D *
Picture::canvas(int width, int height)
{
	if (!graphics.device || (texture && width == texture_width && height == texture_height))
		return texture;
	if (texture)
		texture->Release();
	texture = nullptr;
	D3D11_TEXTURE2D_DESC wanted = {};
	wanted.Width = UINT(width);
	wanted.Height = UINT(height);
	wanted.MipLevels = 1;
	wanted.ArraySize = 1;
	wanted.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
	wanted.SampleDesc.Count = 1;
	wanted.Usage = D3D11_USAGE_DEFAULT;
	wanted.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
	wanted.MiscFlags = D3D11_RESOURCE_MISC_SHARED;
	const HRESULT result = graphics.device->CreateTexture2D(&wanted, nullptr, &texture);
	if (FAILED(result))
		note("%s: no texture, 0x%08lx", name.c_str(), (unsigned long)result);
	texture_width = width;
	texture_height = height;
	return texture;
}

void
Picture::present()
{
	const vr::Texture_t shared = {texture, vr::TextureType_DirectX, vr::ColorSpace_Gamma};
	picture_error = overlay->SetOverlayTexture(handle, &shared);
	check("picture", picture_error);
}

void
Picture::paint(const std::vector<uint8_t> &rgba, int width, int height)
{
	if (!canvas(width, height)) {
		picture_error =
		    overlay->SetOverlayRaw(handle, const_cast<uint8_t *>(rgba.data()), uint32_t(width), uint32_t(height), 4);
		check("raw picture", picture_error);
		return;
	}
	graphics.context->UpdateSubresource(texture, 0, nullptr, rgba.data(), UINT(width) * 4, 0);
	graphics.context->Flush();
	present();
}

void
Picture::size(double metres)
{
	overlay->SetOverlayWidthInMeters(handle, float(metres));
}

void
Picture::place(const Frame &raw)
{
	const auto m = matrix(raw);
	check("place", overlay->SetOverlayTransformAbsolute(handle, vr::TrackingUniverseRawAndUncalibrated, &m));
}

void
Picture::place_on(vr::TrackedDeviceIndex_t device, const Frame &local)
{
	const auto m = matrix(local);
	check("place on a device", overlay->SetOverlayTransformTrackedDeviceRelative(handle, device, &m));
}

void
Picture::show(bool on)
{
	if (on == visible)
		return;
	show_error = on ? overlay->ShowOverlay(handle) : overlay->HideOverlay(handle);
	check("show", show_error);
	if (show_error == 0)
		visible = on; // Otherwise it is tried again.
}

void
Picture::alpha(double a)
{
	overlay->SetOverlayAlpha(handle, float(a));
}

void
Picture::texel_aspect(double aspect)
{
	overlay->SetOverlayTexelAspect(handle, float(aspect));
}

void
Picture::flag(vr::VROverlayFlags f)
{
	check("flag", overlay->SetOverlayFlag(handle, f, true));
}

void
Picture::take_pointer(int width, int height)
{
	const vr::HmdVector2_t scale = {float(width), float(height)};
	check("pointer scale", overlay->SetOverlayMouseScale(handle, &scale));
	check("pointer", overlay->SetOverlayInputMethod(handle, vr::VROverlayInputMethod_Mouse));
	flag(vr::VROverlayFlags_HideLaserIntersection); // We draw our own dot.
	flag(vr::VROverlayFlags_MakeOverlaysInteractiveIfVisible);
}

bool
Picture::next_event(vr::VREvent_t &event)
{
	return overlay->PollNextOverlayEvent(handle, &event, sizeof(event));
}

bool
save_view(vr::IVRCompositor *compositor, Graphics &graphics, const std::filesystem::path &path,
          const std::function<bool()> &go_on)
{
	void *view = nullptr;
	const int error = compositor && graphics.device
	                      ? compositor->GetMirrorTextureD3D11(vr::Eye_Left, graphics.device, &view)
	                      : -1;
	if (error != 0 || !view) {
		note("view: not available, error %d", error);
		return false;
	}
	auto *mirror = static_cast<ID3D11ShaderResourceView *>(view);
	ID3D11Resource *resource = nullptr;
	mirror->GetResource(&resource);
	auto *source = static_cast<ID3D11Texture2D *>(resource); // Mirrors are always two-dimensional.
	D3D11_TEXTURE2D_DESC desc = {};
	source->GetDesc(&desc);
	note("view: %u x %u, format %d", desc.Width, desc.Height, int(desc.Format));
	const bool rgb = desc.Format == DXGI_FORMAT_R8G8B8A8_UNORM || desc.Format == DXGI_FORMAT_R8G8B8A8_UNORM_SRGB ||
	                 desc.Format == DXGI_FORMAT_R8G8B8A8_TYPELESS;
	const bool bgr = desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM || desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB ||
	                 desc.Format == DXGI_FORMAT_B8G8R8A8_TYPELESS;
	const UINT width = desc.Width, height = desc.Height;
	desc.MipLevels = desc.ArraySize = 1;
	desc.Usage = D3D11_USAGE_STAGING;
	desc.BindFlags = desc.MiscFlags = 0;
	desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
	ID3D11Texture2D *copy = nullptr;
	bool saved = false;
	if ((rgb || bgr) && desc.SampleDesc.Count == 1 && SUCCEEDED(graphics.device->CreateTexture2D(&desc, nullptr, &copy))) {
		D3D11_MAPPED_SUBRESOURCE mapped = {};
		// SteamVR may only start to fill the mirror now that somebody has it, so it is empty at first.
		const auto start = GetTickCount64();
		bool readable = false, empty = true;
		while (empty) {
			graphics.context->CopySubresourceRegion(copy, 0, 0, 0, 0, source, 0, nullptr);
			readable = SUCCEEDED(graphics.context->Map(copy, 0, D3D11_MAP_READ, 0, &mapped));
			if (!readable)
				break;
			for (UINT y = 0; y < height && empty; y += 8) {
				const auto *line = static_cast<const uint8_t *>(mapped.pData) + size_t(y) * mapped.RowPitch;
				for (UINT x = 0; x < width && empty; x += 8)
					empty = !line[x * 4] && !line[x * 4 + 1] && !line[x * 4 + 2];
			}
			if (!empty || GetTickCount64() - start > 4000)
				break;
			graphics.context->Unmap(copy, 0);
			readable = false;
			if (!go_on())
				break;
		}
		note("view: %s after %llu ms", !readable ? "not readable" : empty ? "still black" : "there",
		     (unsigned long long)(GetTickCount64() - start));
		FILE *file = readable && !empty ? _wfopen(path.c_str(), L"wb") : nullptr;
		if (file) {
			BITMAPFILEHEADER head = {};
			BITMAPINFOHEADER info = {};
			info.biSize = sizeof(info);
			info.biWidth = LONG(width);
			info.biHeight = -LONG(height);
			info.biPlanes = 1;
			info.biBitCount = 32;
			head.bfType = 0x4d42;
			head.bfOffBits = sizeof(head) + sizeof(info);
			head.bfSize = head.bfOffBits + width * height * 4;
			saved = fwrite(&head, sizeof(head), 1, file) == 1 && fwrite(&info, sizeof(info), 1, file) == 1;
			std::vector<uint8_t> row(size_t(width) * 4);
			for (UINT y = 0; y < height && saved; y++) {
				memcpy(row.data(), static_cast<uint8_t *>(mapped.pData) + size_t(y) * mapped.RowPitch, row.size());
				for (size_t i = 0; i < row.size(); i += 4) {
					if (rgb)
						std::swap(row[i], row[i + 2]);
					row[i + 3] = 255;
				}
				saved = fwrite(row.data(), row.size(), 1, file) == 1;
			}
			saved = fclose(file) == 0 && saved;
		}
		copy->Release();
	}
	resource->Release();
	compositor->ReleaseMirrorTextureD3D11(mirror);
	return saved;
}


/*
 * Dialog
 */

bool
Dialog::operator==(const Dialog &o) const
{
	if (title != o.title || text != o.text || hover != o.hover || buttons.size() != o.buttons.size())
		return false;
	for (size_t i = 0; i < buttons.size(); i++)
		if (buttons[i].text != o.buttons[i].text || buttons[i].enabled != o.buttons[i].enabled)
			return false;
	return true;
}

DialogView::DialogView(vr::IVROverlay *overlay, Graphics &graphics) : picture(overlay, graphics, "dialog", 104)
{
	picture.size(kMetres);
	BITMAPINFO info = {};
	info.bmiHeader.biSize = sizeof(info.bmiHeader);
	info.bmiHeader.biWidth = kWidth;
	info.bmiHeader.biHeight = -kHeight;
	info.bmiHeader.biPlanes = 1;
	info.bmiHeader.biBitCount = 32;
	dc = CreateCompatibleDC(nullptr);
	void *bits = nullptr;
	bitmap = CreateDIBSection(dc, &info, DIB_RGB_COLORS, &bits, nullptr, 0);
	pixels = static_cast<uint8_t *>(bits);
	if (bitmap)
		previous = SelectObject(dc, bitmap);
}

DialogView::~DialogView()
{
	if (previous)
		SelectObject(dc, previous);
	if (bitmap)
		DeleteObject(bitmap);
	if (dc)
		DeleteDC(dc);
}

RECT
DialogView::button_area(size_t index, size_t count)
{
	const LONG gap = 28, edge = 48, height = 118;
	const LONG width = LONG((kWidth - 2 * edge - gap * LONG(count - 1)) / LONG(count));
	const LONG left = edge + LONG(index) * (width + gap);
	return {left, kHeight - edge - height, left + width, kHeight - edge};
}

void
DialogView::show(const Dialog &dialog)
{
	if (!pixels || (drawn && dialog == shown))
		return;
	if (!drawn || dialog.title != shown.title || dialog.text != shown.text) {
		printf("\n%s\n%s\n", dialog.title.c_str(), dialog.text.c_str());
		note("dialog: %s", dialog.title.c_str());
	}
	shown = dialog;

	auto fill = [&](RECT r, COLORREF colour) {
		HBRUSH brush = CreateSolidBrush(colour);
		FillRect(dc, &r, brush);
		DeleteObject(brush);
	};
	auto write = [&](const std::string &text, RECT r, int size, int weight, COLORREF colour, UINT how) {
		HFONT font = CreateFontW(-size, 0, 0, 0, weight, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
		                         CLIP_DEFAULT_PRECIS, ANTIALIASED_QUALITY, DEFAULT_PITCH, L"Segoe UI");
		HGDIOBJ old = SelectObject(dc, font);
		SetTextColor(dc, colour);
		DrawTextA(dc, text.c_str(), -1, &r, how | DT_NOPREFIX);
		SelectObject(dc, old);
		DeleteObject(font);
	};
	SetBkMode(dc, TRANSPARENT);
	fill({0, 0, kWidth, kHeight}, RGB(24, 29, 37));
	fill({0, 0, kWidth, 8}, RGB(70, 190, 255));
	write(dialog.title, {48, 34, kWidth - 48, 110}, 54, FW_SEMIBOLD, RGB(255, 255, 255), DT_LEFT | DT_SINGLELINE);
	write(dialog.text, {48, 124, kWidth - 48, kHeight - 180}, 39, FW_NORMAL, RGB(218, 224, 232), DT_LEFT | DT_WORDBREAK);
	for (size_t i = 0; i < dialog.buttons.size(); i++) {
		const auto &button = dialog.buttons[i];
		const RECT r = button_area(i, dialog.buttons.size());
		const bool lit = button.enabled && int(i) == dialog.hover;
		fill(r, !button.enabled ? RGB(38, 44, 54) : lit ? RGB(70, 190, 255) : RGB(58, 72, 92));
		write(button.text, r, 44, FW_SEMIBOLD,
		      !button.enabled ? RGB(110, 118, 130) : lit ? RGB(10, 20, 30) : RGB(255, 255, 255),
		      DT_CENTER | DT_VCENTER | DT_SINGLELINE);
	}
	GdiFlush();

	std::vector<uint8_t> rgba(size_t(kWidth) * kHeight * 4);
	for (size_t i = 0; i < rgba.size(); i += 4) {
		put(&rgba[i], pixels[i + 2], pixels[i + 1], pixels[i], 0.96);
	}
	picture.paint(rgba, kWidth, kHeight);
	drawn = true;
}

void
DialogView::follow(const Frame &head, double seconds)
{
	if (follower.update(head, seconds, 1.5, 0.12))
		picture.place(follower.place);
	picture.show(drawn);
}

void
DialogView::fade(bool out)
{
	picture.alpha(out ? 0.25 : 1);
}

std::optional<double>
DialogView::meet(const Ray &ray) const
{
	const auto hit = room::meet(ray, follower.place);
	const double half = kMetres / 2;
	if (!hit || std::abs(hit->x) > half || std::abs(hit->y) > half * kHeight / kWidth)
		return std::nullopt;
	return hit->distance;
}

int
DialogView::button_at(const Ray &ray, const Dialog &dialog) const
{
	const auto hit = room::meet(ray, follower.place);
	if (!hit)
		return -1;
	const double x = (hit->x / kMetres + 0.5) * kWidth, y = kHeight / 2.0 - hit->y / kMetres * kWidth;
	for (size_t i = 0; i < dialog.buttons.size(); i++) {
		const RECT r = button_area(i, dialog.buttons.size());
		if (dialog.buttons[i].enabled && x >= r.left && x < r.right && y >= r.top && y < r.bottom)
			return int(i);
	}
	return -1;
}


/*
 * Pointer
 */

PointerView::PointerView(vr::IVROverlay *overlay, Graphics &graphics)
    : line(overlay, graphics, "pointer", 105), dot(overlay, graphics, "dot", 106)
{
	std::vector<uint8_t> beam(64 * 4 * 4);
	for (int y = 0; y < 4; y++)
		for (int x = 0; x < 64; x++)
			put(&beam[size_t(y * 64 + x) * 4], 200, 235, 255, 0.85 - 0.4 * x / 63);
	line.paint(beam, 64, 4);

	std::vector<uint8_t> disc(64 * 64 * 4);
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			const double r = std::hypot(x - 31.5, y - 31.5);
			const bool rim = r > 20;
			put(&disc[size_t(y * 64 + x) * 4], rim ? 20 : 255, rim ? 40 : 255, rim ? 60 : 255, coverage(r, 29));
		}
	dot.paint(disc, 64, 64);
	dot.size(0.035);
}

void
PointerView::show(uint32_t controller, const Frame &hand, const Ray &ray, Vec eye, double length, bool hit, bool on_floor,
                  bool with_line)
{
	// The beam moves with the controller by itself, so it does not lag behind the hand.
	const Ray local{hand.in(ray.from), hand.turn_in(ray.along)};
	line.size(length);
	line.texel_aspect(length * 4 / 64 / 0.006); // Six millimetres wide at any length.
	line.place_on(controller, beam(local, length, hand.in(eye)));
	line.show(with_line);
	if (hit) {
		const Vec end = ray.from + unit(ray.along) * length;
		Frame at = beam(ray, 2 * length, eye);
		at.at = end;
		dot.place(on_floor ? lying(0, {end[0], end[2]}, end[1] + 0.01) : at);
	}
	dot.show(hit);
}

void
PointerView::hide()
{
	line.show(false);
	dot.show(false);
}

} // namespace rift_s::room
