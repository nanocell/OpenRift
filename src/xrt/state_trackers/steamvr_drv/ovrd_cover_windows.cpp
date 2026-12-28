// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Shows "..." in front of everything until the headset knows its place, see ovrd_cover_windows.hpp.
 */
#include "ovrd_cover_windows.hpp"

#include "os/os_file.h"
#include "util/u_private.h"
#include "ovrd_cover.hpp"
#include "ovrd_theme.hpp"
#include "ovrd_trigger_share.hpp"
#include "ovrd_world_status.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

template <typename... Arguments>
void
say(const char *format, Arguments... arguments)
{
	SYSTEMTIME t;
	GetLocalTime(&t);
	char text[2048] = {};
	snprintf(text, sizeof(text), format, arguments...);
	u_private_mask(text, sizeof(text)); // Logs get posted publicly.
	fprintf(stderr, "%02d:%02d:%02d.%03d island: cover %s", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds, text);
}

constexpr int kWidth = 1024, kHeight = 256;

//! White dots whose opacity is the brightness that Windows draws it with, for smooth edges.
std::vector<uint8_t>
draw()
{
	const wchar_t *text = L"...";
	std::vector<uint8_t> pixels;
	BITMAPINFO info = {};
	info.bmiHeader.biSize = sizeof(info.bmiHeader);
	info.bmiHeader.biWidth = kWidth;
	info.bmiHeader.biHeight = -kHeight; // From the top.
	info.bmiHeader.biPlanes = 1;
	info.bmiHeader.biBitCount = 32;
	info.bmiHeader.biCompression = BI_RGB;
	void *bits = nullptr;
	HDC context = CreateCompatibleDC(nullptr);
	HBITMAP bitmap = context ? CreateDIBSection(context, &info, DIB_RGB_COLORS, &bits, nullptr, 0) : nullptr;
	HFONT font = CreateFontW(-72, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
	                         CLIP_DEFAULT_PRECIS, ANTIALIASED_QUALITY, DEFAULT_PITCH, L"Segoe UI");
	if (bitmap && font) {
		const HGDIOBJ old_bitmap = SelectObject(context, bitmap), old_font = SelectObject(context, font);
		RECT area = {0, 0, kWidth, kHeight};
		FillRect(context, &area, static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH)));
		SetTextColor(context, RGB(255, 255, 255));
		SetBkMode(context, TRANSPARENT);
		RECT needed = area;
		DrawTextW(context, text, -1, &needed, DT_CENTER | DT_NOPREFIX | DT_CALCRECT);
		area.top = (kHeight - (needed.bottom - needed.top)) / 2;
		DrawTextW(context, text, -1, &area, DT_CENTER | DT_NOPREFIX);
		GdiFlush();
		const auto *from = static_cast<const uint8_t *>(bits);
		pixels.resize(size_t(kWidth) * kHeight * 4, 255);
		for (size_t i = 0; i < pixels.size(); i += 4)
			pixels[i + 3] = from[i + 1];
		SelectObject(context, old_bitmap);
		SelectObject(context, old_font);
	}
	if (font)
		DeleteObject(font);
	if (bitmap)
		DeleteObject(bitmap);
	if (context)
		DeleteDC(context);
	return pixels;
}

} // namespace

int
rift_s_cover_pictures(const fs::path &folder)
{
	auto pixels = draw();
	if (pixels.empty())
		return 1;
	for (size_t i = 0; i < pixels.size(); i += 4)
		pixels[i] = pixels[i + 1] = pixels[i + 2] = pixels[i + 3];
	BITMAPFILEHEADER file = {};
	BITMAPINFOHEADER info = {sizeof(info), kWidth, -kHeight, 1, 32, BI_RGB};
	file.bfType = 0x4d42;
	file.bfOffBits = sizeof(file) + sizeof(info);
	file.bfSize = DWORD(file.bfOffBits + pixels.size());
	std::ofstream stream(folder / "cover-dots.bmp", std::ios::binary);
	stream.write(reinterpret_cast<const char *>(&file), sizeof(file));
	stream.write(reinterpret_cast<const char *>(&info), sizeof(info));
	stream.write(reinterpret_cast<const char *>(pixels.data()), pixels.size());
	return stream.good() ? 0 : 1;
}

namespace {

//! Two overlays in front of the head: a black one that hides everything, and the text on it.
class Cover
{
	vr::IVROverlay &overlays;
	vr::IVRApplications &applications;
	std::atomic<unsigned long long> &alive;
	vr::VROverlayHandle_t black = vr::k_ulOverlayHandleInvalid, words = vr::k_ulOverlayHandleInvalid;
	RiftSCover cover;
	RiftSHeldView held;
	RiftSTriggerShare follows{true, kRiftSFollows};
	bool drawn = false, shown = false, island = false;
	Clock::time_point next_attempt{}, shown_since{};

	bool
	create(const char *key, const char *name, float width, float distance, uint32_t order, vr::VROverlayHandle_t &made)
	{
		if (made != vr::k_ulOverlayHandleInvalid)
			return true;
		if (overlays.CreateOverlay(key, name, &made) != vr::VROverlayError_None) {
			made = vr::k_ulOverlayHandleInvalid;
			return false;
		}
		const vr::HmdMatrix34_t ahead = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, -distance}}};
		overlays.SetOverlayWidthInMeters(made, width);
		overlays.SetOverlaySortOrder(made, order);
		overlays.SetOverlayTransformTrackedDeviceRelative(made, vr::k_unTrackedDeviceIndex_Hmd, &ahead);
		return true;
	}

	//! SteamVR takes no pictures before its compositor runs.
	bool
	prepare()
	{
		if (drawn)
			return true;
		if (Clock::now() < next_attempt)
			return false;
		next_attempt = Clock::now() + std::chrono::milliseconds(200);
		// Wider than the lenses can show, even at their edges.
		if (!create("monado.cover.black", "Rift S cover", 8, 1.6f, 0x7ffffff0, black) ||
		    !create("monado.cover.words", "Rift S cover text", 1.1f, 1.5f, 0x7ffffff1, words))
			return false;
		std::vector<uint8_t> dark(64 * 64 * 4, 0);
		for (size_t i = 3; i < dark.size(); i += 4)
			dark[i] = 255;
		if (overlays.SetOverlayRaw(black, dark.data(), 64, 64, 4) != vr::VROverlayError_None)
			return false;
		auto pixels = draw();
		if (pixels.empty() ||
		    overlays.SetOverlayRaw(words, pixels.data(), kWidth, kHeight, 4) != vr::VROverlayError_None)
			return false;
		return drawn = true;
	}

public:
	Cover(vr::IVROverlay &o, vr::IVRApplications &a, std::atomic<unsigned long long> &l) : overlays(o), applications(a), alive(l)
	{
		const auto choice = rift_s_theme_read();
		island = !choice || choice->theme == RiftSTheme::Island;
	}
	~Cover()
	{
		for (auto overlay : {words, black})
			if (overlay != vr::k_ulOverlayHandleInvalid)
				overlays.DestroyOverlay(overlay);
	}
	//! Returns whether there is something to do soon.
	bool
	update(bool in_setup)
	{
		const auto now = Clock::now();
		const World world = world_status();
		RiftSCover::Now state = {};
		state.in_setup = in_setup || world.state == "setup";
		state.waiting = held.update(world, follows.read(0, kRiftSFollowsMs) > 0);
		state.first = world.room_first;
		state.worn = world.worn;
		// A driver that says nothing any more has ended, and no island will come.
		state.scene_ready =
		    !island || !shown || world.state.empty() ||
		    applications.GetSceneApplicationState() == vr::EVRSceneApplicationState_Running;
		const auto picture = cover.update(state, now);
		if (picture.opacity > 0)
			alive = GetTickCount64(); // From here on a call that hangs could leave the user in the dark.
		const bool show = picture.opacity > 0 && prepare();
		if (show) {
			overlays.SetOverlayAlpha(black, picture.opacity);
			// The text goes first.
			overlays.SetOverlayAlpha(words, (std::max)(0.0f, 2 * picture.opacity - 1));
		}
		if (show != shown) {
			shown = show;
			if (show) {
				overlays.ShowOverlay(black);
				overlays.ShowOverlay(words);
				shown_since = now;
				say("on, first=%d worn=%d\n", state.first, state.worn);
			} else {
				overlays.HideOverlay(words);
				overlays.HideOverlay(black);
				say("off after %.1f s, room=%s waiting=%d setup=%d scene=%d\n",
				    std::chrono::duration<double>(now - shown_since).count(), world.state.c_str(), state.waiting,
				    state.in_setup, state.scene_ready);
			}
		}
		if (!shown && picture.opacity == 0)
			alive = 0;
		return shown || picture.opacity > 0;
	}
};

constexpr unsigned long long kLongestCall = 5000;

} // namespace

RiftSCoverThread::RiftSCoverThread(Get get, std::function<void()> h) : hangs(std::move(h))
{
	vr::EVRInitError error = vr::VRInitError_None;
	auto *overlays = static_cast<vr::IVROverlay *>(get(vr::IVROverlay_Version, &error));
	auto *applications = static_cast<vr::IVRApplications *>(get(vr::IVRApplications_Version, &error));
	done = CreateEventW(nullptr, TRUE, FALSE, nullptr);
	if (!overlays || !applications || !done) {
		say("SteamVR lacks an interface, error %d\n", int(error));
		return;
	}
	worker = std::thread([this, overlays, applications] {
		try {
			Cover cover(*overlays, *applications, alive);
			bool busy = true;
			while (WaitForSingleObject(done, busy ? 20 : 100) == WAIT_TIMEOUT)
				busy = cover.update(in_setup);
		} catch (const std::exception &problem) {
			say("stopped: %s\n", problem.what());
		}
		alive = 0;
	});
	watcher = std::thread([this] {
		while (WaitForSingleObject(done, 250) == WAIT_TIMEOUT) {
			const unsigned long long last = alive;
			if (last != 0 && GetTickCount64() - last > kLongestCall) {
				say("gets no answer from SteamVR, this program ends\n");
				hangs();
				TerminateProcess(GetCurrentProcess(), 2);
			}
		}
	});
}

RiftSCoverThread::~RiftSCoverThread()
{
	if (done)
		SetEvent(done);
	if (watcher.joinable())
		watcher.join();
	if (worker.joinable())
		worker.join();
	if (done)
		CloseHandle(done);
}
