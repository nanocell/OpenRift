// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  How the driver and the OpenRift menu work together: the button that opens it, and whose buttons they are.
 *
 * While the menu is open its pointer uses the triggers, so the game below must not get them. The menu says that it is
 * open by renewing a time. When it hangs or dies, the time gets old and the game has its buttons back.
 */
#pragma once

#include "os/os_time.h" // windows.h

#include <atomic>
#include <cmath>
#include <cstdint>
#include <string>

class RiftSMenuShare
{
	struct Shared
	{
		std::atomic<uint32_t> open_ms; //!< Zero while the menu is closed.
	};
	HANDLE handle = nullptr, button = nullptr;
	Shared *shared = nullptr;

	static uint32_t
	now_ms()
	{
		return uint32_t(os_monotonic_get_ns() / 1000000) | 1;
	}

public:
	//! Everybody with the same name is connected. Tests use one of their own.
	explicit RiftSMenuShare(const std::wstring &name = L"Local\\rifts_menu")
	{
		handle = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(Shared),
		                            (name + L"_1").c_str());
		if (handle)
			shared = static_cast<Shared *>(MapViewOfFile(handle, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(Shared)));
		button = CreateEventW(nullptr, FALSE, FALSE, (name + L"_button_1").c_str());
	}
	~RiftSMenuShare()
	{
		if (shared)
			UnmapViewOfFile(shared);
		if (handle)
			CloseHandle(handle);
		if (button)
			CloseHandle(button);
	}
	RiftSMenuShare(const RiftSMenuShare &) = delete;
	RiftSMenuShare &
	operator=(const RiftSMenuShare &) = delete;

	bool
	available() const
	{
		return shared && button;
	}
	//! Set for each press of the button. One waiting thread takes it.
	HANDLE
	button_event() const
	{
		return button;
	}
	void
	press()
	{
		if (button)
			SetEvent(button);
	}

	//! The menu calls this all the time while it is open, and with false when it closes.
	void
	set_open(bool open)
	{
		if (shared)
			shared->open_ms.store(open ? now_ms() : 0);
	}
	//! How long ago the menu said that it is open, or nothing said: the maximum.
	uint32_t
	silent_ms() const
	{
		const uint32_t said = shared ? shared->open_ms.load() : 0;
		return said ? now_ms() - said : UINT32_MAX;
	}
	bool
	open() const
	{
		return silent_ms() < 300;
	}
};

/*!
 * Who gets the button that opens the menu. A press goes to the menu if that is ready for it, and otherwise to SteamVR
 * as without the menu. SteamVR never sees half a press.
 */
class RiftSMenuButton
{
	bool before = false, ours = false;

public:
	enum class Now
	{
		Nothing,
		Pressed, //!< The button went down now.
	};
	Now
	update(bool pressed, bool menu_ready)
	{
		const bool edge = pressed && !before;
		before = pressed;
		if (edge)
			ours = menu_ready;
		return edge ? Now::Pressed : Now::Nothing;
	}
	//! What SteamVR sees.
	bool
	for_steamvr() const
	{
		return before && !ours;
	}
};

/*!
 * Keeps one button, trigger or stick from the game while the menu is open. Afterwards a button or trigger stays away
 * until it was let go, so the one that closed the menu does not also fire in the game. A stick comes back at once: the
 * menu does not use it, and a worn one that never returns to its middle would stay away for good.
 */
class RiftSMenuMute
{
	bool until_let_go;
	bool muted = false;

public:
	RiftSMenuMute(bool wait = true) : until_let_go(wait) {}

	float
	pass(bool menu_open, float value)
	{
		if (menu_open)
			muted = true;
		else if (!until_let_go || std::abs(value) < 0.2f)
			muted = false;
		return muted ? 0 : value;
	}
	bool
	pass(bool menu_open, bool value)
	{
		return pass(menu_open, value ? 1.0f : 0.0f) != 0;
	}
};
