// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The headset's radio over USB, and pairing a controller with it from start to end.
 */
#pragma once

#include "rift_s_pairing.hpp"

#include <functional>
#include <string>
#include <vector>

struct os_hid_device;

namespace rift_s {

struct HidPath
{
	std::wstring path;
	unsigned feature_length = 0;
};

//! Interface 6 of the headset has the radio.
std::vector<HidPath>
find_radio();

//! The opened radio. Only while neither SteamVR nor Oculus uses the headset, otherwise this throws.
class Headset : public pairing::Transport
{
	os_hid_device *hid = nullptr;

public:
	Headset();
	~Headset() override;
	Headset(const Headset &) = delete;
	Headset &
	operator=(const Headset &) = delete;
	pairing::Bytes
	get(uint8_t report) override;
	void
	set(const pairing::Bytes &data) override;
};

enum class PairStep
{
	Waiting, //!< The headset listens, so the user can hold the buttons now.
	Found,
};
enum class PairResult
{
	Paired,
	Already,
	Stopped,
};

/*!
 * Pairs the left or right controller, waiting 90 seconds for it. @p stop is asked a few times a second.
 * Throws an exception with a text for the user if it fails.
 */
PairResult
pair(uint32_t kind, const std::function<void(PairStep)> &step, const std::function<bool()> &stop);

} // namespace rift_s
