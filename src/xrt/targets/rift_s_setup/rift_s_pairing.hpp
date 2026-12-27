// Copyright 2026, lbgos
// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Pairs Touch controllers with a Rift S, without the Oculus software.
 *
 * C++ version of settings-app/src-tauri/src/pairing_protocol.rs. The headset has its own radio and keeps its
 * own list of controllers: discovery mode, a temporary connection, the pair command, then an app restart of the
 * controller. There are no firmware update or unpair commands in here.
 *
 * Lengths include the report number.
 */
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace rift_s::pairing {

using Bytes = std::vector<uint8_t>;
using Error = std::runtime_error;

constexpr uint32_t kLeft = 0x13001101;
constexpr uint32_t kRight = 0x13011101;

struct Controller
{
	uint64_t id = 0;
	uint32_t kind = 0;
	bool corrupt = false;

	bool
	operator==(const Controller &o) const
	{
		return id == o.id && kind == o.kind && corrupt == o.corrupt;
	}
};

struct Transport
{
	virtual ~Transport() = default;
	virtual Bytes
	get(uint8_t report) = 0;
	virtual void
	set(const Bytes &data) = 0;
};

template <typename T>
T
read_le(const uint8_t *data)
{
	T value = 0;
	for (size_t i = 0; i < sizeof(T); i++)
		value |= T(data[i]) << (8 * i);
	return value;
}

template <typename T>
void
append_le(Bytes &out, T value)
{
	for (size_t i = 0; i < sizeof(T); i++)
		out.push_back(uint8_t(value >> (8 * i)));
}

//! Report 0x11 lists the paired controllers, 0x0c those that ask to be paired.
inline std::vector<Controller>
parse_list(const Bytes &data, uint8_t report)
{
	const size_t count_offset = report == 0x11 ? 1 : 2;
	if (data.size() <= count_offset || data[0] != report)
		throw Error("The headset sent an invalid controller list.");
	const size_t count = data[count_offset], start = count_offset + 1;
	if (count > 4 || data.size() < start + count * 28)
		throw Error("The headset sent an incomplete controller list.");
	std::vector<Controller> list;
	for (size_t i = 0; i < count; i++) {
		const uint8_t *record = data.data() + start + i * 28;
		list.push_back({read_le<uint64_t>(record), read_le<uint32_t>(record + 8), (record[27] & 1) != 0});
	}
	return list;
}

class Radio
{
	using Clock = std::chrono::steady_clock;
	Transport &hid;

	static void
	pause(int ms)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(ms));
	}

	Bytes
	idle()
	{
		const auto deadline = Clock::now() + std::chrono::seconds(5);
		while (true) {
			auto data = hid.get(0x0b);
			if (data.size() < 7 || data[0] != 0x0b)
				throw Error("The headset sent an incomplete radio status.");
			if (data[2] == 0)
				return data;
			if (Clock::now() >= deadline)
				throw Error("The headset radio stays busy.");
			pause(10);
		}
	}

public:
	explicit Radio(Transport &transport) : hid(transport) {}

	void
	command(const Bytes &data)
	{
		const uint8_t sequence = idle()[1];
		// Never repeat a write: one that seems to have failed may still have been carried out.
		hid.set(data);
		const auto deadline = Clock::now() + std::chrono::seconds(5);
		while (true) {
			auto reply = idle();
			if (reply[1] != sequence) {
				const auto status = read_le<uint32_t>(reply.data() + 3);
				if (status == 0)
					return;
				char text[96];
				snprintf(text, sizeof(text), "The headset radio rejected command 0x%02x: 0x%x.", data[0],
				         status);
				throw Error(text);
			}
			if (Clock::now() >= deadline)
				throw Error("The headset radio did not acknowledge a command.");
			pause(10);
		}
	}

	uint8_t
	mode()
	{
		auto data = hid.get(0x0a);
		if (data.size() < 2 || data[0] != 0x0a || data[1] > 2)
			throw Error("The headset reports an unknown radio mode.");
		return data[1];
	}

	//! 1 is discovery.
	void
	set_mode(uint8_t mode_value)
	{
		command({0x0a, mode_value});
		if (mode() != mode_value)
			throw Error("The headset radio did not change its mode.");
	}

	std::vector<Controller>
	paired()
	{
		return parse_list(hid.get(0x11), 0x11);
	}
	std::vector<Controller>
	advertising()
	{
		return parse_list(hid.get(0x0c), 0x0c);
	}

	void
	pair(const Controller &selected)
	{
		if ((selected.kind != kLeft && selected.kind != kRight) || selected.id == 0 || selected.corrupt)
			throw Error("This controller's type or firmware is not supported.");
		const auto before = paired();
		for (const auto &old : before)
			if (old.id == selected.id)
				throw Error("This controller is already paired.");
		if (before.size() >= 4)
			throw Error("The headset's pairing list is full. Nothing was removed from it.");
		const auto seen = advertising();
		if (std::find(seen.begin(), seen.end(), selected) == seen.end())
			throw Error("The controller went away. Hold its pairing buttons and try again.");

		Bytes connect{0x0d};
		append_le(connect, selected.id);
		append_le(connect, uint16_t(4000));
		try {
			command(connect);
		} catch (const Error &error) {
			try {
				command({0x0e, 0});
			} catch (const Error &cleanup) {
				throw Error(std::string(error.what()) + " Ending the connection failed too: " +
				            cleanup.what());
			}
			throw;
		}

		std::string problem;
		try {
			Bytes add{0x0f};
			append_le(add, selected.kind);
			command(add);
			// Register 0x15 restarts the existing app, with no flash data.
			Bytes restart(61, 0);
			restart[0] = 0x13;
			for (int i = 0; i < 8; i++)
				restart[1 + i] = uint8_t(selected.id >> (8 * i));
			restart[9] = 0x15;
			restart[11] = uint8_t(1000 & 0xff);
			restart[12] = uint8_t(1000 >> 8);
			command(restart);
		} catch (const Error &error) {
			problem = error.what();
		}
		// End the temporary connection either way. The report carries only the low byte of the ID.
		try {
			command({0x0e, uint8_t(selected.id)});
		} catch (const Error &cleanup) {
			problem += (problem.empty() ? "" : " ") + std::string("Ending the connection failed: ") + cleanup.what();
		}
		if (!problem.empty())
			throw Error(problem);

		const auto deadline = Clock::now() + std::chrono::seconds(2);
		while (true) {
			const auto after = paired();
			auto contains = [&](const Controller &c) {
				return std::any_of(after.begin(), after.end(), [&](const Controller &o) {
					return o.id == c.id && o.kind == c.kind;
				});
			};
			for (const auto &old : before)
				if (!contains(old))
					throw Error("A controller that was paired before is missing from the headset's list.");
			if (contains(selected))
				return;
			if (Clock::now() >= deadline)
				throw Error("The headset accepted the controller but does not list it.");
			pause(100);
		}
	}
};

//! Back to the previous radio mode, whatever happens in between.
class Discovery
{
	Radio &radio;
	uint8_t previous;
	bool active = true;

public:
	explicit Discovery(Radio &r) : radio(r), previous(r.mode())
	{
		try {
			radio.set_mode(1);
		} catch (...) {
			// It may have changed after all.
			try {
				radio.set_mode(previous);
			} catch (...) {
			}
			throw;
		}
	}
	//! Call this on the normal way out, to see an error.
	void
	finish()
	{
		active = false;
		radio.set_mode(previous);
	}
	~Discovery()
	{
		if (!active)
			return;
		try {
			radio.set_mode(previous);
		} catch (...) {
		}
	}
};

} // namespace rift_s::pairing
