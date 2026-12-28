// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tests that a log doesn't identify devices or people. All values here are made up.
 */
#include "util/u_private.h"

#include "catch_amalgamated.hpp"

#include <cstring>
#include <string>

static std::string
masked(const std::string &text, size_t size = 1024)
{
	std::string buffer(size, '\0');
	std::strncpy(buffer.data(), text.c_str(), size - 1);
	u_private_mask(buffer.data(), size);
	return buffer.c_str();
}

TEST_CASE("Controller ids are replaced by the same name each time")
{
	const std::string left = "a1b2c3d4e5f60718", right = "0f1e2d3c4b5a6978";
	const std::string first = masked("Read config for controller 0x" + left);
	const std::string name = first.substr(first.find('<'));
	CHECK(first == "Read config for controller 0x" + name);
	CHECK(masked("IMU device=" + left + " ok") == "IMU device=" + name + " ok");
	CHECK(masked("device=A1B2C3D4E5F60718") == "device=" + name);
	const std::string other = masked(right);
	CHECK(other != name);
	CHECK(masked(right + " " + left) == other + " " + name);
	CHECK(masked("[152] {WIHO} wireless disabled (controller: " + left + "reg: 40)") ==
	      "[152] {WIHO} wireless disabled (controller: " + name + "reg: 40)");
}

TEST_CASE("Zeros in front of an id can be missing")
{
	const std::string name = masked("00a1b2c3d4e5f607");
	CHECK(name.substr(0, 4) == "<id ");
	CHECK(masked("Tracked device 0x  a1b2c3d4e5f607 type 1") == "Tracked device 0x  " + name + " type 1");
}

TEST_CASE("The headset's radio address and ids that were cut off are left out")
{
	CHECK(masked("{WIHO} Pulsar wireless address: 1a2b3c4d") == "{WIHO} Pulsar wireless address: <id>");
	CHECK(masked("{WIHO} Pulsar device connected a1b2c3d4e[99] {CAM} on") ==
	      "{WIHO} Pulsar device connected <id>[99] {CAM} on");
	CHECK(masked("{PUWL} Device 123456789 already in whitelist") == "{PUWL} Device <id> already in whitelist");
	CHECK(masked("{WIHO} connected 1234567890123456 (type: 13001101, connection id: 0x1)").find("1234567890123456") ==
	      std::string::npos);
}

TEST_CASE("What only looks similar stays")
{
	for (const char *line : {
	         "[1536033] {UUSB} Suspend event",
	         "{MAIN} Application started (2.2.0|a1b2c3d4e5f6)!",
	         "{WTDG} 000000a0 channels pending in the last second",
	         "{USBD} acquired channel mask 0x00000400",
	         "{WIHO} DMM connected (type: 13001101, connection id: 0x2)",
	         "IMU task delayed >2ms 1 times (1651833us total)",
	         "sample at 1234567890123456 ns",
	         "sha 0123456789abcdef0123456789abcdef",
	         "transform=(0.1234,-1.2345,2.3456) inliers=11/12/0/0/1",
	         "",
	     }) {
		CHECK(masked(line) == line);
	}
}

TEST_CASE("Serial numbers and the user's name are left out")
{
	u_private_add("1ABCD23456E7F8", "<headset serial>");
	u_private_add("1ABCD23456E7F8", "<again>");
	u_private_add("abc", "<too short>");
	u_private_add(nullptr, "<nothing>");
	CHECK(masked("waiting for serial 1ABCD23456E7F8.") == "waiting for serial <headset serial>.");
	CHECK(masked("usb#vid_2833#1abcd23456e7f8#{x}") == "usb#vid_2833#<headset serial>#{x}");
	CHECK(masked("abc") == "abc");
	CHECK(masked("map C:\\Users\\Some One\\AppData\\Local/monado/x.bin") ==
	      "map C:\\Users\\<user>\\AppData\\Local/monado/x.bin");
	CHECK(masked("map C:/users/someone/AppData") == "map C:/users/<user>/AppData");
	CHECK(masked("map C:\\Users\\Pat O'Some, Jr\\x.bin") == "map C:\\Users\\<user>\\x.bin");
	CHECK(masked("/home/someone") == "/home/<user>");
}

TEST_CASE("A longer text than before is cut and not written beyond the end")
{
	char text[16] = "/users/a/b/c/de";
	u_private_mask(text, sizeof(text));
	CHECK(std::string(text) == "/users/<user>/b");
	CHECK(masked(std::string(6000, 'x'), 8000).size() == 4095);
}
