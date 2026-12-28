// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Tests for the OpenRift app: versions, what it says about the headset, and replacing the driver's files.
 */
#include "catch_amalgamated.hpp"
#include "app_install.hpp"
#include "app_model.hpp"
#include "app_update.hpp"
#include "rift_s_system.hpp"

#include <cjson/cJSON.h>

#include "os/os_time.h" // windows.h

#include <cstdlib>
#include <fstream>
#include <sstream>

using namespace openrift;
namespace fs = std::filesystem;

namespace {

Version
v(const char *text)
{
	const auto version = Version::parse(text);
	REQUIRE(version);
	return *version;
}

void
write(const fs::path &path, const std::string &text)
{
	fs::create_directories(path.parent_path());
	std::ofstream(path, std::ios::binary) << text;
}

std::string
read(const fs::path &path)
{
	std::ifstream file(path, std::ios::binary);
	return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

struct Folder
{
	fs::path path = fs::temp_directory_path() / ("openrift-test-" + std::to_string(GetCurrentProcessId()));
	Folder()
	{
		fs::remove_all(path);
		fs::create_directories(path);
	}
	~Folder()
	{
		std::error_code error;
		fs::remove_all(path, error);
	}
};

Facts
ready()
{
	Facts f;
	f.read = f.steamvr_found = f.registered = true;
	f.headset = f.main_part = f.usb2_hub = f.usb3 = f.power_known = true;
	return f;
}

} // namespace

TEST_CASE("Versions are semantic")
{
	CHECK(v("1.2.3").text() == "1.2.3");
	CHECK(v("v0.49.0\r\n").text() == "0.49.0");
	CHECK(v("1.0.0-beta.2+build5").text() == "1.0.0-beta.2");
	for (const char *bad : {"", "1", "1.2", "1.2.3.4", "1.2.x", "01.2.3", "1.2.3-", "1..3", "-1.2.3", "1.2.3 4", "1.2.3-a b"}) {
		CAPTURE(bad);
		CHECK_FALSE(Version::parse(bad));
	}
	// The order that semver.org gives as its example, and numbers by value.
	const char *order[] = {"0.9.10",       "0.10.0",     "1.0.0-alpha", "1.0.0-alpha.1", "1.0.0-alpha.beta", "1.0.0-beta",
	                       "1.0.0-beta.2", "1.0.0-beta.11", "1.0.0-rc.1", "1.0.0",       "1.0.1",            "1.1.0",
	                       "2.0.0"};
	for (size_t i = 0; i < std::size(order); i++)
		for (size_t j = 0; j < std::size(order); j++) {
			CAPTURE(order[i], order[j]);
			CHECK((v(order[i]) < v(order[j])) == (i < j));
			CHECK((v(order[i]) == v(order[j])) == (i == j));
		}
}

TEST_CASE("Only news of newer versions is shown")
{
	const std::string text = "0.51.0\n- One thing\n  that goes on.\n- Another\n\n0.50.0\n- Older\n\n0.49.0\n- Known\n";
	std::istringstream a(text), b(text), c(text);
	CHECK(news_since(a, v("0.50.0")) == std::vector<std::string>{"0.51.0", "- One thing that goes on.", "- Another"});
	CHECK(news_since(b, v("0.51.0")).empty());
	CHECK(news_since(c, {}).size() == 7);
}

TEST_CASE("The news of a release leaves out what is for the download page")
{
	const std::string body = "Early version.\r\n\r\n0.52.0\r\n- One thing\r\n  that goes on.\r\n- Another\r\n";
	CHECK(release_news(body, v("0.51.0")) == std::vector<std::string>{"0.52.0", "- One thing that goes on.", "- Another"});
	CHECK(release_news("Just text.\r\n\r\n  More.", v("0.51.0")) == std::vector<std::string>{"Just text.", "More."});
	CHECK(release_news("", {}).empty());
}

TEST_CASE("The most important thing is said first")
{
	CHECK(summarize({}).level == Level::Busy);
	Facts f = ready();
	CHECK(summarize(f).fix == Fix::StartSteamVR);
	CHECK(summarize(f).level == Level::Good);

	f.power_saving = true;
	CHECK(summarize(f).fix == Fix::TurnPowerSavingOff);

	SECTION("a missing USB 3 half counts more, but it may still be starting")
	{
		f.usb3 = false;
		f.half_seconds = 5;
		CHECK(summarize(f).level == Level::Busy);
		f.half_seconds = 31;
		CHECK(summarize(f).level == Level::Attention);
		CHECK(summarize(f).fix == Fix::None);
	}
	SECTION("a part that stays missing gets the tip, a short reconnect does not")
	{
		CHECK_FALSE(f.part_missing());
		for (bool Facts::*part : {&Facts::main_part, &Facts::usb2_hub, &Facts::usb3}) {
			Facts g = f;
			g.*part = false;
			g.half_seconds = 10;
			CHECK_FALSE(g.part_missing());
			CHECK_FALSE(summarize(g).replug);
			CHECK(summarize(g).level == Level::Busy);
			g.half_seconds = 31;
			CHECK(g.part_missing());
			CHECK(summarize(g).replug);
			CHECK(summarize(g).level == Level::Attention);
		}
		f.headset = f.main_part = f.usb2_hub = f.usb3 = false;
		f.half_seconds = 100;
		CHECK_FALSE(summarize(f).replug); // Perhaps it is just not in use.
	}
	SECTION("the driver has to be in use")
	{
		f.headset = false;
		CHECK(summarize(f).fix == Fix::None);
		f.oculus_installed = f.oculus_running = true;
		CHECK(summarize(f).fix == Fix::UseOpenDriver);
		f.steamvr_running = true; // It cannot be switched now.
		CHECK(summarize(f).fix == Fix::None);
		f.oculus_running = false;
		f.registered = false;
		f.steamvr_running = false;
		CHECK(summarize(f).fix == Fix::UseOpenDriver);
	}
	SECTION("while playing")
	{
		f.steamvr_running = true;
		CHECK(summarize(f).level == Level::Neutral);
		f.tracking_fresh = true;
		CHECK(summarize(f).level == Level::Good);
	}
}

TEST_CASE("A battery level is only live while the driver renews it")
{
	CHECK(hand_is_live({80, 60, {}}, true));
	CHECK_FALSE(hand_is_live({80, 60, {}}, false));
	CHECK_FALSE(hand_is_live({80, 200, {}}, true));
	CHECK_FALSE(hand_is_live({-1, 0, {}}, true));
}

TEST_CASE("An update replaces the driver's files and no others")
{
	Folder folder;
	const auto driver = folder.path / "driver", fresh = folder.path / "fresh", backup = folder.path / "old";
	const std::string sum(64, '0');
	write(driver / "files.sha256", sum + "  same.txt\r\n" + sum + "  bin\\a.dll\r\n" + sum + "  bin\\gone.dll\r\n" + sum +
	                                   "  ..\\outside.txt\r\n");
	write(driver / "same.txt", "same");
	write(driver / "bin/a.dll", "old a");
	write(driver / "bin/gone.dll", "old");
	write(driver / "mine.txt", "of the user");
	write(folder.path / "outside.txt", "not ours");
	write(fresh / "files.sha256", sum + "  same.txt\r\n" + sum + "  bin\\a.dll\r\n" + sum + "  bin\\new\\b.dll\r\n");
	write(fresh / "same.txt", "same");
	write(fresh / "bin/a.dll", "new a");
	write(fresh / "bin/new/b.dll", "new b");

	SECTION("all goes well")
	{
		update::replace_files(fresh, driver, backup);
		CHECK(read(driver / "bin/a.dll") == "new a");
		CHECK(read(driver / "bin/new/b.dll") == "new b");
		CHECK(read(driver / "same.txt") == "same");
		CHECK_FALSE(fs::exists(driver / "bin/gone.dll"));
		CHECK(read(driver / "mine.txt") == "of the user");
		CHECK(read(folder.path / "outside.txt") == "not ours");
		CHECK_FALSE(fs::exists(backup));
	}
	SECTION("a file in use brings everything back")
	{
		// The last one that is handled, because it is removed after the others are replaced.
		HANDLE open = CreateFileW((driver / "bin/gone.dll").c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, 0,
		                          nullptr);
		REQUIRE(open != INVALID_HANDLE_VALUE);
		CHECK_THROWS(update::replace_files(fresh, driver, backup));
		CloseHandle(open);
		CHECK(read(driver / "bin/a.dll") == "old a");
		CHECK(read(driver / "bin/gone.dll") == "old");
		CHECK_FALSE(fs::exists(driver / "bin/new/b.dll"));
		CHECK(read(driver / "files.sha256").find("gone.dll") != std::string::npos);
	}
}

TEST_CASE("A damaged or incomplete update is refused")
{
	Folder folder;
	const std::string empty = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855";
	std::string list;
	for (const char *name : {"OpenRift.exe", "driver.vrdrivermanifest", "bin/win64/driver_monado.dll"}) {
		write(folder.path / name, "");
		list += empty + "  " + name + "\n";
	}
	write(folder.path / "files.sha256", list);
	CHECK_NOTHROW(update::verify(folder.path));
	write(folder.path / "OpenRift.exe", "x");
	CHECK_THROWS(update::verify(folder.path));
	fs::remove(folder.path / "OpenRift.exe");
	CHECK_THROWS(update::verify(folder.path));
	write(folder.path / "files.sha256", "");
	CHECK_THROWS(update::verify(folder.path));
}

namespace {

//! A PC of its own: Windows' folders for the user's data, and the user's part of the registry.
struct Home : Folder
{
	std::string local = value("LOCALAPPDATA"), roaming = value("APPDATA");
	HKEY key = nullptr;

	static std::string
	value(const char *name)
	{
		const char *text = std::getenv(name);
		return text ? text : "";
	}
	Home()
	{
		_putenv_s("LOCALAPPDATA", (path / "Local").string().c_str());
		_putenv_s("APPDATA", (path / "Roaming").string().c_str());
		RegCreateKeyExW(HKEY_CURRENT_USER, L"Software\\OpenRiftDriverTest", 0, nullptr, 0, KEY_ALL_ACCESS, nullptr,
		                &key, nullptr);
		REQUIRE(RegOverridePredefKey(HKEY_CURRENT_USER, key) == ERROR_SUCCESS);
	}
	~Home()
	{
		RegOverridePredefKey(HKEY_CURRENT_USER, nullptr);
		RegCloseKey(key);
		RegDeleteTreeW(HKEY_CURRENT_USER, L"Software\\OpenRiftDriverTest");
		_putenv_s("LOCALAPPDATA", local.c_str());
		_putenv_s("APPDATA", roaming.c_str());
	}
	void
	steamvr(const std::string &settings)
	{
		std::string config = (path / "config").generic_string();
		write(path / "Local/openvr/openvrpaths.vrpath", "{\"config\":[\"" + config + "\"],\"external_drivers\":[],\"runtime\":[]}");
		write(path / "config/steamvr.vrsettings", settings);
	}
	std::string
	settings() const
	{
		cJSON *json = cJSON_Parse(read(path / "config/steamvr.vrsettings").c_str());
		char *text = cJSON_PrintUnformatted(json);
		const std::string out = text ? text : "";
		cJSON_free(text);
		cJSON_Delete(json);
		return out;
	}
};

} // namespace

TEST_CASE("Removing the driver gives SteamVR its own settings back")
{
	Home home;
	std::string problem;
	SECTION("what the driver has set goes")
	{
		home.steamvr(R"({"steamvr":{"background":"C:\\x\\resources\\backgrounds\\island.png","backgroundCameraHeight":1.7,)"
		             R"("backgroundDomeRadius":50,"backgroundUseDomeProjection":true,"enableHomeApp":false,"supersampleScale":1.25},)"
		             R"("collisionBounds":{"CollisionBoundsColorGammaA":0,"CollisionBoundsGroundPerimeterOn":false},)"
		             R"("driver_monado":{"theme":"island 5","hiddenBoundary":457,"blocked_by_safe_mode":true}})");
		CHECK(rift_s::system::clean_steamvr_settings(problem));
		CHECK(home.settings() ==
		      R"({"steamvr":{"supersampleScale":1.25},)"
		      R"("collisionBounds":{"CollisionBoundsColorGammaA":200,"CollisionBoundsGroundPerimeterOn":true}})");
	}
	SECTION("what the user has chosen stays")
	{
		const std::string mine = R"({"steamvr":{"background":"C:\\mine\\beach.png","backgroundCameraHeight":2,"enableHomeApp":false},)"
		                         R"("collisionBounds":{"CollisionBoundsColorGammaA":0}})";
		home.steamvr(mine);
		CHECK(rift_s::system::clean_steamvr_settings(problem));
		CHECK(home.settings() == mine);
	}
	SECTION("a file that is not understood is not touched")
	{
		home.steamvr("{ broken");
		CHECK_FALSE(rift_s::system::clean_steamvr_settings(problem));
		CHECK(read(home.path / "config/steamvr.vrsettings") == "{ broken");
	}
}

TEST_CASE("SteamVR's background follows to the copy of the driver that is used")
{
	namespace sys = rift_s::system;
	Home home;
	const auto old = home.path / "old", fresh = home.path / "new";
	for (const auto &folder : {old, fresh}) {
		write(folder / "bin/win64/driver_monado.dll", "x");
		write(folder / "resources/backgrounds/island.png", "x");
	}
	auto background = [&](const fs::path &picture) {
		return "{\"steamvr\":{\"background\":\"" + picture.generic_string() + "\",\"supersampleScale\":1.25}}";
	};
	auto now = [&] {
		cJSON *json = cJSON_Parse(home.settings().c_str());
		const std::string out =
		    cJSON_GetObjectItem(cJSON_GetObjectItem(json, "steamvr"), "background")->valuestring;
		cJSON_Delete(json);
		return fs::path(out);
	};
	std::string problem;
	SECTION("our own picture")
	{
		home.steamvr(background(old / "resources/backgrounds/island.png"));
		CHECK(sys::follow_background(fresh, problem));
		CHECK(now() == fresh / "resources/backgrounds/island.png");
	}
	SECTION("also when the old folder is gone already")
	{
		home.steamvr(background(old / "resources/backgrounds/island.png"));
		fs::remove_all(old);
		CHECK(sys::follow_background(fresh, problem));
		CHECK(now() == fresh / "resources/backgrounds/island.png");
	}
	SECTION("not the user's own, whatever it is called")
	{
		for (const char *name : {"pictures/beach.png", "pictures/backgrounds/island.png"}) {
			home.steamvr(background(home.path / name));
			const auto before = home.settings();
			CHECK(sys::follow_background(fresh, problem));
			CHECK(home.settings() == before);
		}
	}
	SECTION("not to a picture that the new copy lacks")
	{
		home.steamvr(background(old / "resources/backgrounds/horizon.png"));
		CHECK(sys::follow_background(fresh, problem));
		CHECK(now() == old / "resources/backgrounds/horizon.png");
	}
}

TEST_CASE("Windows' list of apps knows the installed OpenRift")
{
	Home home;
	const auto folder = install::target_folder();
	CHECK(folder == home.path / "Local/Programs/OpenRift");
	CHECK(install::installed_folder().empty());
	CHECK_FALSE(install::is_installed(folder));
	write(folder / "version.txt", "0.51.0\n");
	install::write_entry(folder);
	CHECK(install::is_installed(folder));
	CHECK_FALSE(install::is_installed(home.path));
	CHECK_THROWS(install::uninstall(home.path, {}));
	wchar_t version[32] = {};
	DWORD size = sizeof(version);
	RegGetValueW(HKEY_CURRENT_USER, L"Software\\Microsoft\\Windows\\CurrentVersion\\Uninstall\\OpenRift", L"DisplayVersion",
	             RRF_RT_REG_SZ, nullptr, version, &size);
	CHECK(std::wstring(version) == L"0.51.0");
}

TEST_CASE("Uninstalling removes the installed files and no others")
{
	Home home;
	const auto folder = install::target_folder();
	const std::string sum(64, '0');
	write(folder / "files.sha256", sum + "  OpenRift.exe\r\n" + sum + "  bin\\win64\\a.dll\r\n" + sum + "  ..\\outside.txt\r\n");
	write(folder / "OpenRift.exe", "x");
	write(folder / "bin/win64/a.dll", "x");
	write(folder.parent_path() / "outside.txt", "not ours");
	write(home.path / "Local/monado/recordings/1/a.bin", "of the user");
	write(home.path / "Local/monado/update/old", "x");
	home.steamvr("{}");
	install::write_entry(folder);

	SECTION("nothing is left")
	{
		CHECK(install::uninstall(folder, {}).empty());
		CHECK_FALSE(fs::exists(folder));
		CHECK(install::installed_folder().empty());
		CHECK(fs::exists(home.path / "Local/monado/recordings/1/a.bin"));
		CHECK_FALSE(fs::exists(home.path / "Local/monado/update"));
	}
	SECTION("the user's own file stays")
	{
		write(folder / "bin/mine.txt", "of the user");
		CHECK(install::uninstall(folder, {}).empty());
		CHECK(read(folder / "bin/mine.txt") == "of the user");
		CHECK_FALSE(fs::exists(folder / "bin/win64"));
	}
	SECTION("the data too, if wanted")
	{
		install::Remove what;
		what.data = true;
		CHECK(install::uninstall(folder, what).empty());
		CHECK_FALSE(fs::exists(home.path / "Local/monado"));
	}
	CHECK(read(folder.parent_path() / "outside.txt") == "not ours");
}

// Needs a web server with a release, so it only runs by name. OPENRIFT_TEST_RELEASE is the address of its description.
TEST_CASE("A release is found, downloaded and checked", "[.release]")
{
	const char *address = std::getenv("OPENRIFT_TEST_RELEASE");
	REQUIRE(address);
	const std::string url = address;
	const auto source = update::releases_from(std::wstring(url.begin(), url.end()));
	const auto offer = source->latest();
	CHECK(offer.version == v("0.50.0"));
	CHECK(offer.news.size() == 2);
	const auto folder = update::prepare(*source, offer);
	CHECK(update::version_of(folder) == offer.version);
	auto damaged = offer;
	damaged.sha256 = std::string(64, '0');
	CHECK_THROWS(update::prepare(*source, damaged));
	CHECK_THROWS(update::releases_from(std::wstring(url.begin(), url.end()) + L"-missing")->latest());
}
