// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The moving island as a program for SteamVR.
 *
 * To SteamVR this is a game like any other, so SteamVR closes it when another one starts, and nothing of it is left
 * while that runs. monado-surroundings starts it again afterwards and watches over it.
 *
 * Runs as a child of monado-surroundings: OpenRift-Island <parent> <alive> <stop>, inherited handles. It sets alive
 * after each picture. Ends with 0 when it was told to stop, 3 when SteamVR asked for it and otherwise 1.
 */
#include "island_follow.hpp"
#include "island_hand.hpp"
#include "island_scene.hpp"
#include "island_sound.hpp"
#include "island_timing.hpp"
#include "island_walk.hpp"

#include "openvr.h"
#include "os/os_file.h"
#include "util/u_private.h"
#include "../../drivers/rift_s/rift_s_room_share.h"
#include "../../state_trackers/steamvr_drv/ovrd_early_start.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_island_sound.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_menu_share.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_trigger_share.hpp"
#include "../../state_trackers/steamvr_drv/ovrd_world_status.hpp"

#include <dxgi.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

using namespace island;
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

constexpr int kStopped = 0, kFailed = 1, kSteamVRAsked = 3;
constexpr float kNear = 0.08f, kFar = 220;

/*!
 * Writes the log on a thread of its own, because a file can take longer than a picture may.
 */
class Log
{
	std::mutex mutex, writing;
	std::condition_variable news;
	std::string waiting;

public:
	void
	add(const char *text)
	{
		{
			const std::lock_guard lock(mutex);
			waiting += text;
		}
		news.notify_one();
	}
	//! Writes what waits, on the calling thread.
	void
	write()
	{
		const std::lock_guard order(writing);
		std::string now;
		{
			const std::lock_guard lock(mutex);
			now.swap(waiting);
		}
		// Logs get posted publicly. Not in add(), which the pictures wait for.
		for (size_t at = 0; at < now.size();) {
			const size_t end = std::min(now.find('\n', at), now.size() - 1) + 1;
			char line[1100];
			snprintf(line, sizeof(line), "%s", now.substr(at, end - at).c_str());
			u_private_mask(line, sizeof(line));
			fputs(line, stderr);
			at = end;
		}
	}
	void
	start()
	{
		std::thread([this] {
			while (true) {
				{
					std::unique_lock lock(mutex);
					news.wait(lock, [this] { return !waiting.empty(); });
				}
				write();
			}
		}).detach();
	}
};

Log &
the_log()
{
	static Log *const log = new Log; // Never destroyed, because its thread runs until the end.
	return *log;
}

void
say(const char *format, ...)
{
	SYSTEMTIME t;
	GetLocalTime(&t);
	char text[1024];
	const int n = snprintf(text, sizeof(text), "%02d:%02d:%02d.%03d ", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds);
	va_list arguments;
	va_start(arguments, format);
	vsnprintf(text + n, sizeof(text) - size_t(n), format, arguments);
	va_end(arguments);
	the_log().add(text);
}

void
open_log()
{
	char root[512], path[640];
	if (!os_file_config_home(root, sizeof(root)))
		return;
	snprintf(path, sizeof(path), "%s/monado", root);
	os_file_make_dir(path);
	snprintf(path, sizeof(path), "%s/monado/rift-s-island-moving.log", root);
	// Runs often, and an earlier run may be the one that failed.
	std::error_code ignored;
	const auto size = fs::file_size(path, ignored);
	if (freopen(path, !ignored && size < 64 * 1024 ? "a" : "w", stderr))
		setvbuf(stderr, nullptr, _IONBF, 0);
	the_log().start();
}

Pose
from_steamvr(const vr::HmdMatrix34_t &m)
{
	Pose r;
	memcpy(r.m, m.m, sizeof(r.m));
	return r;
}

/*
 * SteamVR draws no controllers over a game, so this does.
 */
class Controllers
{
	struct Entry
	{
		std::unique_ptr<Model> model;
		vr::RenderModel_t *loading = nullptr;
		bool failed = false;
	};
	vr::IVRSystem &system;
	vr::IVRRenderModels *models;
	std::map<std::string, Entry> known;
	std::string names[vr::k_unMaxTrackedDeviceCount];
	Clock::time_point next{};
	bool hidden = false;

	void
	load(Scene &scene, const std::string &name, Entry &entry)
	{
		if (entry.model || entry.failed)
			return;
		if (!entry.loading) {
			const auto error = models->LoadRenderModel_Async(name.c_str(), &entry.loading);
			if (error == vr::VRRenderModelError_Loading)
				return;
			entry.failed = error != vr::VRRenderModelError_None || !entry.loading;
			if (entry.failed) {
				say("no model of a controller, error %d\n", int(error));
				return;
			}
		}
		vr::RenderModel_TextureMap_t *texture = nullptr;
		const auto error = models->LoadTexture_Async(entry.loading->diffuseTextureId, &texture);
		if (error == vr::VRRenderModelError_Loading)
			return;
		const auto &m = *entry.loading;
		D3D11_TEXTURE2D_DESC about = {1, 1, 1, 1, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, {1, 0}, D3D11_USAGE_IMMUTABLE, D3D11_BIND_SHADER_RESOURCE, 0, 0};
		const uint32_t grey = 0xff505050;
		D3D11_SUBRESOURCE_DATA pixels = {&grey, 4, 0};
		// The other formats are rare, and a grey controller will do then.
		if (error == vr::VRRenderModelError_None && texture && texture->format == vr::VRRenderModelTextureFormat_RGBA8_SRGB) {
			about.Width = texture->unWidth, about.Height = texture->unHeight;
			pixels = {texture->rubTextureMapData, texture->unWidth * 4u, 0};
		}
		static_assert(sizeof(vr::RenderModel_Vertex_t) == sizeof(Model::Corner));
		try {
			entry.model = scene.make_model(reinterpret_cast<const Model::Corner *>(m.rVertexData), m.unVertexCount, m.rIndexData,
			                               m.unTriangleCount * 3, about, pixels);
		} catch (const std::exception &problem) {
			say("a controller's model: %s\n", problem.what());
			entry.failed = true;
		}
		if (texture)
			models->FreeTexture(texture);
		models->FreeRenderModel(entry.loading);
		entry.loading = nullptr;
	}

public:
	Controllers(vr::IVRSystem &s, vr::IVRRenderModels *m) : system(s), models(m) {}

	void
	hide(bool on)
	{
		hidden = on;
	}
	bool
	is_hidden() const
	{
		return hidden;
	}
	void
	update(Scene &scene, Clock::time_point now)
	{
		if (!models || now < next)
			return;
		next = now + std::chrono::milliseconds(500);
		for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
			names[i].clear();
			if (system.GetTrackedDeviceClass(i) != vr::TrackedDeviceClass_Controller)
				continue;
			char name[vr::k_unMaxPropertyStringSize] = "";
			system.GetStringTrackedDeviceProperty(i, vr::Prop_RenderModelName_String, name, sizeof(name));
			names[i] = name;
			if (name[0])
				load(scene, names[i], known[names[i]]);
		}
	}
	void
	draw(ID3D11DeviceContext *context, Scene &scene, const vr::TrackedDevicePose_t *poses, const Pose &from_room, const uint32_t (&hands)[2])
	{
		if (hidden)
			return;
		for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
			if (i == hands[0] || i == hands[1])
				continue; // The user sees a hand there.
			if (names[i].empty() || !poses[i].bPoseIsValid || !poses[i].bDeviceIsConnected)
				continue;
			if (const auto found = known.find(names[i]); found != known.end() && found->second.model)
				scene.draw_model(context, *found->second.model, from_room * from_steamvr(poses[i].mDeviceToAbsoluteTracking));
		}
	}
};

/*!
 * The user's hands and sticks. SteamVR gives a program buttons only with a binding for its controllers, so the driver
 * leaves the sticks in shared memory. A menu that is open has them for itself.
 */
class Hands
{
	vr::IVRSystem &system;
	vr::IVRRenderModels *models;
	RiftSTriggerShare sticks{true, kRiftSSticks}, sides{true, kRiftSSticksSide}, triggers{true, kRiftSTriggers}, grips{true, kRiftSGrips},
	    touches{true, kRiftSTouches};
	RiftSMenuShare menu;
	uint32_t device[2] = {vr::k_unTrackedDeviceIndexInvalid, vr::k_unTrackedDeviceIndexInvalid};
	std::map<std::string, Pose> tips;
	Pose tip_of[2];
	Clock::time_point next{}, next_pulse[2] = {};
	int ignored = 0;
	bool pushed[2] = {};

	//! Where a controller points, relative to it.
	Pose
	tip(uint32_t index)
	{
		char name[vr::k_unMaxPropertyStringSize] = "";
		system.GetStringTrackedDeviceProperty(index, vr::Prop_RenderModelName_String, name, sizeof(name));
		if (const auto found = tips.find(name); found != tips.end())
			return found->second;
		// Of the Rift S controllers, in case SteamVR does not tell.
		Pose result = moved({0, -0.025f, 0.035f}) * turned_x(-39.4f * kPi / 180);
		vr::VRControllerState_t state = {};
		vr::RenderModel_ControllerMode_State_t mode = {};
		vr::RenderModel_ComponentState_t component = {};
		if (models && models->GetComponentState(name, vr::k_pch_Controller_Component_Tip, &state, &mode, &component))
			result = from_steamvr(component.mTrackingToComponentLocal);
		return tips[name] = result;
	}

public:
	Hands(vr::IVRSystem &s, vr::IVRRenderModels *m) : system(s), models(m) {}
	//! @p models gets where the controllers themselves are.
	Input
	read(const vr::TrackedDevicePose_t *poses, Clock::time_point now, std::optional<Pose> (&models_at)[2])
	{
		if (now >= next) {
			next = now + std::chrono::milliseconds(500);
			for (int i = 0; i < 2; i++) {
				device[i] = system.GetTrackedDeviceIndexForControllerRole(i == 0 ? vr::TrackedControllerRole_LeftHand
				                                                                 : vr::TrackedControllerRole_RightHand);
				if (device[i] < vr::k_unMaxTrackedDeviceCount)
					tip_of[i] = tip(device[i]);
			}
		}
		auto seen = [&](uint32_t i) { return i < vr::k_unMaxTrackedDeviceCount && poses[i].bPoseIsValid && poses[i].bDeviceIsConnected; };
		Input in;
		if (seen(vr::k_unTrackedDeviceIndex_Hmd))
			in.head = from_steamvr(poses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking);
		in.allowed = system.IsInputAvailable() && !menu.open();
		for (int i = 0; i < 2; i++) {
			models_at[i].reset();
			if (seen(device[i])) {
				const Pose pose = from_steamvr(poses[device[i]].mDeviceToAbsoluteTracking);
				models_at[i] = pose;
				in.hands[i] = pose * tip_of[i];
			}
			in.forward[i] = sticks.read(i);
			in.side[i] = sides.read(i);
			const bool push = in.forward[i] > 0.7f || std::fabs(in.side[i]) > 0.7f;
			if (push && !pushed[i] && (!in.allowed || !in.hands[i] || !in.head) && ignored++ < 6)
				say("a stick is pushed, but %s\n", menu.open()                ? "the menu is open"
				                                  : !system.IsInputAvailable() ? "SteamVR has the buttons"
				                                  : !in.head                   ? "the headset has no place"
				                                                               : "that controller has no place");
			pushed[i] = push;
		}
		return in;
	}
	Grasp
	grasp(int hand) const
	{
		const int touched = int(touches.read(hand));
		return {triggers.read(hand), grips.read(hand), (touched & kRiftSTouchesTrigger) != 0, (touched & kRiftSTouchesThumb) != 0};
	}
	//! SteamVR's number of a controller.
	uint32_t
	device_of(int hand) const
	{
		return device[hand];
	}
	//! A little tap, not more often than ten times a second. The faster the hand, the stronger.
	void
	feel(int hand, float speed, Clock::time_point now)
	{
		if (speed < 0.05f || device[hand] >= vr::k_unMaxTrackedDeviceCount || now < next_pulse[hand])
			return;
		next_pulse[hand] = now + std::chrono::milliseconds(100);
		system.TriggerHapticPulse(device[hand], 0, (unsigned short)(500 + 1500 * std::fmin(1.f, speed)));
	}
};

/*!
 * Moves the island along when the driver recognises the room. Changes the poses of the controllers for the picture in
 * which they and the head are not in the same frame yet.
 */
class Room
{
	vr::IVRSystem &system;
	rift_s_room_share *share = rift_s_room_share_open();
	rift_s_room_moves known = {};
	bool begun = false;
	Follow follow;

	static Pose
	pose_of(const rift_s_room_moves &moves)
	{
		return moved({moves.x, moves.y, moves.z}) * turned_y(2 * std::atan2(moves.turn_y, moves.turn_w));
	}
	//! In the room's own coordinates, which SteamVR derives from the driver's.
	std::optional<Pose>
	announced()
	{
		rift_s_room_moves now = {};
		if (!share || !rift_s_room_share_read(share, &now) || (begun && now.count == known.count))
			return {};
		if (now.count == 0)
			now.turn_w = 1;
		const Pose step = pose_of(now) * inverse(pose_of(known));
		const bool first = !begun;
		known = now, begun = true;
		if (first)
			return {};
		const Pose room = from_steamvr(system.GetRawZeroPoseToStandingAbsoluteTrackingPose());
		return room * step * inverse(room);
	}

public:
	explicit Room(vr::IVRSystem &s) : system(s) {}
	std::optional<Pose>
	update(vr::TrackedDevicePose_t *poses, const Hands &hands, double seconds)
	{
		const uint32_t index[Follow::kDevices] = {vr::k_unTrackedDeviceIndex_Hmd, hands.device_of(0), hands.device_of(1)};
		std::optional<Pose> places[Follow::kDevices];
		for (int i = 0; i < Follow::kDevices; i++)
			if (index[i] < vr::k_unMaxTrackedDeviceCount && poses[index[i]].bPoseIsValid)
				places[i] = from_steamvr(poses[index[i]].mDeviceToAbsoluteTracking);
		const auto jump = follow.update(announced(), places, seconds);
		for (int i = 0; i < Follow::kDevices; i++)
			if (places[i])
				memcpy(poses[index[i]].mDeviceToAbsoluteTracking.m, places[i]->m, sizeof(places[i]->m));
		return jump;
	}
};

/*!
 * What the island looks up in files and asks SteamVR now and then, on a thread of its own. The tracker replaces its
 * file twice a second, and then the virus scanner reads it before anybody else may.
 */
class Outside
{
public:
	struct News
	{
		bool early = true, covered = true, unseen = false;
		float volume = 0;
	};

private:
	vr::IVRSystem &system;
	mutable std::mutex mutex;
	News last;
	HANDLE leave = CreateEventW(nullptr, TRUE, FALSE, nullptr);
	std::thread thread;

	void
	run()
	{
		RiftSHeldView held_view;
		News now;
		do {
			now.early = rift_s_starts_early();
			const World world = world_status();
			now.covered = held_view.update(world, now.early); // As the cover sees it.
			now.unseen = world.room_unseen;
			const bool worn = system.GetTrackedDeviceActivityLevel(vr::k_unTrackedDeviceIndex_Hmd) == vr::k_EDeviceActivityLevel_UserInteraction;
			now.volume = worn ? float(rift_s_island_volume()) / 100 : 0;
			const std::lock_guard lock(mutex);
			last = now;
		} while (WaitForSingleObject(leave, now.covered ? 50 : 1000) == WAIT_TIMEOUT);
	}

public:
	explicit Outside(vr::IVRSystem &s) : system(s)
	{
		last.early = rift_s_starts_early();
		thread = std::thread([this] { run(); });
	}
	~Outside()
	{
		SetEvent(leave);
		thread.join();
		CloseHandle(leave);
	}
	News
	news() const
	{
		const std::lock_guard lock(mutex);
		return last;
	}
};

/*!
 * Tells how fast an NVIDIA graphics card runs just then, which it lowers while it has little to do. Asked only after a
 * slow picture and on a thread of its own, because asking takes time itself.
 */
class CardSpeed
{
	HANDLE asked = CreateEventW(nullptr, FALSE, FALSE, nullptr);

	static void
	run(HANDLE asked)
	{
		const HMODULE library = LoadLibraryExW(L"nvml.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
		if (!library)
			return;
		const auto init = reinterpret_cast<int (*)()>(GetProcAddress(library, "nvmlInit_v2"));
		const auto by_index = reinterpret_cast<int (*)(unsigned, void **)>(GetProcAddress(library, "nvmlDeviceGetHandleByIndex_v2"));
		const auto clock = reinterpret_cast<int (*)(void *, int, unsigned *)>(GetProcAddress(library, "nvmlDeviceGetClockInfo"));
		const auto most = reinterpret_cast<int (*)(void *, int, unsigned *)>(GetProcAddress(library, "nvmlDeviceGetMaxClockInfo"));
		const auto state = reinterpret_cast<int (*)(void *, int *)>(GetProcAddress(library, "nvmlDeviceGetPerformanceState"));
		void *card = nullptr;
		if (!init || !by_index || !clock || !most || !state || init() != 0 || by_index(0, &card) != 0)
			return;
		while (WaitForSingleObject(asked, INFINITE) == WAIT_OBJECT_0) {
			unsigned now = 0, top = 0;
			int level = -1;
			if (clock(card, 0, &now) == 0 && most(card, 0, &top) == 0 && state(card, &level) == 0)
				say("the graphics card ran at %u of %u MHz then, state P%d\n", now, top, level);
		}
	}

public:
	CardSpeed()
	{
		std::thread(run, asked).detach();
	}
	void
	ask()
	{
		SetEvent(asked);
	}
};

//! Measures the island's work on the graphics card, without ever waiting for it.
class CardTimer
{
	struct Entry
	{
		ComPtr<ID3D11Query> disjoint, start, end;
		uint64_t picture = 0;
		bool busy = false;
	};
	std::array<Entry, 8> entries;
	size_t next = 0;
	bool open = false;

public:
	explicit CardTimer(ID3D11Device *device)
	{
		const D3D11_QUERY_DESC disjoint = {D3D11_QUERY_TIMESTAMP_DISJOINT, 0}, stamp = {D3D11_QUERY_TIMESTAMP, 0};
		for (Entry &e : entries) {
			check(device->CreateQuery(&disjoint, &e.disjoint), "a query");
			check(device->CreateQuery(&stamp, &e.start), "a query");
			check(device->CreateQuery(&stamp, &e.end), "a query");
		}
	}
	void
	begin(ID3D11DeviceContext *context)
	{
		open = !entries[next].busy; // Otherwise the card is far behind, and this picture is not measured.
		if (!open)
			return;
		context->Begin(entries[next].disjoint.Get());
		context->End(entries[next].start.Get());
	}
	void
	end(ID3D11DeviceContext *context)
	{
		if (!open)
			return;
		context->End(entries[next].end.Get());
		context->End(entries[next].disjoint.Get());
	}
	//! After end(), with the number that the picture has got.
	void
	name(uint64_t picture)
	{
		if (!open)
			return;
		entries[next].picture = picture;
		entries[next].busy = true;
		next = (next + 1) % entries.size();
		open = false;
	}
	void
	collect(ID3D11DeviceContext *context, Pictures &pictures)
	{
		for (Entry &e : entries) {
			D3D11_QUERY_DATA_TIMESTAMP_DISJOINT clock = {};
			UINT64 a = 0, b = 0;
			if (!e.busy || context->GetData(e.disjoint.Get(), &clock, sizeof(clock), D3D11_ASYNC_GETDATA_DONOTFLUSH) != S_OK)
				continue;
			// Intel's driver has the other two a little later, and only when it may flush.
			if (context->GetData(e.start.Get(), &a, sizeof(a), 0) != S_OK || context->GetData(e.end.Get(), &b, sizeof(b), 0) != S_OK)
				continue;
			e.busy = false;
			if (clock.Disjoint)
				continue;
			if (Picture *picture = pictures.find(e.picture))
				picture->graphics = float(double(b - a) * 1000 / double(clock.Frequency));
		}
	}
};

//! Asks SteamVR what became of the last pictures.
class Verdicts
{
	vr::IVRCompositor &compositor;
	struct Known
	{
		uint32_t frame = 0;
		uint64_t picture = 0;
		bool open = false;
	};
	std::array<Known, 16> known;

public:
	explicit Verdicts(vr::IVRCompositor &c) : compositor(c) {}
	//! To be called when @p picture was just handed over.
	void
	collect(uint64_t picture, Pictures &pictures)
	{
		vr::Compositor_FrameTiming times[6] = {};
		times[0].m_nSize = sizeof(times[0]);
		const uint32_t count = std::min(compositor.GetFrameTimings(times, 6), 6u);
		uint32_t newest = 0;
		for (uint32_t i = 0; i < count; i++)
			newest = std::max(newest, times[i].m_nFrameIndex);
		if (!newest)
			return;
		known[newest % known.size()] = {newest, picture, true};
		for (uint32_t i = 0; i < count; i++) {
			const auto &t = times[i];
			Known &k = known[t.m_nFrameIndex % known.size()];
			// The last ones may still be shown again.
			if (newest - t.m_nFrameIndex < 3 || !k.open || k.frame != t.m_nFrameIndex)
				continue;
			k.open = false;
			if (Picture *p = pictures.find(k.picture)) {
				p->known = true;
				p->shown = {t.m_nNumFramePresents,
				            t.m_nNumDroppedFrames,
				            (t.m_nReprojectionFlags & vr::VRCompositor_ReprojectionReason_Cpu) != 0,
				            (t.m_nReprojectionFlags & vr::VRCompositor_ReprojectionReason_Gpu) != 0,
				            t.m_flCompositorRenderGpuMs,
				            t.m_flTotalRenderGpuMs,
				            t.m_flNewFrameReadyMs};
			}
		}
	}
};

/*!
 * Without a window Windows takes this for a program in the background, which comes last when the processor is busy, as
 * it is when tracking follows a head that turns. A picture takes about a millisecond, so nobody else misses it.
 */
void
come_first()
{
	SetPriorityClass(GetCurrentProcess(), ABOVE_NORMAL_PRIORITY_CLASS);
	SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
	PROCESS_POWER_THROTTLING_STATE full = {PROCESS_POWER_THROTTLING_CURRENT_VERSION, PROCESS_POWER_THROTTLING_EXECUTION_SPEED, 0};
	SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &full, sizeof(full));
}

//! On the graphics card that the headset is on.
void
make_device(vr::IVRSystem &system, ComPtr<ID3D11Device> &device, ComPtr<ID3D11DeviceContext> &context)
{
	int32_t index = -1;
	system.GetDXGIOutputInfo(&index);
	ComPtr<IDXGIFactory1> factory;
	ComPtr<IDXGIAdapter> adapter;
	check(CreateDXGIFactory1(IID_PPV_ARGS(&factory)), "DXGI");
	if (index >= 0)
		factory->EnumAdapters(UINT(index), &adapter);
	check(D3D11CreateDevice(adapter.Get(), adapter ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0,
	                        D3D11_SDK_VERSION, &device, nullptr, &context),
	      "Direct3D");
}

using Get = void *(*)(const char *, vr::EVRInitError *);

template <typename T>
T *
openvr_interface(Get get, const char *version)
{
	vr::EVRInitError error = vr::VRInitError_None;
	return static_cast<T *>(get(version, &error));
}

/*!
 * Connecting as a game makes SteamVR close the one that runs. Some time has passed since monado-surroundings looked,
 * so this looks again from a connection that disturbs nobody.
 */
bool
place_is_free(uint32_t (*init)(vr::EVRInitError *, vr::EVRApplicationType, const char *), Get get, void (*shutdown)())
{
	vr::EVRInitError error = vr::VRInitError_None;
	init(&error, vr::VRApplication_Background, nullptr);
	if (error != vr::VRInitError_None) {
		say("SteamVR refused to tell what runs, error %d\n", int(error));
		return false;
	}
	auto *applications = openvr_interface<vr::IVRApplications>(get, vr::IVRApplications_Version);
	const bool is_free = applications && applications->GetSceneApplicationState() == vr::EVRSceneApplicationState_None &&
	                     applications->GetCurrentSceneProcessId() == 0;
	shutdown();
	return is_free;
}

int
run(Get get, const fs::path &folder, HANDLE alive, HANDLE stop)
{
	auto *system = openvr_interface<vr::IVRSystem>(get, vr::IVRSystem_Version);
	auto *compositor = openvr_interface<vr::IVRCompositor>(get, vr::IVRCompositor_Version);
	if (!system || !compositor)
		throw std::runtime_error("SteamVR lacks an interface");
	ComPtr<ID3D11Device> device;
	ComPtr<ID3D11DeviceContext> context;
	make_device(*system, device, context);
	Scene scene(device.Get(), folder);
	uint32_t width = 0, height = 0;
	system->GetRecommendedRenderTargetSize(&width, &height);
	if (width == 0 || height == 0 || width > 8192 || height > 8192)
		throw std::runtime_error("SteamVR gives no picture size");
	Target targets[2] = {{device.Get(), width, height}, {device.Get(), width, height}};
	auto *models = openvr_interface<vr::IVRRenderModels>(get, vr::IVRRenderModels_Version);
	Controllers controllers(*system, models);
	Hands hands(*system, models);
	Walk walk(scene.surroundings());
	Room room(*system);
	Outside outside(*system);
	RiftSTriggerShare follows(true, kRiftSFollows);
	bool placed = false;
	int jumps = 0;
	Turtle turtle;
	Animals animals;
	std::vector<Heard> heard;
	Speaker speaker(scene.surroundings(), [](const char *text) { say("%s", text); });
	Entrance entrance;
	bool covered = true;
	double before = 0;
	int aims = 0, turns = 0, picked_up = 0;
	Hand gloves[2];
	float turned = 0;
	bool aimed = false, petted = false;
	compositor->SetTrackingSpace(vr::TrackingUniverseStanding);
	vr::ETrackedPropertyError unknown = vr::TrackedProp_Success;
	float rate = system->GetFloatTrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd, vr::Prop_DisplayFrequency_Float, &unknown);
	if (!(rate > 20 && rate < 500))
		rate = 80;
	Pictures measured(1000 / rate);
	CardTimer card_timer(device.Get());
	CardSpeed card_speed;
	Verdicts verdicts(*compositor);
	come_first();
	say("ready, %u x %u per eye, %.0f pictures a second\n", width, height, rate);

	const auto start = Clock::now();
	auto shown = start;
	Pose head = moved({0, 1.7f, 0});
	unsigned long long pictures = 0;
	int logged = 0;
	auto finished = [&](int code) {
		follows.write(0, 0);
		vr::Compositor_CumulativeStats stats = {};
		compositor->GetCumulativeStats(&stats, sizeof(stats));
		say("%llu pictures, SteamVR counts %u shown and %u dropped\n", pictures, stats.m_nNumFramePresents, stats.m_nNumDroppedFrames);
		say("in all: %s\n", measured.whole.describe().c_str());
		return code;
	};
	auto lap = Clock::now();
	while (WaitForSingleObject(stop, 0) == WAIT_TIMEOUT) {
		Picture picture;
		auto done = [&](Step step) {
			const auto then = lap;
			lap = Clock::now();
			picture.steps[size_t(step)] += std::chrono::duration<float, std::milli>(lap - then).count();
		};
		vr::VREvent_t event = {};
		while (system->PollNextEvent(&event, sizeof(event))) {
			switch (event.eventType) {
			case vr::VREvent_Quit: // A game starts, or SteamVR closes. Both wait for this.
				std::thread([] {
					Sleep(1000);
					TerminateProcess(GetCurrentProcess(), kSteamVRAsked);
				}).detach();
				follows.write(0, 0); // The game does not follow, so the driver must not wait for it.
				system->AcknowledgeQuit_Exiting();
				say("SteamVR asked to leave\n");
				return finished(kSteamVRAsked);
			case vr::VREvent_HideRenderModels: controllers.hide(true); break;
			case vr::VREvent_ShowRenderModels: controllers.hide(false); break;
			default: break;
			}
		}
		vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount] = {};
		done(Step::Read);
		auto error = compositor->WaitGetPoses(poses, vr::k_unMaxTrackedDeviceCount, nullptr, 0);
		done(Step::Wait);
		const auto now = lap;
		if (error == vr::VRCompositorError_None) {
			const Outside::News news = outside.news();
			covered = news.covered;
			follows.write(0, news.early ? 1.f : 0.f);
			const double passed = std::chrono::duration<double>(now - start).count() - before;
			if (const auto jump = room.update(poses, hands, passed)) {
				for (Hand &hand : gloves)
					hand.follow(*jump);
				// Behind the cover nothing is seen, so the island stays as the room has it.
				if (!covered)
					walk.follow(*jump);
				turned = walk.turned();
				if (jumps++ < 6)
					say("the room moved by %.2f m and %.0f degrees%s\n",
					    std::sqrt(dot(jump->place(), jump->place())),
					    std::atan2(jump->m[0][2], jump->m[0][0]) * 180 / kPi,
					    covered ? "" : ", and the island with it");
			}
			const Pose head_before = head;
			if (poses[vr::k_unTrackedDeviceIndex_Hmd].bPoseIsValid)
				head = from_steamvr(poses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking);
			else
				picture.old_head = true;
			controllers.update(scene, now);
			if (!covered && !placed && poses[vr::k_unTrackedDeviceIndex_Hmd].bPoseIsValid) {
				placed = true;
				if (news.unseen) {
					walk.begin(head);
					turned = walk.turned();
					say("starts before the room is recognised\n");
				}
			}
			const double time = std::chrono::duration<double>(now - start).count();
			// The cosine of the angle between where it looked and looks.
			const float same = head.m[0][2] * head_before.m[0][2] + head.m[1][2] * head_before.m[1][2] + head.m[2][2] * head_before.m[2][2];
			picture.turning = std::acos(std::clamp(same, -1.f, 1.f)) * 180 / kPi / std::fmax(0.001f, float(time - before));
			const Surroundings &around = scene.surroundings();
			std::optional<Pose> models_at[2];
			const Input input = hands.read(poses, now, models_at);
			uint32_t held[2] = {vr::k_unTrackedDeviceIndexInvalid, vr::k_unTrackedDeviceIndexInvalid};
			for (int i = 0; i < 2; i++) {
				const bool was_held = gloves[i].is_held();
				gloves[i].update(models_at[i], hands.grasp(i), time, time - before);
				if (gloves[i].is_held())
					held[i] = hands.device_of(i);
				if (gloves[i].is_held() != was_held && picked_up++ < 12)
					say("the %s controller was %s\n", i == 0 ? "left" : "right", was_held ? "put down" : "picked up");
			}
			done(Step::Read);
			heard.clear();
			if (walk.update(input, float(time - before), around, turtle.state(around).place)) {
				const Vec at = walk.pose().place();
				say("the user went to another place, the room's middle is at %.1f %.1f %.1f\n", at.x, at.y, at.z);
				heard.push_back({Noise::Jump, (walk.pose() * head).place()});
			}
			const Pose from_room = walk.pose();
			Visitor visitor;
			if (input.head)
				visitor.head = (from_room * *input.head).place();
			for (int i = 0; i < 2; i++)
				if (models_at[i]) {
					const Pose model = from_room * *models_at[i];
					visitor.hands[i] = gloves[i].is_held() ? Hand::touch(model, i) : model.place();
				}
			turtle.update(time, visitor, around, heard);
			if (walk.turned() != turned && turns++ < 6)
				say("the user turned, now %.0f degrees\n", -walk.turned() * 180 / kPi);
			turned = walk.turned();
			if (walk.aims() != aimed && aims++ < 6)
				say("the user %s\n", aimed ? "let the stick go" : "aims with a stick");
			aimed = walk.aims();
			if (turtle.happiness() > 0 && !petted)
				say("the user pets the turtle\n");
			petted = turtle.happiness() > 0;
			for (int i = 0; i < 2; i++)
				hands.feel(i, turtle.stroked[i], now);
			listen(before, time, around, heard);
			speaker.update(from_room * head, news.volume * entrance.update(covered, time - before), heard);
			for (auto &list : animals)
				list.clear();
			live(time, around, animals);
			turtle.draw(time, visitor, around, animals);
			walk.draw(time, animals);
			for (int i = 0; i < 2; i++)
				if (models_at[i] && !controllers.is_hidden())
					gloves[i].draw(from_room * *models_at[i], i, animals);
			before = time;
			done(Step::Move);
			card_timer.begin(context.Get());
			scene.move(context.Get(), time, animals, walk.brightness());
			for (int i = 0; i < 2; i++) {
				const auto side = vr::EVREye(i);
				// Asked every time, because the lens distance can change.
				const Pose eye = from_room * head * from_steamvr(system->GetEyeToHeadTransform(side));
				const vr::HmdMatrix44_t lens = system->GetProjectionMatrix(side, kNear, kFar);
				Projection projection;
				memcpy(projection.m, lens.m, sizeof(projection.m));
				targets[i].begin(context.Get());
				scene.draw(context.Get(), projection * inverse(eye), eye.place());
				controllers.draw(context.Get(), scene, poses, from_room, held);
				targets[i].finish(context.Get());
			}
			card_timer.end(context.Get());
			done(Step::Draw);
			for (int i = 0; i < 2; i++) {
				vr::Texture_t texture = {targets[i].finished.Get(), vr::TextureType_DirectX, vr::ColorSpace_Gamma};
				const auto submitted = compositor->Submit(vr::EVREye(i), &texture);
				if (submitted != vr::VRCompositorError_None)
					error = submitted;
			}
			context->Flush();
			compositor->PostPresentHandoff();
			check(device->GetDeviceRemovedReason(), "the graphics card");
			done(Step::HandOver);
			const uint64_t number = measured.add(picture);
			card_timer.name(number);
			card_timer.collect(context.Get(), measured);
			verdicts.collect(number, measured);
			// The first pictures are slow, and nobody sees them.
			if (const Picture *slow = measured.judge(!covered && time > 3)) {
				say("%s\n", slow->describe().c_str());
				card_speed.ask();
			}
			if (Pictures::Sum minute; measured.minute_over(time, minute))
				say("in the last minute: %s\n", minute.describe().c_str());
		}
		if (error == vr::VRCompositorError_None) {
			shown = now;
			pictures++;
			SetEvent(alive);
			continue;
		}
		if (logged++ < 5)
			say("SteamVR took no picture, error %d\n", int(error));
		if (now - shown > std::chrono::seconds(3)) {
			say("SteamVR shows something else\n");
			return finished(pictures ? kSteamVRAsked : kFailed);
		}
		Sleep(5); // SteamVR does not hold this back when it refuses.
	}
	return finished(kStopped);
}

} // namespace

int WINAPI
WinMain(HINSTANCE, HINSTANCE, LPSTR, int)
{
	if (__argc != 4)
		return kFailed; // Started by monado-surroundings only.
	auto handle = [](const char *text) { return reinterpret_cast<HANDLE>(uintptr_t(strtoull(text, nullptr, 10))); };
	const HANDLE parent = handle(__argv[1]), alive = handle(__argv[2]), stop = handle(__argv[3]);
	// Never outlives its parent, whatever the main thread hangs in.
	std::thread([=] {
		const HANDLE any[] = {parent, stop};
		const DWORD result = WaitForMultipleObjects(2, any, FALSE, INFINITE);
		if (result == WAIT_OBJECT_0 + 1)
			Sleep(600);
		TerminateProcess(GetCurrentProcess(), kStopped);
	}).detach();
	open_log();
	struct LastWords
	{
		~LastWords() { the_log().write(); }
	} last_words;

	// Beside this program, never from the search path.
	HMODULE library = LoadLibraryExW(L"openvr_api.dll", nullptr, LOAD_LIBRARY_SEARCH_APPLICATION_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
	if (!library) {
		say("openvr_api.dll is missing, error %lu\n", GetLastError());
		return kFailed;
	}
	auto init = reinterpret_cast<uint32_t (*)(vr::EVRInitError *, vr::EVRApplicationType, const char *)>(GetProcAddress(library, "VR_InitInternal2"));
	auto get = reinterpret_cast<Get>(GetProcAddress(library, "VR_GetGenericInterface"));
	auto shutdown = reinterpret_cast<void (*)()>(GetProcAddress(library, "VR_ShutdownInternal"));
	if (!init || !get || !shutdown)
		return kFailed;
	int code = kFailed;
	try {
		wchar_t path[1024];
		const DWORD length = GetModuleFileNameW(nullptr, path, 1024);
		if (!length || length >= 1024)
			throw std::runtime_error("this program cannot find itself");
		check(CoInitializeEx(nullptr, COINIT_MULTITHREADED), "COM");
		if (!place_is_free(init, get, shutdown)) {
			say("something else starts\n");
			return kSteamVRAsked;
		}
		vr::EVRInitError error = vr::VRInitError_None;
		init(&error, vr::VRApplication_Scene, nullptr);
		if (error == vr::VRInitError_Init_AnotherAppLaunching) {
			say("a game starts\n");
			return kSteamVRAsked;
		}
		if (error != vr::VRInitError_None) {
			say("SteamVR refused the connection, error %d\n", int(error));
			return kFailed;
		}
		code = run(get, fs::path(path).parent_path().parent_path().parent_path() / "resources" / "environments" / "island", alive, stop);
	} catch (const std::exception &problem) {
		say("stopped: %s\n", problem.what());
	}
	shutdown();
	say("finished, %d\n", code);
	the_log().write();
	// Skips the clean-up of libraries, which could take long while a game waits.
	TerminateProcess(GetCurrentProcess(), UINT(code));
	return code;
}
