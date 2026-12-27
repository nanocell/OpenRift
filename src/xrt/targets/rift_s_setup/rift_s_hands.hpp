// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What room setup and the OpenRift menu both need: SteamVR, the tracker's own words, and the user's hands.
 */
#pragma once

#include "rift_s_room_view.hpp"
#include "rift_s_system.hpp"

#include "../../drivers/rift_s/rift_s_world_control.h"
#include "../../state_trackers/steamvr_drv/ovrd_trigger_share.hpp"

#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace rift_s::room {

class Api
{
	HMODULE library = nullptr;
	void (*shutdown)() = nullptr;

public:
	vr::IVRSystem *system = nullptr;
	vr::IVRChaperoneSetup *chaperone = nullptr;
	vr::IVROverlay *overlay = nullptr;
	vr::IVRRenderModels *models = nullptr;
	vr::IVRCompositor *compositor = nullptr;
	void *(*get)(const char *, vr::EVRInitError *) = nullptr;

	bool
	open()
	{
		const auto path = system::driver_folder() / "bin" / "win64" / "openvr_api.dll";
		library = LoadLibraryW(path.c_str());
		if (!library)
			return false;
		auto init = reinterpret_cast<uint32_t (*)(vr::EVRInitError *, vr::EVRApplicationType, const char *)>(
		    GetProcAddress(library, "VR_InitInternal2"));
		get = reinterpret_cast<void *(*)(const char *, vr::EVRInitError *)>(
		    GetProcAddress(library, "VR_GetGenericInterface"));
		auto stop = reinterpret_cast<void (*)()>(GetProcAddress(library, "VR_ShutdownInternal"));
		if (!init || !get || !stop)
			return false;
		vr::EVRInitError error = vr::VRInitError_None;
		init(&error, vr::VRApplication_Overlay, nullptr);
		if (error != vr::VRInitError_None)
			return false;
		shutdown = stop;
		system = static_cast<vr::IVRSystem *>(get(vr::IVRSystem_Version, &error));
		chaperone = static_cast<vr::IVRChaperoneSetup *>(get(vr::IVRChaperoneSetup_Version, &error));
		overlay = static_cast<vr::IVROverlay *>(get(vr::IVROverlay_Version, &error));
		models = static_cast<vr::IVRRenderModels *>(get(vr::IVRRenderModels_Version, &error));
		compositor = static_cast<vr::IVRCompositor *>(get(vr::IVRCompositor_Version, &error));
		return system && chaperone && overlay;
	}
	~Api()
	{
		if (shutdown)
			shutdown();
		if (library)
			FreeLibrary(library);
	}
};

//! What the tracker says about itself. Empty when it has not said anything for two seconds.
struct World
{
	std::string state;
	int64_t written_ns = 0;
	long long generation = -1; //!< Goes up when tracking starts anew, which moves all coordinates.
	bool tracking = false;
};

inline World
world_status()
{
	char path[1024];
	rift_s_world_control_path("status", path, sizeof(path));
	std::ifstream stream(path);
	int64_t stamp = 0;
	World world;
	stream >> stamp >> world.state;
	const int64_t now = os_monotonic_get_ns();
	if (!stream || stamp > now || now - stamp > 2000000000LL)
		return {};
	std::map<std::string, long long> values;
	std::string word;
	while (stream >> word) {
		const size_t equals = word.find('=');
		if (equals != std::string::npos)
			values[word.substr(0, equals)] = strtoll(word.c_str() + equals + 1, nullptr, 10);
	}
	world.written_ns = stamp;
	if (values.count("generation"))
		world.generation = values["generation"];
	world.tracking = values["tracking"] == 1 && values["standby"] == 0 && values["paused"] == 0 && values["restart"] == 0;
	return world;
}

class Hands
{
	Api &api;
	RiftSTriggerShare triggers{false};
	bool held[2] = {};
	std::map<uint32_t, std::vector<vr::HmdVector3_t>> meshes;
	std::map<uint32_t, Frame> tips;

	std::string
	model_name(uint32_t device)
	{
		char name[256] = {};
		api.system->GetStringTrackedDeviceProperty(device, vr::Prop_RenderModelName_String, name, sizeof(name));
		return name;
	}

	//! Where the pointer starts and points, on the controller.
	const Frame &
	tip(uint32_t device)
	{
		auto found = tips.find(device);
		if (found != tips.end())
			return found->second;
		// The values of the Rift S controllers' model, in case SteamVR does not tell.
		const double angle = -39.4 * 3.14159265358979323846 / 180, c = std::cos(angle), s = std::sin(angle);
		Frame f{{1, 0, 0}, {0, c, s}, {0, -s, c}, {0, -0.025, 0.035}};
		vr::VRControllerState_t state = {};
		vr::RenderModel_ControllerMode_State_t mode = {};
		vr::RenderModel_ComponentState_t component = {};
		const bool told = api.models &&
		                  api.models->GetComponentState(model_name(device).c_str(), vr::k_pch_Controller_Component_Tip,
		                                                &state, &mode, &component);
		if (told)
			f = frame(component.mTrackingToComponentLocal);
		note("controller %u: model %s, tip %s, points along %.2f %.2f %.2f", device, model_name(device).c_str(),
		     told ? "known" : "assumed", -f.z[0], -f.z[1], -f.z[2]);
		return tips[device] = f;
	}

public:
	uint32_t device[2] = {vr::k_unTrackedDeviceIndexInvalid, vr::k_unTrackedDeviceIndexInvalid};
	Frame pose[2], head;
	bool valid[2] = {}, head_valid = false;
	int active = 1;
	bool pressed = false; //!< The trigger went down now, on the active hand.
	bool holding = false;
	std::vector<vr::VREvent_t> events; //!< Since the last update.

	explicit Hands(Api &a) : api(a)
	{
		note("triggers: %s", triggers.available() ? "from the driver" : "from SteamVR only");
	}

	//! Returns false when it is time to leave.
	bool
	update()
	{
		vr::VREvent_t event{};
		events.clear();
		while (api.system->PollNextEvent(&event, sizeof(event))) {
			events.push_back(event);
			if (event.eventType == vr::VREvent_Quit) {
				api.system->AcknowledgeQuit_Exiting();
				return false;
			}
		}

		vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount] = {};
		api.system->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0, poses,
		                                            vr::k_unMaxTrackedDeviceCount);
		auto good = [&](uint32_t i) {
			return poses[i].bPoseIsValid && poses[i].eTrackingResult == vr::TrackingResult_Running_OK;
		};
		head_valid = good(vr::k_unTrackedDeviceIndex_Hmd);
		if (head_valid)
			head = frame(poses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking);

		pressed = false;
		for (int hand = 0; hand < 2; hand++) {
			const uint32_t i = device[hand] = api.system->GetTrackedDeviceIndexForControllerRole(
			    hand == 0 ? vr::TrackedControllerRole_LeftHand : vr::TrackedControllerRole_RightHand);
			valid[hand] = i < vr::k_unMaxTrackedDeviceCount && good(i);
			if (valid[hand])
				pose[hand] = frame(poses[i].mDeviceToAbsoluteTracking);
			float pull = triggers.read(hand);
			vr::VRControllerState_t state = {};
			if (i < vr::k_unMaxTrackedDeviceCount && api.system->GetControllerState(i, &state, sizeof(state)))
				pull = std::max(pull, state.rAxis[1].x);
			// Some slack between pressing and releasing, so a line does not break up.
			const bool now = pull > (held[hand] ? 0.35f : 0.7f);
			if (now && !held[hand] && valid[hand] && !held[1 - hand]) {
				active = hand;
				pressed = true;
			}
			held[hand] = now;
		}
		if (!valid[active] && valid[1 - active] && !held[active])
			active = 1 - active;
		holding = held[active];
		return true;
	}

	std::optional<Ray>
	ray()
	{
		if (!valid[active])
			return std::nullopt;
		const Frame f = pose[active] * tip(device[active]);
		return Ray{f.at, f.z * -1};
	}

	//! The height of the lowest part of a controller, from its 3D model.
	std::optional<double>
	lowest_point(int hand)
	{
		if (!valid[hand])
			return std::nullopt;
		const uint32_t i = device[hand];
		auto found = meshes.find(i);
		if (found == meshes.end()) {
			std::vector<vr::HmdVector3_t> mesh;
			const std::string name = model_name(i);
			vr::RenderModel_t *model = nullptr;
			auto error = vr::VRRenderModelError_NotSupported;
			if (api.models && !name.empty())
				error = api.models->LoadRenderModel_Async(name.c_str(), &model);
			if (error == vr::VRRenderModelError_Loading)
				return std::nullopt; // Tried again at the next turn.
			if (error == vr::VRRenderModelError_None && model) {
				for (uint32_t v = 0; v < model->unVertexCount; v++)
					mesh.push_back(model->rVertexData[v].vPosition);
				api.models->FreeRenderModel(model);
			}
			note("controller %u: %zu points in its model, error %d", i, mesh.size(), error);
			found = meshes.emplace(i, std::move(mesh)).first;
		}
		const Frame &f = pose[hand];
		if (found->second.empty())
			return f.at[1] - 0.03; // About the height of the grip above a table it lies on.
		double lowest = std::numeric_limits<double>::max();
		for (const auto &v : found->second)
			lowest = std::min(lowest, f.x[1] * v.v[0] + f.y[1] * v.v[1] + f.z[1] * v.v[2] + f.at[1]);
		return lowest;
	}
};

} // namespace rift_s::room
