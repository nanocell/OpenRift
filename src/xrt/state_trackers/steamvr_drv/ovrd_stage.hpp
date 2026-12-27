// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Shows a model in SteamVR's empty room while no game runs.
 */
#pragma once

#include "openvr.h"
#include "ovrd_theme.hpp"

#include <algorithm>
#include <chrono>

/*!
 * Shows the island's model in SteamVR's empty room. Takes it away when a game, or SteamVR Home, runs, so that it
 * costs a game no graphics memory, and puts it back afterwards. SteamVR may have removed it already, which does no
 * harm. The background picture of the same island is what remains when the model is refused.
 */
template <typename Compositor, typename Applications> class RiftSStage
{
	using Clock = std::chrono::steady_clock;

	Compositor *compositor;
	Applications *applications;
	std::string model;
	bool shown = false;
	int failures = 0;
	Clock::time_point retry{};

public:
	RiftSStage(Compositor *c, Applications *a, const std::filesystem::path &m)
	    : compositor(c), applications(a), model(rift_s_theme_utf8(m))
	{}
	~RiftSStage()
	{
		if (shown)
			compositor->ClearStageOverride();
	}

	template <typename Log>
	void
	update(bool wanted, Clock::time_point now, Log log)
	{
		if (!compositor || !applications)
			return;
		if (!wanted || applications->GetSceneApplicationState() != vr::EVRSceneApplicationState_None) {
			// Only once, because the program that runs may set a model of its own later.
			if (shown)
				compositor->ClearStageOverride();
			shown = false;
			failures = 0;
			retry = {};
			return;
		}
		if (shown || now < retry)
			return;
		vr::Compositor_StageRenderSettings look = vr::DefaultStageRenderSettings();
		const auto error = compositor->SetStageOverride_Async(model.c_str(), nullptr, &look, sizeof(look));
		shown = error == vr::VRCompositorError_None;
		if (shown || failures == 0)
			log("Island: showing the model, error=%d\n", int(error));
		if (shown)
			return;
		// An override that was left behind blocks the next one.
		compositor->ClearStageOverride();
		retry = now + std::chrono::seconds(2 << std::min(failures, 6));
		failures++;
	}
};
