// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws the OpenRift menu into a picture and knows what is where in it.
 */
#pragma once

#include "rift_s_menu_model.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>

namespace rift_s::menu {

enum class Action
{
	None,
	Close,
	Open,     //!< The page in value.
	Theme,    //!< The theme in value.
	Distance, //!< Nearer or farther, -1 or 1 in value.
	Strength, //!< Fainter or stronger, -1 or 1 in value.
	Colour,   //!< The index in value.
	FloorLine,
	Preview,
	StartRoomSetup,
	ForceVrView,
	CloseDashboard,
	EarlyStart,
	RecordGuided,
	RecordFree,
	DeleteRecordings,
	TuneLess, //!< The index in the list in value, as for the next two.
	TuneMore,
	TuneNormal,
	TuneSet, //!< 0 or 1 in value.
	TuneAllNormal,
	TunePage, //!< The page in value.
	TuneApply,
	TuneDrop,
	IslandVolume, //!< Quieter or louder, -1 or 1 in value.
};

struct Zone
{
	float x, y, width, height;
	Action action;
	int value;
};

class Panel
{
	struct Art;
	std::unique_ptr<Art> art;
	std::vector<Zone> areas;
	std::vector<uint8_t> picture;

public:
	static constexpr int kWidth = 1280, kHeight = 800;

	//! @p pictures is the folder with the themes' small pictures.
	explicit Panel(const std::filesystem::path &pictures);
	~Panel();

	//! @p hover is the index of the zone that the pointer is on, or -1.
	void
	draw(const Model &model, int hover);
	//! The zone at a place in the picture, or -1. Of the last picture.
	int
	zone_at(double x, double y) const;
	const std::vector<Zone> &
	zones() const
	{
		return areas;
	}
	//! Red, green, blue and opacity, colours multiplied by the opacity.
	const std::vector<uint8_t> &
	rgba() const
	{
		return picture;
	}
	bool
	save(const std::filesystem::path &path) const;

	static constexpr int kSignWidth = 900, kSignHeight = 220;
	//! What is shown while the cameras are being recorded. Without a text it is a small one with only the title.
	std::vector<uint8_t>
	sign(const std::string &title, const std::string &text, const std::string &time, bool recording,
	     const std::filesystem::path &save_as = {}) const;

	//! The boundary as a line to lay on the floor, seen from above with -z up. @p metres is the picture's width.
	std::vector<uint8_t>
	floor_line(const Boundary &boundary, const Guardian &look, int size, double metres) const;
};

} // namespace rift_s::menu
