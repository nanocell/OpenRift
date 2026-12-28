# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0

# The moving island, drawn with Direct3D 11.
add_library(openrift_island_scene STATIC island_life.cpp island_scene.cpp island_sound.cpp)
target_include_directories(openrift_island_scene PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(openrift_island_scene PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN)
target_link_libraries(openrift_island_scene PUBLIC d3d11 dxgi d3dcompiler ole32 windowscodecs)

add_executable(island-preview island_preview.cpp)
target_link_libraries(island-preview PRIVATE openrift_island_scene)

# A client of openvr_api.dll, whose interfaces need the C++ ABI of MSVC.
add_executable(openrift_island WIN32 openrift_island.cpp)
target_link_libraries(openrift_island PRIVATE openrift_island_scene xrt-external-openvr xrt-interfaces aux_util aux_os)
set_target_properties(
	openrift_island PROPERTIES OUTPUT_NAME OpenRift-Island RUNTIME_OUTPUT_DIRECTORY
				   "${PROJECT_BINARY_DIR}/steamvr-monado/bin/win64"
	)
