# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0

# Runs a recording of the headset's cameras through head tracking again, with other settings.
add_executable(
	rift_s_replay rift_s_replay.cpp ${CMAKE_CURRENT_SOURCE_DIR}/../../auxiliary/tracking/t_vit_loader.c
	)
target_include_directories(rift_s_replay SYSTEM PRIVATE ${EIGEN3_INCLUDE_DIR})
target_compile_definitions(rift_s_replay PRIVATE _ENABLE_EXTENDED_ALIGNED_STORAGE)
target_link_libraries(rift_s_replay PRIVATE xrt-interfaces xrt-external-vit aux_os aux_util)
set_target_properties(
	rift_s_replay PROPERTIES OUTPUT_NAME RiftS-Replay RUNTIME_OUTPUT_DIRECTORY
				 "${PROJECT_BINARY_DIR}/steamvr-monado/bin/win64"
	)
