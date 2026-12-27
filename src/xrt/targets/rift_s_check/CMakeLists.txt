# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0

# The driver without SteamVR, to see what it does with a headset.
add_executable(rift_s_check rift_s_check.cpp)
target_include_directories(rift_s_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../state_trackers/steamvr_drv)
target_link_libraries(
	rift_s_check
	PRIVATE
		xrt-interfaces
		aux_util
		aux_math
		aux_os
		st_prober
		target_lists
		target_instance_no_comp
		user32
	)
set_target_properties(
	rift_s_check PROPERTIES OUTPUT_NAME RiftS-Check RUNTIME_OUTPUT_DIRECTORY
				"${PROJECT_BINARY_DIR}/steamvr-monado/bin/win64"
	)
