# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0

# The menu inside the headset. A client of openvr_api.dll, whose interfaces need the C++ ABI of MSVC.
set(RIFT_S_SETUP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../rift_s_setup)
add_executable(
	monado-menu WIN32 rift_s_menu.cpp rift_s_menu_panel.cpp ${RIFT_S_SETUP_DIR}/rift_s_room_view.cpp
			  ${RIFT_S_SETUP_DIR}/rift_s_system.cpp
	)
target_include_directories(monado-menu PRIVATE ${RIFT_S_SETUP_DIR})
target_link_libraries(
	monado-menu
	PRIVATE
		xrt-external-openvr
		xrt-external-cjson
		xrt-interfaces
		aux_os
		aux_util
		advapi32
		shell32
		user32
		gdi32
		gdiplus
		d3d11
		dxgi
		winmm
		ole32
	)
set_target_properties(
	monado-menu PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/steamvr-monado/bin/win64"
	)
