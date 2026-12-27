# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0

# A client of openvr_api.dll, whose interfaces need the C++ ABI of MSVC.
add_executable(
	rift_s_setup
	rift_s_setup.cpp
	rift_s_headset.cpp
	rift_s_system.cpp
	rift_s_power.cpp
	rift_s_room.cpp
	rift_s_room_cameras.cpp
	rift_s_room_painter.cpp
	rift_s_room_view.cpp
	)
target_link_libraries(
	rift_s_setup
	PRIVATE
		xrt-external-openvr
		xrt-external-cjson
		xrt-interfaces
		aux_os
		aux_util
		hid
		setupapi
		advapi32
		shell32
		user32
		gdi32
		d3d11
		d3dcompiler
		dxgi
		winmm
		cfgmgr32
		powrprof
		wbemuuid
		ole32
		oleaut32
	)
set_target_properties(
	rift_s_setup PROPERTIES OUTPUT_NAME RiftS-Setup RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/steamvr-monado"
	)
