# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0

# The app on the PC: state of the headset, settings and updates. The version is that of the whole driver folder.
set(OPENRIFT_VERSION_FILE ${PROJECT_SOURCE_DIR}/packaging/windows/version.txt)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${OPENRIFT_VERSION_FILE})
file(STRINGS ${OPENRIFT_VERSION_FILE} OPENRIFT_VERSION LIMIT_COUNT 1)
if(NOT OPENRIFT_VERSION MATCHES "^([0-9]+)\\.([0-9]+)\\.([0-9]+)(-[0-9A-Za-z.-]+)?$")
	message(FATAL_ERROR "${OPENRIFT_VERSION_FILE} has to be a semantic version, but is '${OPENRIFT_VERSION}'")
endif()
set(OPENRIFT_VERSION_COMMAS "${CMAKE_MATCH_1},${CMAKE_MATCH_2},${CMAKE_MATCH_3}")

# The picture for the start and the Home page, and the icon.
set(OPENRIFT_ICON ${CMAKE_CURRENT_SOURCE_DIR}/openrift.ico)
set(OPENRIFT_SPLASH ${CMAKE_CURRENT_SOURCE_DIR}/splash.jpg)
set(OPENRIFT_PICTURES "1 ICON \"${OPENRIFT_ICON}\"\n2 RCDATA \"${OPENRIFT_SPLASH}\"\n")
set_source_files_properties(
	${CMAKE_CURRENT_BINARY_DIR}/app.rc PROPERTIES OBJECT_DEPENDS "${OPENRIFT_ICON};${OPENRIFT_SPLASH}"
	)
set(OPENRIFT_FILE_TYPE VFT_APP)
set(OPENRIFT_DESCRIPTION "OpenRift")
configure_file(app.rc.in app.rc @ONLY)
set(OPENRIFT_PICTURES "")
set(OPENRIFT_FILE_TYPE VFT_DLL)
set(OPENRIFT_DESCRIPTION "OpenRift driver for the Rift S")
configure_file(app.rc.in driver.rc @ONLY)
target_sources(driver_monado PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/driver.rc)

set(RIFT_S_SETUP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../rift_s_setup)
add_executable(
	openrift_app WIN32
	app.cpp
	app_install.cpp
	app_state.cpp
	app_ui.cpp
	app_update.cpp
	app.manifest
	${CMAKE_CURRENT_BINARY_DIR}/app.rc
	${RIFT_S_SETUP_DIR}/rift_s_headset.cpp
	${RIFT_S_SETUP_DIR}/rift_s_power.cpp
	${RIFT_S_SETUP_DIR}/rift_s_system.cpp
	)
target_compile_definitions(openrift_app PRIVATE OPENRIFT_VERSION="${OPENRIFT_VERSION}")
target_include_directories(openrift_app PRIVATE ${RIFT_S_SETUP_DIR})
target_link_libraries(
	openrift_app
	PRIVATE
		xrt-external-openvr
		xrt-external-cjson
		xrt-interfaces
		aux_os
		aux_util
		hid
		setupapi
		cfgmgr32
		powrprof
		wbemuuid
		advapi32
		shell32
		user32
		gdi32
		ole32
		oleaut32
		d2d1
		dwrite
		dwmapi
		windowscodecs
		winhttp
		bcrypt
	)
set_target_properties(
	openrift_app PROPERTIES OUTPUT_NAME OpenRift RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/steamvr-monado"
	)
