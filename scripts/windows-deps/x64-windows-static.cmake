# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0
#
# vcpkg's x64-windows-static with AVX2: static CRT, static libraries, release only.
# Pinned to VS 2022 / MSVC 14.44, because vcpkg would otherwise take the newest VS.
set(VCPKG_TARGET_ARCHITECTURE x64)
set(VCPKG_CRT_LINKAGE static)
set(VCPKG_LIBRARY_LINKAGE static)
set(VCPKG_PLATFORM_TOOLSET v143)
set(VCPKG_PLATFORM_TOOLSET_VERSION 14.44)
set(VCPKG_BUILD_TYPE release)
# Without this, __FILE__ puts the folder of the build into the programs. It must not end with a backslash, because CMake
# would then take the next option for a part of it.
string(REPLACE "/" "\\" _trim "${CURRENT_BUILDTREES_DIR}")
set(VCPKG_C_FLAGS "/arch:AVX2 /d1trimfile:${_trim}")
set(VCPKG_CXX_FLAGS "${VCPKG_C_FLAGS}")
