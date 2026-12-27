# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0
#
# Builds everything of OpenRift for Windows: the libraries, Basalt, the driver with its tests, and the finished folder.
# See doc/BUILD-WINDOWS.md. The programs contain no paths of the PC that builds them.
param(
	[Parameter(Mandatory)] [string] $Work,   # Everything goes in here. Its path must have no spaces.
	[string] $Vcpkg = $env:VCPKG_ROOT,       # A clone of microsoft/vcpkg with vcpkg.exe.
	[string] $Steps = 'sources,libraries,basalt,driver,test,package',
	[int] $Jobs = [Environment]::ProcessorCount
)
$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $false
$root = Split-Path -Parent $PSScriptRoot
$do = $Steps -split ','
New-Item -ItemType Directory $Work -Force | Out-Null
$Work = (Resolve-Path $Work).Path
if ("$Work$root" -match ' ') { throw 'The paths of the source and of the work folder must have no spaces.' }
$triplet = 'x64-windows-static'
$installed = "$Work\deps\installed"

function Invoke-Checked([string] $program, [string[]] $arguments) {
	& $program @arguments
	if ($LASTEXITCODE -ne 0) { throw "$program failed ($LASTEXITCODE)." }
}

# The compiler's environment: MSVC 14.44's libraries and the Windows SDK, but clang-cl and lld-link as the programs.
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -version '[17,18)' -products * -latest -property installationPath
if (-not $vs) { throw 'Visual Studio 2022 with C++ is needed.' }
cmd.exe /d /c "`"$vs\VC\Auxiliary\Build\vcvars64.bat`" -vcvars_ver=14.44 >nul && set" | ForEach-Object {
	$name, $value = $_ -split '=', 2
	if ($name) { Set-Item "Env:$name" $value }
}
$env:PATH = "$env:ProgramFiles\LLVM\bin;$env:PATH"

# clang-cl writes these folders into __FILE__ and the debug information, with either kind of slash.
function Get-PathMaps([hashtable] $folders) {
	foreach ($folder in $folders.Keys | Sort-Object Length) { # The last one that fits counts.
		foreach ($path in $folder.Replace('\', '/'), $folder.Replace('/', '\')) {
			$slash = if ($path.Contains('/')) { '/' } else { '\' }
			"/clang:-ffile-prefix-map=$path$slash=$($folders[$folder])"
		}
	}
}
$common = @('-G', 'Ninja', '-DCMAKE_BUILD_TYPE=RelWithDebInfo',
	'-DCMAKE_C_COMPILER=clang-cl', '-DCMAKE_CXX_COMPILER=clang-cl', '-DCMAKE_LINKER_TYPE=LLD',
	'-DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded', '-DCMAKE_POLICY_DEFAULT_CMP0091=NEW',
	"-DCMAKE_TOOLCHAIN_FILE=$($Vcpkg.Replace('\', '/'))/scripts/buildsystems/vcpkg.cmake", '-DVCPKG_MANIFEST_MODE=OFF',
	"-DVCPKG_TARGET_TRIPLET=$triplet", "-DVCPKG_INSTALLED_DIR=$($installed.Replace('\', '/'))")

if ($do -contains 'sources') {
	if (-not (Test-Path "$Work\openvr")) {
		Invoke-Checked git @('clone', '--quiet', '--depth', '1', '--branch', 'v1.16.8', 'https://github.com/ValveSoftware/openvr.git', "$Work\openvr")
	}
	if (-not (Test-Path "$Work\basalt")) {
		$git = @('-c', 'core.autocrlf=false', '-C', "$Work\basalt")
		Invoke-Checked git @('clone', '--quiet', '-c', 'core.autocrlf=false', 'https://gitlab.freedesktop.org/mateosss/basalt.git', "$Work\basalt")
		Invoke-Checked git ($git + @('checkout', '--quiet', 'df6e970c8da7636eb401a09e3317fbeaaf829b9a'))
		Invoke-Checked git ($git + @('submodule', '--quiet', 'update', '--init', '--recursive', 'thirdparty/CLI11',
				'thirdparty/basalt-headers', 'thirdparty/fastcdr', 'thirdparty/magic_enum', 'thirdparty/opengv'))
		foreach ($patch in Get-ChildItem "$root\patches\basalt\*.patch" | Sort-Object Name) {
			Invoke-Checked git ($git + @('apply', '--whitespace=nowarn', '--ignore-whitespace', $patch.FullName))
		}
		foreach ($patch in Get-ChildItem "$root\patches\basalt-headers\*.patch" | Sort-Object Name) {
			Invoke-Checked git @('-C', "$Work\basalt\thirdparty\basalt-headers", 'apply', '--whitespace=nowarn', '--ignore-whitespace', $patch.FullName)
		}
	}
}

if ($do -contains 'libraries') {
	if (-not (Test-Path "$Vcpkg\vcpkg.exe")) { throw 'Name a vcpkg folder with -Vcpkg, or set VCPKG_ROOT.' }
	# OpenCV keeps a description of its build and where to look for its samples, with folders of this PC. This is vcpkg's
	# own port, with those left out.
	$port = "$Work\deps\ports\opencv4"
	if (Test-Path $port) { Remove-Item $port -Recurse }
	New-Item -ItemType Directory "$Work\deps\ports", "$Work\deps\downloads", "$Work\deps\cache" -Force | Out-Null
	Copy-Item "$Vcpkg\ports\opencv4" $port -Recurse
	$text = [IO.File]::ReadAllText("$port\portfile.cmake")
	$before = "vcpkg_cmake_configure("
	$at = $text.IndexOf("`n$before")
	if ($at -lt 0) { throw "vcpkg's opencv4 has changed, so its build paths cannot be left out." }
	$insert = @'

vcpkg_replace_string("${SOURCE_PATH}/cmake/OpenCVUtils.cmake"
  [[  string(REPLACE "\\" "\\\\" msg "${msg}")]]
  [[  string(REGEX REPLACE "[A-Za-z]:[/\\][^ ]*[/\\]" "" msg "${msg}")
  string(REPLACE "\\" "\\\\" msg "${msg}")]])
vcpkg_replace_string("${SOURCE_PATH}/modules/core/CMakeLists.txt" [[\"${CMAKE_INSTALL_PREFIX}\"]] [[\"none\"]])
vcpkg_replace_string("${SOURCE_PATH}/modules/core/CMakeLists.txt" [[\"${CMAKE_BINARY_DIR}\"]] [[\"none\"]])
'@
	[IO.File]::WriteAllText("$port\portfile.cmake", $text.Insert($at, $insert.Replace("`r", '')))
	Invoke-Checked "$Vcpkg\vcpkg.exe" @('install', "--triplet=$triplet", "--host-triplet=$triplet",
		"--overlay-triplets=$PSScriptRoot\windows-deps", "--overlay-ports=$Work\deps\ports", "--x-manifest-root=$PSScriptRoot\windows-deps",
		"--x-install-root=$installed", "--x-buildtrees-root=$Work\deps\bt", "--x-packages-root=$Work\deps\pk",
		"--downloads-root=$Work\deps\downloads", "--binarysource=clear;files,$Work\deps\cache,readwrite", '--disable-metrics')
}

if ($do -contains 'basalt') {
	$maps = (Get-PathMaps @{ $Work = ''; "$Work\basalt" = 'basalt/' }) -join ' '
	Invoke-Checked cmake (@('-S', "$Work\basalt", '-B', "$Work\build\basalt") + $common + @(
			"-DCMAKE_C_FLAGS=/DWIN32 /D_WINDOWS $maps", "-DCMAKE_CXX_FLAGS=/DWIN32 /D_WINDOWS /GR /EHsc $maps",
			'-DCMAKE_POLICY_VERSION_MINIMUM=3.5', '-DCMAKE_SHARED_LINKER_FLAGS=/DEBUG /OPT:REF /OPT:ICF /PDBALTPATH:%_PDB%',
			"-DEIGEN_ROOT=$($Work.Replace('\', '/'))/basalt/thirdparty/basalt-headers/thirdparty/eigen",
			'-DBUILD_TESTS=OFF', '-DBUILD_TESTING=OFF', '-DSKIP_PERFORMANCE_COMPARISON=ON', '-DJUST_INSTALL_CEREAL=ON',
			'-DBASALT_INSTANTIATIONS_DOUBLE=OFF', '-DBASALT_BUILD_SHARED_LIBRARY_ONLY=ON', '-DBASALT_ENABLE_ROSBAG2=OFF',
			'-DBASALT_BUILD_VISUALIZATION=OFF'))
	Invoke-Checked ninja @('-C', "$Work\build\basalt", '-j', $Jobs)
}

if ($do -contains 'driver') {
	$off = Select-String -Path "$root\CMakeLists.txt" -Pattern '\((XRT_BUILD_DRIVER_[A-Z0-9_]*) ' | ForEach-Object { "-D$($_.Matches[0].Groups[1].Value)=OFF" }
	$options = @('BUILD_TESTING=ON', 'XRT_BUILD_SAMPLES=OFF', 'XRT_BUILD_DRIVER_RIFT_S=ON', 'XRT_BUILD_DRIVER_SIMULATED=ON',
		'XRT_FEATURE_STEAMVR_PLUGIN=ON', 'XRT_FEATURE_SLAM=ON', 'XRT_HAVE_SYSTEM_CJSON=ON', 'XRT_HAVE_GST=OFF', 'XRT_HAVE_BLUETOOTH=OFF',
		'XRT_HAVE_DBUS=OFF', 'XRT_HAVE_HIDAPI=OFF', 'XRT_HAVE_JPEG=OFF', 'XRT_HAVE_LIBBSD=OFF', 'XRT_HAVE_LIBUVC=OFF',
		'XRT_HAVE_OPENVR=OFF', 'XRT_MODULE_MERCURY_HANDTRACKING=OFF', 'XRT_HAVE_D3D11=OFF', 'XRT_HAVE_D3D12=OFF', 'XRT_HAVE_VULKAN=OFF',
		'XRT_HAVE_OPENGL=OFF', 'XRT_FEATURE_OPENXR=OFF', 'XRT_FEATURE_SERVICE=OFF', 'XRT_MODULE_COMPOSITOR=OFF', 'XRT_MODULE_IPC=OFF',
		'XRT_FEATURE_RENDERDOC=OFF', 'XRT_MODULE_MONADO_GUI=OFF', 'XRT_MODULE_MONADO_CLI=OFF') | ForEach-Object { "-D$_" }
	$maps = (Get-PathMaps @{ $Work = ''; $root = '' }) -join ' '
	$link = '/machine:x64 /PDBALTPATH:%_PDB%'
	Invoke-Checked cmake (@('-S', $root, '-B', "$Work\build\driver") + $common + $off + $options + @(
			'-DCMAKE_MSVC_DEBUG_INFORMATION_FORMAT=Embedded', '-DCMAKE_POLICY_DEFAULT_CMP0141=NEW',
			"-DCMAKE_EXE_LINKER_FLAGS=$link", "-DCMAKE_SHARED_LINKER_FLAGS=$link", "-DCMAKE_MODULE_LINKER_FLAGS=$link",
			"-DCMAKE_C_FLAGS=/DWIN32 /D_WINDOWS /W3 /arch:AVX2 $maps",
			"-DCMAKE_CXX_FLAGS=/DWIN32 /D_WINDOWS /W3 /EHsc /bigobj /arch:AVX2 $maps"))
	Invoke-Checked ninja @('-C', "$Work\build\driver", '-j', $Jobs)
	Copy-Item "$Work\build\basalt\basalt.dll" "$Work\build\driver\tests"
	Copy-Item "$Work\build\basalt\basalt.dll", "$Work\openvr\bin\win64\openvr_api.dll" "$Work\build\driver\steamvr-monado\bin\win64"
}

if ($do -contains 'test') {
	# The tests write into the user's application data, so they get a folder of their own.
	New-Item -ItemType Directory "$Work\testhome" -Force | Out-Null
	$before = $env:LOCALAPPDATA
	$env:LOCALAPPDATA = "$Work\testhome"
	try { Invoke-Checked ctest @('--test-dir', "$Work\build\driver", '-j', [Math]::Min($Jobs, 12), '--output-on-failure') }
	finally { $env:LOCALAPPDATA = $before }
}

if ($do -contains 'package') {
	& "$PSScriptRoot\package-windows.ps1" -BuildDir "$Work\build\driver" -Basalt "$Work\build\basalt\basalt.dll" -BasaltSource "$Work\basalt" `
		-OpenVR "$Work\openvr" -VcpkgShare "$installed\$triplet\share" -Output "$Work\package"
	& "$PSScriptRoot\check-paths.ps1" $Work\package
	if ($LASTEXITCODE -ne 0) { throw 'The package names this PC, so do not publish it.' }
	"The driver is in $Work\package"
}
