# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0
#
# Collects a built driver into one folder that runs from anywhere.
param(
	[Parameter(Mandatory)] [string] $BuildDir,   # Build directory of this project.
	[Parameter(Mandatory)] [string] $Basalt,     # basalt.dll
	[Parameter(Mandatory)] [string] $BasaltSource,
	[Parameter(Mandatory)] [string] $OpenVR,     # Checkout of ValveSoftware/openvr, for openvr_api.dll.
	[Parameter(Mandatory)] [string] $VcpkgShare, # <installed>/<triplet>/share, for the licenses of the libraries.
	[Parameter(Mandatory)] [string] $Output
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if (Test-Path $Output) { throw "$Output exists already." }

New-Item -ItemType Directory $Output | Out-Null
foreach ($item in 'driver.vrdrivermanifest', 'resources', 'OpenRift.exe', 'RiftS-Setup.exe') {
	Copy-Item (Join-Path "$BuildDir/steamvr-monado" $item) $Output -Recurse
}
$bin = New-Item -ItemType Directory "$Output/bin/win64" -Force
foreach ($item in 'driver_monado.dll', 'monado-roomsetup-guard.exe', 'monado-surroundings.exe', 'monado-menu.exe', 'OpenRift-Island.exe', 'RiftS-Check.exe', 'RiftS-Replay.exe') {
	Copy-Item "$BuildDir/steamvr-monado/bin/win64/$item" $bin
}
Copy-Item $Basalt "$bin/basalt.dll"
Copy-Item "$OpenVR/bin/win64/openvr_api.dll" $bin
# The app compares version.txt with that of the newest package to find updates.
Copy-Item "$root/packaging/windows/READ-ME.txt", "$root/packaging/windows/WHATS-NEW.txt", "$root/packaging/windows/version.txt" $Output

$licenses = New-Item -ItemType Directory "$Output/licenses"
Copy-Item "$root/LICENSE" "$licenses/rift-s-linux and Monado.txt"
Copy-Item "$BasaltSource/LICENSE*" "$licenses/Basalt.txt"
Copy-Item "$OpenVR/LICENSE" "$licenses/OpenVR.txt"
# What is compiled into basalt.dll besides Basalt, and into the driver besides Monado.
$headers = "$BasaltSource/thirdparty/basalt-headers"
@{
	'basalt-headers' = "$headers/LICENSE"
	'cereal'         = "$headers/thirdparty/cereal/LICENSE"
	'Sophus'         = "$headers/thirdparty/Sophus/LICENSE.txt"
	'CLI11'          = "$BasaltSource/thirdparty/CLI11/LICENSE"
	'magic_enum'     = "$BasaltSource/thirdparty/magic_enum/LICENSE"
	'opengv'         = "$BasaltSource/thirdparty/opengv/License.txt"
	'vit'            = "$BasaltSource/thirdparty/vit/LICENSE"
	'nanopb'         = "$root/src/external/nanopb/LICENSE.txt"
	'tinyceres'      = "$root/src/external/tinyceres/LICENSE"
	'hungarian'      = "$root/src/external/hungarian/LICENSE"
}.GetEnumerator() | ForEach-Object { Copy-Item $_.Value "$licenses/$($_.Key).txt" }
# These two have their license only in the source.
$json = Get-ChildItem "$BasaltSource/thirdparty/json" -Recurse -Filter json.hpp | Select-Object -First 1
$text = [IO.File]::ReadAllText($json.FullName)
[IO.File]::WriteAllText("$licenses/nlohmann-json.txt", $text.Substring(0, $text.IndexOf('*/')).TrimStart('/', '*'))
$text = [IO.File]::ReadAllText("$root/src/external/bcdec/bcdec.h")
[IO.File]::WriteAllText("$licenses/bcdec.txt", $text.Substring($text.LastIndexOf('/*') + 2).TrimEnd().TrimEnd('/', '*'))
Get-ChildItem $VcpkgShare -Directory | ForEach-Object {
	$file = Join-Path $_.FullName 'copyright'
	if (Test-Path $file) { Copy-Item $file "$licenses/$($_.Name).txt" }
}

# Everything SteamVR needs has to be in here or part of Windows.
Get-ChildItem $Output -Recurse -File | Get-FileHash -Algorithm SHA256 |
	ForEach-Object { '{0}  {1}' -f $_.Hash.ToLower(), $_.Path.Substring((Resolve-Path $Output).Path.Length + 1) } |
	Set-Content "$Output/files.sha256" -Encoding ascii
