# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0
#
# Makes the files of a GitHub release from a folder that package-windows.ps1 made:
#   OpenRift-Setup.exe       installs OpenRift, with a Start menu entry
#   OpenRift-Standalone.zip  the same folder, to be unpacked anywhere. The app gets its updates from this one, in both cases.
#   release-notes.md         the text of the release, which the app shows as what is new
# The release's tag has to be the version, for example v0.51.0. Nothing is published here.
param(
	[Parameter(Mandatory)] [string] $Package,
	[Parameter(Mandatory)] [string] $Output
)
$ErrorActionPreference = 'Stop'
if (Test-Path $Output) { throw "$Output exists already." }
$version = (Get-Content "$Package/version.txt" -TotalCount 1).Trim()
New-Item -ItemType Directory "$Output/OpenRift" | Out-Null
$Output = (Resolve-Path $Output).Path

# Only what the checksums list, so that nothing else gets published by accident.
Copy-Item "$Package/files.sha256" "$Output/OpenRift"
foreach ($line in Get-Content "$Package/files.sha256") {
	$sum, $name = $line -split '  ', 2
	$file = Join-Path $Package $name
	if ((Get-FileHash $file -Algorithm SHA256).Hash -ne $sum) { throw "$name is not as files.sha256 says." }
	$place = Join-Path "$Output/OpenRift" $name
	New-Item -ItemType Directory (Split-Path -Parent $place) -Force | Out-Null
	Copy-Item $file $place
}
$zip = "$Output/OpenRift-Standalone.zip"
& "$env:SystemRoot/System32/tar.exe" -a -cf $zip -C $Output OpenRift
if ($LASTEXITCODE -ne 0) { throw 'The zip file could not be made.' }

$made = Start-Process "$Output/OpenRift/OpenRift.exe" "--make-setup `"$zip`" `"$Output/OpenRift-Setup.exe`"" -Wait -PassThru
if ($made.ExitCode -ne 0) { throw 'OpenRift-Setup.exe could not be made.' }
Remove-Item "$Output/OpenRift" -Recurse

# The part of WHATS-NEW.txt about this version.
$notes = @(); $here = $false
foreach ($line in Get-Content "$Package/WHATS-NEW.txt") {
	if ($line -match '^\d+\.\d+\.\d+') { $here = $line.Trim() -eq $version }
	if (-not $here) { continue }
	# A line that goes on becomes one line, because GitHub and OpenRift 0.52.0 keep the breaks.
	if ($line -match "^ +\S" -and $notes) { $notes[-1] += " " + $line.Trim() } else { $notes += $line }
}
if (-not $notes) { throw "WHATS-NEW.txt says nothing about $version." }
$notes | Set-Content "$Output/release-notes.md" -Encoding utf8NoBOM -ErrorAction SilentlyContinue
if (-not (Test-Path "$Output/release-notes.md")) { [IO.File]::WriteAllLines("$Output/release-notes.md", $notes) }
"Release v$version is in $Output"
