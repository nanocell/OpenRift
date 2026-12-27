# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0
#
# Looks in every file of a folder for paths of the PC that built it and for the name of its user, as plain and as UTF-16
# text. Prints what it finds and ends with 1 if there is any.
param(
	[Parameter(Mandatory)] [string] $Folder,
	[string[]] $More = @() # Other words that must not be in there.
)
$ErrorActionPreference = 'Stop'
$names = @($env:USERNAME, $env:COMPUTERNAME, (Split-Path -Leaf $env:USERPROFILE)) + $More | Where-Object { $_ } | Sort-Object -Unique
$words = ($names | ForEach-Object { '(?<![A-Za-z0-9])' + [regex]::Escape($_) + '(?![A-Za-z0-9])' }) -join '|'
# C:\Users\You is the app's own example.
$bad = [regex]::new("(?i)[ -~]{0,60}(?:[a-z]:[\\/]+users[\\/]+(?!You[\\/])|$words)[ -~]{0,160}", 'Compiled')
$count = 0
foreach ($file in Get-ChildItem $Folder -Recurse -File -Force) {
	$bytes = [IO.File]::ReadAllBytes($file.FullName)
	$texts = @([Text.Encoding]::GetEncoding(28591).GetString($bytes))
	foreach ($start in 0, 1) {
		if ($bytes.Length - $start -ge 2) { $texts += [Text.Encoding]::Unicode.GetString($bytes, $start, ($bytes.Length - $start) -band -2) }
	}
	foreach ($text in $texts) {
		foreach ($match in $bad.Matches($text)) {
			$count++
			"$($file.FullName.Substring((Resolve-Path $Folder).Path.Length + 1)): $($match.Value)"
		}
	}
}
if ($count) { "$count places name this PC or its user."; exit 1 }
'No paths or names of this PC.'
exit 0
