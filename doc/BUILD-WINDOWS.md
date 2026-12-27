# Building OpenRift on Windows

<!--
Copyright 2026, Van Aarde Krynauw and OpenRift contributors
SPDX-License-Identifier: BSL-1.0
-->

You need Windows 10 or 11 with about 5 GB of free space, and:

- Visual Studio 2022 with C++, the MSVC 14.44 tools and a Windows SDK
- LLVM in `C:\Program Files\LLVM`, for clang-cl and lld-link. Releases are built with 23.1.6.
- CMake, Ninja, Git and PowerShell 7
- a full clone of [vcpkg](https://github.com/microsoft/vcpkg) with `vcpkg.exe` in it (`bootstrap-vcpkg.bat`), at commit
  `2b65c20fc66eda893aa15a15a453c3cf09500b19`

Then, with paths that have no spaces:

```powershell
pwsh -File scripts\build-windows.ps1 -Work C:\path\to\work -Vcpkg C:\path\to\vcpkg
pwsh -File scripts\release-windows.ps1 -Package C:\path\to\work\package -Output C:\path\to\release
```

The first command does everything, in these steps. `-Steps` runs only some of them, for example `-Steps driver,test`.

| Step | What it does |
| --- | --- |
| `sources` | Gets OpenVR 1.16.8, and Basalt at the commit that `patches/basalt` and `patches/basalt-headers` are for, with those patches. |
| `libraries` | Builds OpenCV and the other libraries with vcpkg, as `scripts/windows-deps` says. The first time takes longest. |
| `basalt` | Builds `basalt.dll`, the head tracking. |
| `driver` | Builds the driver, the app and the tests. |
| `test` | Runs the tests. |
| `package` | Makes the finished folder in `package`, and refuses it if a file in there names the PC or user that built it. |

The second command makes `OpenRift-Setup.exe`, `OpenRift-Standalone.zip` and the release notes from that folder.
`package` and the release folder must not exist yet.

## No paths of your PC

Compilers put the names of source files into programs. The build leaves the folders out of them:

- clang-cl gets `-ffile-prefix-map`, and the linker `/PDBALTPATH:%_PDB%`.
- The libraries are built by MSVC, which gets `/d1trimfile` from `scripts/windows-deps/x64-windows-static.cmake`.
- OpenCV keeps a description of its build and the folders of its samples. `build-windows.ps1` makes a copy of vcpkg's port
  that leaves these folders out.

`scripts/check-paths.ps1 -Folder FOLDER` looks for what is left.
