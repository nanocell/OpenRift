# OpenRift

**The Oculus Rift S in SteamVR on Windows, without the Oculus software.** By Van Aarde Krynauw.

![A low-poly island, the place you stand on when no game runs](src/xrt/targets/openrift_app/splash.jpg)

OpenRift is a free and open source SteamVR driver for the Rift S, with a Windows app to look after it. You need no Oculus software running and no Meta account.

## Early version: what has been tried and what has not

OpenRift has been used with **one headset, on one Windows 10 PC**. Expect rough edges on other PCs.

- The installer is new. It passed trials with a stand-in for SteamVR, but has **not yet been tried with the real one**.
- Updating from this page works for the standalone version, tried on Windows 11 without a headset. For an installed copy it has only been tried with a stand-in for GitHub.
- Playing on Windows 11, other graphics cards and other USB controllers are untested.
- The programs are not signed, so Windows SmartScreen may warn you when you open them.
- Games that need the Oculus software do not work. OpenRift is for SteamVR.

Please [open an issue](https://github.com/nanocell/OpenRift/issues) and say what worked and what did not. Logs can contain folder names and details of your PC, so look through them before you post them. Never post recordings from the cameras: they show you and your room.

## What it does

- Tracks the headset and both Touch controllers with the headset's own cameras.
- Room setup in the headset: it shows your room through the cameras, and you set the floor and paint the boundary.
- A menu in the headset, also during a game, on the Oculus button of the right controller.
- A moving low-poly island with a sea turtle to stand on when no game runs, or a dark grid, or SteamVR Home.
- An app that shows the state of the headset, USB and controllers, pairs controllers, turns off Windows' USB power saving and installs updates.
- Switches between OpenRift and the Oculus software, and back.

![The Home page of the app, with example values](doc/images/openrift/home.png)

## Install

You need a Rift S with its controllers, a PC with USB 3 and DisplayPort, 64-bit Windows, a processor with AVX2, and Steam with SteamVR.

1. Close SteamVR.
2. Download one of these from the [latest release](https://github.com/nanocell/OpenRift/releases/latest):
   - `OpenRift-Setup.exe` installs OpenRift for your Windows user and adds it to the Start menu.
   - `OpenRift-Standalone.zip` needs no installing. Unpack it to a folder that stays where it is.
3. Open OpenRift and press **Use the open driver** on the Home page. Windows asks for permission once, to stop the Oculus service.
4. Start SteamVR, then press **Start room setup** on the page Room and theme.

If you already have an older copy of OpenRift, install the new one first and delete the old folder afterwards. Your room and settings stay.

SteamVR loads the driver when it starts and unloads it when it closes, so nothing of OpenRift runs in the background. The driver stays inactive while the Oculus service runs.

To go back, close SteamVR and press **Go back to Oculus** in the app. [READ-ME.txt](packaging/windows/READ-ME.txt) explains everything else, including how to remove OpenRift, and [WHATS-NEW.txt](packaging/windows/WHATS-NEW.txt) lists what each version brings.

## Privacy

Your room, settings, logs and recordings stay on your PC, in `%LOCALAPPDATA%\monado`. The cameras are recorded only when you start a recording yourself. The app goes online only to look for updates on GitHub and to download them.

## Build it yourself

[doc/BUILD-WINDOWS.md](doc/BUILD-WINDOWS.md) has the steps for Windows. The code still contains the Linux version it came from, see [README-linux.md](README-linux.md), but the changes made for OpenRift have not been tried on Linux.

## Credits and license

OpenRift stands on the work of others:

- [rift-s-linux](https://github.com/lbgos/rift-s-linux) by lbgos: the Rift S driver for SteamVR that this is a port of, taken at commit `cd72d518c12192483fea9064ea5ee012a71a1cec`.
- [Monado](https://monado.freedesktop.org) and its contributors, and [Jan Schmidt's controller tracking branch](https://gitlab.freedesktop.org/thaytan/monado/-/tree/dev-constellation-controller-tracking), on which rift-s-linux is built.
- [Basalt](https://gitlab.freedesktop.org/mateosss/basalt) by Vladyslav Usenko, Nikolaus Demmel, Mateo de Mayo and others, for head tracking. Our changes are in [patches](patches).
- OpenCV, Eigen, Sophus, cereal, OpenGV, oneTBB, fmt, cJSON and other libraries. Their licenses are in the folder `licenses` of every release.

This repository starts from a clean copy without the earlier commits. The history of Monado and rift-s-linux is in their own repositories.

OpenRift, Monado and the driver use the [Boost Software License 1.0](LICENSE). Basalt uses the BSD 3-Clause License, and [settings-app](settings-app/LICENSE), which is only for Linux, the MIT License. Other files keep their own licenses, see [LICENSES](LICENSES) and the notices in the files.

This is an independent project. It is not affiliated with Meta or Valve. Oculus and Rift are trademarks of Meta, and SteamVR is a trademark of Valve.
