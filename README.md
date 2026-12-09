# G3AR: AR race gates in the DJI Goggles 3

![Gate 2 of a five-gate ring, drawn live in the DJI Goggles 3 feed at 176 ft, with the lap timer at the top and gate 3 off to the right](docs/gate2.jpg)

*A frame from the goggles' own DVR recording: gate 2 dead ahead, gate 3 to the right, lap timer and next-gate distance at the top. DJI's HUD stays up underneath.*

Virtual race gates drawn into the live feed of a **DJI Goggles 3** and flown through with a real
**DJI Avata 2**. The gates are anchored to GPS positions, so they stay in place in the sky while you fly
around them. There's an AR Home Point (preserving DJI's home marker while G3AR owns plane 6), a lap timer,
a ghost of your best lap and an optional centipede to hunt down. The AR is drawn into the goggles' own
display, so it is also in the goggles' DVR recording.

An Android app, **G3AR**, roots the goggles over USB, pushes the goggles-side program, starts it and
gives you buttons, a spotter map and a live view of what the pilot sees.

> Unofficial hobby project, not affiliated with or endorsed by DJI. It roots your goggles (runtime only:
> a restart puts them back to stock) and switches SELinux to permissive on verified kernels only. Use it
> at your own risk. Fly where it is legal, keep line of sight or a spotter, and stay under your local
> height limit.

## Ready-built: G3AR Pro & plugins at g3ar.app

This repo is the free, open-source version of G3AR, to build yourself (MIT). For a ready-built, signed app
and plugins, see **[g3ar.app](https://g3ar.app)**: **G3AR Pro** runs on a newer, faster engine with
gates, the lap timer, the centipede and Remote ID (drones nearby, from their broadcasts), and additional
signed plugins / add-ons are available there. The same site also sells two FPV drone games, Kill Chain: FPV
and Asymmetric: FPV. This repo stays free.

## What you need

- **DJI Goggles 3** on firmware 1300 or 1600. The SELinux step only accepts kernels it has verified.
- **DJI Avata 2** (the only drone tested). Gates need its GPS.
- An **Android device with USB host** (Android 8+) and a USB-C cable to the goggles. Tested on a
  two-screen Android 13 handheld with a Qualcomm QCS8550 (Snapdragon 8 Gen 2 class); its second screen
  shows the live view.

## Flying it

1. Plug the goggles into the Android device, open G3AR and press **Start AR**.
2. Ten beeps in the goggles. After the tenth, the AR comes up for 10 minutes (with HUD warnings at 60 s
   and 30 s left; you can extend from the goggles menu).
3. Fly to where you want a gate and drop it either from the goggles' **5-way joystick menu** (push Left
   on the 5D button to open, Up/Down to move, Left/Right to change values like gate size, press to run,
   Back to close) or from the Android app (**Drop HERE**, **Drop 15 m**, **Undo**, **Size**). The gates
   are saved for next time.
   - G3AR never hooks or intercepts the flight controller / RC buttons. While the 5-way menu is closed,
     DJI keeps normal goggles button behavior; G3AR only grabs the goggles' buttons while its menu is
     open and auto-closes it after 10 s idle.
4. Fly through gate 1 to start a lap, then the gates in order and back through gate 1. A best lap
   leaves a ghost to race. **Bugs!** (in the app or 5-way menu) toggles the centipede.
5. Press **Stop AR** (two-tap confirm in the app or goggles menu), or let the time run out. Two beeps
   mean DJI's normal screen is back.

## What's here

| Folder | What |
|---|---|
| `g3ar/` | The goggles side (C, NDK arm64): the `g3ar` renderer on display plane 6, the `g3arhook.so` telemetry tap, the `g3ar.sh` launcher that always restores DJI's services, and the `g3cap` live-view grabber. Also notes on the goggles' display planes, telemetry bus and camera model. |
| `g3arapp/` | The Android app: root, SELinux, deploy, start/stop, gate buttons, spotter map, live view. Plain Android SDK build, no Gradle. |

## Build (Windows, PowerShell 7)

You need the Android SDK (an NDK, build-tools, platform 34, cmake 3.22.1), a JDK 17, git, Python 3 and adb.

```
pwsh -File g3ar\tools\fetch_deps.ps1     # DJI's display libs from your goggles + libjpeg-turbo -> deps\
pwsh -File g3arapp\build.ps1             # -> g3arapp\out\g3ar.apk
adb install -r g3arapp\out\g3ar.apk
```

g3ar links against two of DJI's libraries, `libduml_hal.so` and `libduml_fb.so`. They are DJI's, so they
aren't in this repo and must never be committed. `fetch_deps.ps1` copies them from `/system/lib64` on your
own goggles, which needs root adb once. The app's root step is a single DUML command (07/64, see
`g3arapp/src/dev/g3view/g3ar/Goggles.java`), so any tool that can send it, or any root you already have,
will do.

## Status

First flown outdoors on 2026-12-04: a ring of five 8 m gates at 170 ft with timed laps, DJI's HUD and the
AR both in the DVR recording, and live view on the handheld's second screen at about 7 fps. Still open:
10 Hz attitude for fast turns, an exact lens model and lower lag (see `g3ar/README.md`).

## Free and paid

This repo stays free and MIT-licensed. A ready-built version with newer features, and paid add-ons, are
sold separately.

## License

MIT, see `LICENSE`. It covers this code only: DJI's libraries and firmware stay DJI's.
