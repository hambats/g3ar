# G3AR app (Android)

Runs the AR gates from an Android device plugged into the goggles' USB port. Tested on a two-screen
Android 13 handheld with a Qualcomm QCS8550 (Snapdragon 8 Gen 2 class). On one-screen devices it uses
the one screen.

## Start AR

**Start AR** does the whole setup, and skips any step that is already done:

1. **Root.** If the goggles are in stock USB mode, it sends DJI Assistant's handshake and the 07/64
   command over the DUML interface. The goggles reconnect with root adb. This lasts until the goggles
   restart; nothing is written to flash.
2. **SELinux permissive.** This happens only on kernels in a verified table (firmware 1300 and 1600). The
   app checks the live enforcing word and two kernel pointers before writing a single byte with `devmem`.
   On an unknown kernel or a mismatch it writes nothing and doesn't start.
3. **Deploy.** It pushes `g3ar`, `g3ar.sh`, `g3arhook.so` and `g3cap` from the APK when their md5 differs.
   The course, best lap and `flights/` on the goggles are kept.
4. **Start.** It runs `g3ar.sh 600` detached: 10 beeps in the goggles, then 10 minutes of AR. It refuses
   if another program already owns the goggles' display.

The other buttons control the running g3ar:

| Button | What |
|---|---|
| Stop AR | Tap twice within 3 s to confirm; stops g3ar and `g3ar.sh` puts DJI's services back (two beeps) |
| Drop HERE / Drop 15 m | Drops a gate where the drone is, or 15 m ahead of the camera, at the current gate size |
| Undo | Removes only the last dropped gate |
| Size 4m | Cycles the gate size for new drops (4 / 6 / 8 / 10 m), synced with the goggles |
| Clear gates | Tap twice within 3 s to confirm; removes every gate |
| Bugs! | Toggles the centipede on or off |
| Reset lap | Starts the lap timing over |
| Menu | Opens or closes the goggles' 5-way menu |
| Log | Toggles the app's connection and command log |

The **spotter map** shows a top-down view of the gates, the drone and the bugs. It updates twice a second
while the app is in front. The app lets go of the goggles' adb when it goes to the background.

## Live view

Shows what the pilot sees: drone video, DJI's HUD and the AR, streamed from `g3cap` on the goggles over
the app's adb link. On a device with a second display (such as a two-screen handheld's lower screen) it runs there by itself
while the app is open. On a one-screen device, the **Live view** button swaps the map for it. It runs at
about 7 fps, which is fine for a spotter but too slow and too late to fly from. It needs root adb, so
press Start AR first.

## Build and install

```
pwsh -File g3arapp\build.ps1      # rebuilds ..\g3ar first and bundles its out\ files -> out\g3ar.apk
adb install -r g3arapp\out\g3ar.apk
```

The build uses only the Android SDK (aapt2, javac, d8, zipalign, apksigner), with no Gradle. It signs
with a debug key it generates on the first build. The APK carries whatever `g3ar\src` holds at build time,
so rebuild after any change there.

There is no USB auto-launch filter: plugging in the goggles doesn't open the app by itself.

## Status

Flown on 2026-12-04 with an Avata 2, with AR controlled from the Android handheld: gate drops, laps and live view on
the second screen. DJI's HUD stayed up for the whole flight.
