# g3ar: the goggles side

Everything that runs on the DJI Goggles 3 (arm64, built with the NDK), and what we learned about the
goggles to make it work. The Android app in `../g3arapp` deploys and drives these files. You can also
run them by hand over root adb.

| File | What |
|---|---|
| `src/g3ar.c`, `src/g3ar_core.c` | `g3ar`, the AR renderer and 5-way menu. The game logic, menu and drawing live in `g3ar_core.c` with no DJI libraries, so the PC replay tool shares them. |
| `src/g3ar_keys.c` | Goggles 3 5-way joystick & Back button evdev reader (grabbed only while the menu is open) |
| `src/g3arhook.c` | `g3arhook.so`: an LD_PRELOAD tap inside `dji_glasses` that copies FC/gimbal telemetry to g3ar |
| `src/g3ar.sh` | The launcher: hooks `dji_glasses`, runs g3ar, and **always** restores DJI's services afterwards |
| `src/g3cap.c` | `g3cap`: a live-view grabber that streams the composed screen as JPEGs |
| `src/g3ar_probe.c` | The first spike: a test square on plane 6 |
| `src/g3hal.h` | Minimal declarations for DJI's display HAL (`libduml_hal.so`) |
| `tools/` | Telemetry decoders, the flight replay, HUD checks, the dependency fetcher |

## Build

```
pwsh -File tools\fetch_deps.ps1   # once: DJI's libs from your goggles + libjpeg-turbo -> ..\deps
pwsh -File build.ps1              # -> out\g3ar, g3arhook.so, g3ar.sh, g3cap, g3ar_probe
```

`build.ps1` looks for its dependencies in `$env:G3AR_DEPS`, then `..\deps`, then `..\g3view`.

## Run by hand

Push `out\*` to `/data/local/tmp/g3ar` and `chmod 755` them, then:

```
sh g3ar.sh [seconds] [f_px_per_rad] [delay_ms]   # default 120 s, f = 814 px/rad, 80 ms
sh g3ar.sh drop [metres] [size_m]                 # drop a gate (no distance = where the drone is)
sh g3ar.sh undo | clear | size [m|+|-]            # undo last gate, clear all, or change default gate size
sh g3ar.sh bugs [on|off] | race                   # toggle the centipede, or reset the lap
sh g3ar.sh home [on|off|set] | horizon | beeps    # toggle AR Home Point (or set here), horizon, chirps
sh g3ar.sh extend [secs] | menu [open|close] | stop
```

To keep it running after adb disconnects:
`setsid sh g3ar.sh 600 </dev/null >/dev/null 2>&1 &`. A run starts with 9 short beeps and a long 10th, and
ends with two beeps when DJI's normal screen is back. Log: `/data/local/tmp/g3ar/g3ar.log`.

| Variable | Effect |
|---|---|
| `G3AR_AUTODROP=15` | Drops a gate 15 m ahead once GPS is good |
| `G3AR_BENCH=1` | Indoors (no GPS): the drone stands at a made-up origin; gates go to `bench_course.txt` |
| `G3AR_TEST=1` + `G3AR_NOHOOK=1` | Shows a test card and leaves `dji_glasses` alone (no telemetry) |
| `G3AR_BEEPS=0` | Starts with pass, drop and lap chirps muted (can be toggled in the menu) |
| `G3AR_HOME=0` | Starts with the AR Home Point hidden (can be toggled in the menu) |
| `G3AR_HORIZON=0` | Starts with the horizon line hidden (can be toggled in the menu) |
| `G3AR_KEYS=0` | Disables the goggles 5-way button reader |
| `G3AR_KEYMAP=...` | Overrides evdev keycodes (`up=103,down=108,left=106,right=105,ok=28,back=158`) |
| `G3AR_COURSE=file` | Uses another course file |
| `G3AR_ORDER=late`, `G3AR_HOOKMODE=old` | Older start sequences, kept for A/B tests |

## How it works

### Display planes (VOP 0)

| Plane | What | Z order | Owner |
|---|---|---|---|
| 4 | live video, NV12 (stored tiled in the 1916x1080 mode) | 0 | `dji_media_server` |
| 6 | gfx1, ARGB with per-pixel alpha | 1 | `dji_arhome` (nearly idle) |
| 5 | DJI's UI / OSD, ARGB | 2 | `dji_glasses` |
| 7 | writeback of the composed screen, linear BGRX 1920x1080 | - | read-only |

g3ar stops `dji_arhome` and takes plane 6, so the AR sits between the video and DJI's HUD at about
100 fps. The goggles' DVR records the composed screen, so recordings include the AR.
`/proc/display/plane` is not a reliable "is video live" check: plane 4 has reported "no input frame"
while live video was showing.

### Telemetry

`dji_glasses` receives DJI's internal bus over a unix socket with `recvfrom`. `g3arhook.so` wraps
`recvfrom` and forwards the messages g3ar needs to the abstract socket `@g3ar`. Every frame starts with
a 24-byte little-endian header:

`21 12 ad de` (magic) | u8[4] dst | u8[4] src | u32 seq | u16 cmd_id | u16 cmd_set | u32 payload length | payload

| cmd_set/id | From | Rate | What |
|---|---|---|---|
| 03/43 | FC (`000e0000`) | 10 Hz | OSD general: lon, lat (double, rad), height (int16, 0.1 m above take-off), vgx/vgy/vgz (int16, 0.1 m/s), pitch/roll/yaw (int16, 0.1 deg) |
| 03/44 | FC (`000e0000`) | 2 Hz | OSD home: home point lon, lat (double, rad) for the AR Home Point |
| 04/05 | gimbal (`00040000`) | 10 Hz | unit quaternion w,x,y,z (4 floats at payload offset 24) |
| 0a/03 | `000e0000` | 20 Hz | unknown, 4 bytes |

RC button frames (`06/05`) are deliberately not hooked; in-goggles control uses the Goggles 3's own 5-way joystick instead.

`tools/bus_tally.py` tallies the whole bus from a capture, and `tools/telemetry_decode.py` decodes the FC
and gimbal messages. To capture:
`timeout 8 strace -f -tt -p $(pidof dji_glasses) -e trace=recvfrom -xx -s 400 -o /data/local/tmp/st.txt`

The tap needs `dji_glasses` restarted with LD_PRELOAD. Init can't do that: its service has no setenv,
and bind mounts fail with EINVAL on this kernel. So `g3ar.sh` starts the hooked copy by hand, made to look
like init's copy: init's environment, the `dji_services` SELinux domain, its own session and
oom_score_adj -1000. It stops `dji_arhome` **before** the restart. Stopping it after the restart sometimes
cleared DJI's HUD about 10 s in. `tools/hud_check.sh` counts HUD pixels on plane 5 to check this.

### Axes (measured on the bench, props off)

| Movement | FC 03/43 | Gimbal 04/05 (as Euler) |
|---|---|---|
| Yaw | degrees, clockwise-positive like a compass | tracks the FC within about 3° |
| Nose down | negative pitch | stays at 0°: the tilt gimbal holds the camera level |
| Roll left | negative | matches within about 5°: the camera rolls with the body |

- AR is drawn from the **gimbal quaternion**, because that is where the camera actually points.
- Gimbal yaw is gyro-referenced: it's smooth but its zero is arbitrary. FC heading is compass-referenced:
  it points north but jumps indoors. g3ar turns the gimbal yaw by an offset that is pulled towards the FC
  heading with a 5 s time constant, so gates stay anchored to north and GPS. Samples with |pitch| > 60°
  are skipped.

### Camera and position

- Equidistant fisheye, f = 814 px/rad (155° across the diagonal). The attitude is drawn 80 ms in the
  past and blended between the 10 Hz samples. A gate pinned on a real object held through fast pans and
  gimbal tilts.
- Position is NED metres from the first GPS fix, blended the same way. It runs on the FC velocities for up
  to 0.2 s past the newest fix.
- Coordinates are never logged. Logs and flight recordings hold metres from the first fix only.

### Game

- **AR Home Point:** because G3AR stops `dji_arhome` to take display plane 6, G3AR renders its own 3D
  AR Home Point by default: a 1.5 m cyan landing-pad ring at take-off elevation, a floating `H` beacon
  with distance, and a compact off-screen `H` pointer when more than 15 m away. It reads the FC's live
  home point (`03/44`, sanity-checked within 5 km of take-off) and automatically falls back to the first
  GPS fix (`home set` overrides it manually; `AR HOME` in the 5-way menu or `G3AR_HOME=0` toggles it).
- **Course:** `course.txt` holds up to 32 gates, one per line: `lat lon height heading [size]` (radians,
  metres above take-off). Default drop size is 4 m and can be cycled through 4 / 6 / 8 / 10 m (`size`
  command or 5-way menu). Saved settings live in `course.txt.cfg`. Both files survive restarts.
- **Drop & undo:** a gate goes at the given distance ahead of the camera, level, at the drone's height
  (at least half the gate size). Refusals (`NO GPS`, `LEVEL CAMERA`, `TOO HIGH`, `COURSE FULL`) show on
  the HUD. `undo` removes only the last dropped gate instead of wiping the whole course.
- **5-way menu (Goggles 3):** `g3ar_keys.c` watches `/dev/input/event*` for the 5D joystick and Back
  button (note: Goggles 3 reports 5D Left and Right inverted, handled in the default keymap). Push **Left**
  on the 5D joystick to open the AR menu (that direction is unused on DJI's live view; `set menukey ok`
  or `back` switches to long-press open). While closed, no device is grabbed so DJI keeps normal buttons.
  While open, `EVIOCGRAB` keeps presses inside G3AR (Up/Down move, Left/Right change values, OK runs,
  Back closes), and the menu auto-closes after 10 s idle or on exit/crash. Actions: Drop HERE, Drop 15 m,
  Undo gate, Gate size, Bugs on/off, Reset lap, Clear gates (confirm), AR Home on/off, Horizon on/off,
  Beeps on/off, Extend +5 m, Stop AR (confirm), Exit.
- **Passes and laps:** a pass means crossing a gate's plane inside the square plus 1.5 m, in order. Gate 1
  starts the lap, and going back through gate 1 after the others ends it. Each gate chirps; a lap ends with
  two chirps, a best lap with three. The best lap and its path go to `course.txt.best`.
- **HUD:** lap time and best, the next gate and its distance, bugs left, height in feet (red over
  180 ft), and an `AR M:SS` countdown warning in the last 60 s (with alerts at 60 s and 30 s). The next
  gate is bright with its number; the one after is medium and the rest are dim. An arrow points to the
  next gate when it is off screen.
- **Ghost:** a purple dot flies your best lap alongside you.
- **Centipede** (`bugs`): 12 segments circle a 24 m loop 15 m ahead at your height (8 to 45 m). A segment
  dies when you fly within 3 m of it, or when it stays in the centre crosshair (5.7° cone, 60 m) for 0.4 s.
  Each kill splits the chain. Running `bugs` again (or `bugs off`) dismisses it.
- **Status:** `status.txt` (gates, drone, bugs, settings/remaining time) is written twice a second for the
  app's spotter map.
- **Indicators:** labeled `NO GIM` (red, no gimbal data for 1 s) and `NO GPS` (amber, no GPS for 1.5 s)
  badges top-left.

### Flight recorder and replay

Every run writes `flights/<date>-<time>.g3r`. It holds the gimbal quaternion, FC fixes in metres,
commands (including 5-way menu keys), passes, laps and kills. On the PC:

```
pwsh -File tools\build_replay.ps1
tools\out\g3ar_replay.exe flight.g3r --shot 30,60   # PPM frames over grey; --status for a summary
python tools\synth_flight.py                        # a synthetic test flight
```

### Live view (g3cap)

`g3cap [max_fps 15] [quality 70] [half 1]` dumps plane 7 through `/proc/display/testcmd` into tmpfs. It
halves the frame and writes `"G3CJ"` | u32 LE length | JPEG to stdout. The driver's dump takes
110-130 ms per frame, so it reaches about 7 fps: fine for watching, too slow to fly from.

## Safety rules

- Never stop `dji_glasses` or `dji_media_server` during a real flight. If g3ar crashes, the pilot keeps
  DJI's normal view, and `g3ar.sh` restores the stock services however g3ar ends.
- Never disable display port 7 (DJI's picture uses it).
- `duss_hal_display_close` takes `(dev, &inst)`. The one-argument form crashes.
- Only one program can draw to the display at a time. `g3ar.sh` refuses to start while another one is
  running.
- For first flights: go high and slow, in an open field, with a spotter for line of sight. Keep gates
  under 61 m (200 ft).

## Open

- **Rate:** 10 Hz attitude is coarse for fast FPV turns. Check whether it speeds up when armed, or
  predict between samples.
- **Camera model:** measure the Avata 2's real lens curve, and the effect of RockSteady / Horizon Steady
  on the horizon.
- **Lag:** line up telemetry time with video time (the UI reports about 77 ms display latency).
- **Telemetry without restarting `dji_glasses`.**
- **Faster live view:** read the writeback buffer directly instead of through the dump command.
