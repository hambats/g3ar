#!/system/bin/sh
# Run g3ar over the live feed, then ALWAYS put DJI's services back as they were.
#   g3ar.sh [seconds] [f_px_per_rad] [delay_ms]
# 1. dji_glasses is restarted by hand with g3arhook.so (telemetry tap); the UI blinks once.
# 2. dji_arhome is stopped so plane 6 is free (the live video and DJI's UI keep running).
# 3. g3ar draws until the time is up, then stock dji_glasses and dji_arhome are restarted.
# Flown since 2026-12-04 (high, slow, line of sight). If g3ar dies, the pilot keeps DJI's normal view.
#   G3AR_NOHOOK=1 g3ar.sh ...  leave dji_glasses alone (no telemetry; with G3AR_TEST=1 for a test card)
#   g3ar.sh drop [m] [size] | undo | clear | size | bugs | race | home | horizon | beeps | extend | stop | menu
D=/data/local/tmp/g3ar
LOG=$D/g3ar.log
case "$1" in drop|undo|clear|size|bugs|race|home|horizon|beeps|extend|stop|menu|set|key) exec $D/g3ar cmd "$@" ;; esac
SECS=${1:-120}
# The goggles' buzzer, as DJI's set_buzzer.sh drives it: test_buzzer -c 2500 30 <ms>.
# (event0 is only gpio_keys on the Goggles 3, so test_beeper.sh's sendevent does nothing.)
beep() { test_buzzer -c 2500 30 $1 >/dev/null 2>&1; }
# The telemetry hook needs dji_glasses restarted with LD_PRELOAD. Init can't do that (its service has no
# setenv, and every bind mount, which could swap in a wrapper, fails with EINVAL on this kernel), so
# the hooked copy is started by hand, made to look like init's: init's own environment (copied from the
# running stock copy), DJI's SELinux domain (dji_services), stdio on /dev/null, its own session, and
# oom_score_adj -1000 so the low-memory killer leaves it alone (G3AR_HOOKMODE=old: the adb shell's way).
# OPEN: with the drone linked, a restarted dji_glasses sometimes clears DJI's HUD (plane 5 goes empty
# ~10 s in and stays empty until stock is back). Seen once in each mode on 2026-12-04 (a real flight;
# tools/hud_ab.sh 15:29), not in the other runs, and never without a restart. Both had dji_arhome
# stopped AFTER the restart; with it stopped first (now the default), 5 of 5 linked runs kept the HUD.
# tools/hud_check.sh measures the HUD from the PC.
initctl() { runcon u:r:init:s0 /system/bin/setprop ctl.$1 dji_glasses; }
hook_on() {
  P=$(pidof dji_glasses)
  if [ -n "$P" ] && ! grep -q g3arhook /proc/$P/maps 2>/dev/null; then
    tr '\0' '\n' < /proc/$P/environ | grep -v '^LD_PRELOAD=' > $D/glasses.env
  fi
  initctl stop; sleep 1
  kill $(pidof dji_glasses) 2>/dev/null; sleep 1
  if [ "$G3AR_HOOKMODE" = old ]; then
    LD_PRELOAD=$D/g3arhook.so setsid /system/bin/dji_glasses -g -f </dev/null >/dev/null 2>&1 &
  else
    (cd / && exec env -i $(cat $D/glasses.env) LD_PRELOAD=$D/g3arhook.so \
      runcon u:r:dji_services:s0 setsid /system/bin/dji_glasses -g -f </dev/null >/dev/null 2>&1) &
    sleep 1
    for p in $(pidof dji_glasses); do echo -1000 > /proc/$p/oom_score_adj; done
  fi
  sleep 2
}
hook_off() { # kill our copy (if any), then let init start stock (a no-op if init's copy still runs)
  for p in $(pidof dji_glasses); do grep -q g3arhook /proc/$p/maps 2>/dev/null && kill $p; done
  sleep 1
  initctl start
}
{
  echo "=== $(date +%T) g3ar.sh $*"
  for p in g3view g3st3d g3ar; do
    if [ -n "$(pidof $p)" ]; then echo "refusing: $p is running (another display program)"; exit 1; fi
  done
  # Countdown for the pilot: 9 short beeps, then a high long 10th; the test starts right after it.
  i=1; while [ $i -le 9 ]; do beep 150; sleep 0.4; i=$((i+1)); done
  beep 700
  # dji_arhome goes first (G3AR_ORDER=late: after the restart), so the new dji_glasses never links to it
  if [ "$G3AR_ORDER" != late ]; then runcon u:r:init:s0 /system/bin/setprop ctl.stop dji_arhome; sleep 1; fi
  if [ -z "$G3AR_NOHOOK" ]; then hook_on; fi
  P=$(pidof dji_glasses)
  echo "dji_glasses pid $P, hooked: $(grep -c g3arhook /proc/$P/maps 2>/dev/null), mode: ${G3AR_HOOKMODE:-init-like}, order: ${G3AR_ORDER:-arhome-first}, domain: $(cat /proc/$P/attr/current 2>/dev/null), oom: $(cat /proc/$P/oom_score_adj 2>/dev/null)"
  if [ "$G3AR_ORDER" = late ]; then runcon u:r:init:s0 /system/bin/setprop ctl.stop dji_arhome; sleep 1; fi
  $D/g3ar "$SECS" "$2" "$3"
  echo "g3ar exit $?"
  runcon u:r:init:s0 /system/bin/setprop ctl.start dji_arhome
  if [ -z "$G3AR_NOHOOK" ]; then hook_off; fi
  sleep 2
  echo "=== $(date +%T) restored: glasses=$(getprop init.svc.dji_glasses) arhome=$(getprop init.svc.dji_arhome)"
  # end of test: two low beeps
  beep 300; sleep 0.3; beep 300
} >> $LOG 2>&1
