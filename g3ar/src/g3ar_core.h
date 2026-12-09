/*
 * g3ar core: telemetry filters, course, race (passes, laps, ghost), centipede, drawing into a
 * 1920x1080 ARGB buffer. No DJI libraries, sockets or clocks: the goggles main (g3ar.c) and the PC
 * replay (tools/g3ar_replay.c) both drive it with explicit times in seconds.
 */
#pragma once
#include <stdint.h>
#include <stdio.h>

#define W 1920
#define H 1080

/* setup */
void core_init(const char *course_path, int bench, int posfilter, float f_px_per_rad, double delay_s);
void core_set_origin(double lat0, double lon0); /* replay: fix the origin before the first sample */
void core_add_gate_ned(float n, float e, float h, float hdg_deg, float size_m); /* replay: recorded gates */

/* inputs */
void core_gimbal(double t, const float q[4]);
void core_fc(double t, double lat, double lon, const int16_t v[7]); /* 03/43: h vn ve vd pitch roll yaw */
void core_home(double t, double lat, double lon);                  /* 03/44: FC home point (rad) */
void core_home_ned(double t, float n, float e);                    /* replay: recorded home point (m) */
void core_cmd(double t, const char *m); /* drop | undo | clear | size | bugs | race | home | horizon | beeps | extend | stop | menu | key | set */

/* outputs */
void core_frame(double t, uint32_t *px); /* draw one frame (and run passes, laps, centipede, menu) */
void core_log(double t, double fps);     /* one status line on stdout */
void core_status(double t);              /* write the spotter status file (if a path is set) */
int core_menu_open(void);                /* 1 while the goggles 5-way menu is open */

extern FILE *g_rec;                /* flight recorder, or NULL */
extern double g_rec_t0;            /* recorder times are relative to this */
extern const char *g_status_path;  /* spotter file for the Android app, or NULL */
extern void (*core_beep)(int n);   /* n short chirps; NULL = silent */
extern int g_fc_n, g_gim_n;
extern int g_testpat;              /* draw a fixed test card instead of the AR */
extern int g_beeps_on;             /* 1 = pass/lap/drop chirps enabled (toggleable at runtime) */
extern int g_horizon;              /* 1 = draw horizon line (toggleable at runtime) */
extern int g_home_on;              /* 1 = draw AR Home Point replacing dji_arhome (default 1) */
extern double g_session_rem;       /* remaining session seconds (< 0 when unset, e.g. replay) */
extern double g_extend_s;          /* extra seconds requested via extend command */
extern int g_quit_req;             /* set to 1 by stop command / menu STOP AR */
