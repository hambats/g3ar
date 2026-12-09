/*
 * g3ar: AR gates, a lap timer and a centipede over the live DJI feed, on graphics plane 6 (between the
 * video and DJI's UI). The logic and drawing live in g3ar_core.c; this file is the goggles side.
 *
 *   g3ar [seconds] [f_px_per_rad] [delay_ms]     run (g3ar.sh does the DJI service handling)
 *   g3ar cmd drop [metres_ahead] [size_m]         drop a gate (default: where the drone is)
 *   g3ar cmd undo                                 remove the last dropped gate
 *   g3ar cmd clear                                remove every gate
 *   g3ar cmd size [m|+|-]                         set or cycle default gate size (4/6/8/10 m)
 *   g3ar cmd bugs [on|off]                        toggle, spawn or clear the centipede
 *   g3ar cmd race                                 reset the lap (keeps the best)
 *   g3ar cmd home [on|off|set]                    toggle AR Home Point, or update Home to drone's spot
 *   g3ar cmd horizon [on|off]                     toggle the horizon line
 *   g3ar cmd beeps [on|off]                       toggle pass/lap/drop chirps
 *   g3ar cmd extend [secs]                        add session time (default 300 s)
 *   g3ar cmd stop                                 exit AR cleanly and restore DJI's services
 *   g3ar cmd menu [open|close|toggle]             open or close the goggles 5-way menu
 *
 * Telemetry arrives from g3arhook.so (inside dji_glasses) on the abstract socket "\0g3ar":
 *   04/05 gimbal quaternion, body-to-NED, w x y z floats at payload +24 (10 Hz): the camera's real
 *         pointing (its pitch is the gimbal's, its roll follows the body), yaw with an arbitrary zero
 *   03/43 FC OSD general (10 Hz): lon, lat (double, rad), height (int16, 0.1 m above take-off),
 *         vgx vgy vgz (int16, 0.1 m/s), pitch roll yaw (int16, 0.1 deg, yaw = compass heading)
 *   03/44 FC OSD home (2 Hz): lon, lat (double, rad) for the AR Home Point (falls back to take-off fix)
 *
 * The goggles' 5-way joystick and Back button drive an in-goggles menu (g3ar_keys.c): push Left to
 * open (grabbed via EVIOCGRAB only while open; DJI keeps normal controls whenever the menu is closed).
 * Every run records its telemetry to flights/<date>-<time>.g3r (metres from the first fix, never
 * coordinates), so tools/g3ar_replay can play the flight back on the PC. A status file (status.txt,
 * twice a second) feeds the spotter map in the G3AR app.
 * Env: G3AR_BENCH=1 (indoors: made-up origin, bench_course.txt), G3AR_AUTODROP=<m>, G3AR_POSFILTER=0,
 * G3AR_BEEPS=0 (mute chirps), G3AR_HORIZON=0 (hide horizon), G3AR_HOME=0 (hide AR Home Point),
 * G3AR_KEYS=0 (disable 5-way reader), G3AR_KEYMAP="up=...,down=...,left=...,right=...,ok=...,back=...",
 * G3AR_COURSE=<file>.
 * Safety: never touches display port 7 and never stops a DJI service.
 */
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "g3hal.h"  /* copy of g3view/src/g3hal.h */
#include "g3ar_core.h"
#include "g3ar_keys.h"

#define NBUF 3
#define DIR "/data/local/tmp/g3ar"

static volatile sig_atomic_t g_stop;
static void on_signal(int s) { (void)s; g_stop = 1; }

static double now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

static int bind_abstract(const char *name) {
    int s = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    struct sockaddr_un a;
    memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    size_t n = strlen(name);
    memcpy(a.sun_path + 1, name, n);
    if (s < 0 || bind(s, (struct sockaddr *)&a, offsetof(struct sockaddr_un, sun_path) + 1 + n)) {
        fprintf(stderr, "bind @%s: %s\n", name, strerror(errno));
        return -1;
    }
    return s;
}

static int send_cmd(int argc, char **argv) {
    char msg[128] = "";
    for (int i = 2; i < argc; i++) {
        strncat(msg, argv[i], sizeof(msg) - strlen(msg) - 2);
        if (i + 1 < argc) strcat(msg, " ");
    }
    int s = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    struct sockaddr_un a;
    memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    memcpy(a.sun_path, "\0g3arcmd", 8);
    if (sendto(s, msg, strlen(msg), 0, (struct sockaddr *)&a, offsetof(struct sockaddr_un, sun_path) + 8) < 0) {
        printf("g3ar is not running (%s)\n", strerror(errno));
        return 1;
    }
    printf("sent: %s\n", msg);
    return 0;
}

static void tele_poll(int s) {
    uint8_t b[512];
    ssize_t n;
    while ((n = recv(s, b, sizeof(b), MSG_DONTWAIT)) > 0) {
        if (n < 24) continue;
        uint16_t id = b[16] | b[17] << 8, set = b[18] | b[19] << 8;
        uint32_t len;
        memcpy(&len, b + 20, 4);
        const uint8_t *p = b + 24;
        double t = now_s();
        if (set == 4 && id == 5 && len >= 40 && n >= 24 + 40) {
            float q[4];
            memcpy(q, p + 24, 16);
            float m = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            if (m < 0.9f || m > 1.1f) continue;
            for (int i = 0; i < 4; i++) q[i] /= m;
            core_gimbal(t, q);
        } else if (set == 3 && id == 0x43 && len >= 30 && n >= 24 + 30) {
            double lon, lat;
            int16_t v[7];
            memcpy(&lon, p, 8);
            memcpy(&lat, p + 8, 8);
            memcpy(v, p + 16, 14);
            core_fc(t, lat, lon, v);
        } else if (set == 3 && id == 0x44 && len >= 16 && n >= 24 + 16) {
            double lon, lat;
            memcpy(&lon, p, 8);
            memcpy(&lat, p + 8, 8);
            core_home(t, lat, lon);
        }
    }
}

static void cmd_poll(int s) {
    char m[128];
    ssize_t n;
    while ((n = recv(s, m, sizeof(m) - 1, MSG_DONTWAIT)) > 0) {
        m[n] = 0;
        core_cmd(now_s(), m);
    }
}

/* the goggles' buzzer, as DJI's set_buzzer.sh drives it; in the background so a frame never waits */
static void buzz(int n) {
    char c[160];
    snprintf(c, sizeof(c), "(for i in %s; do test_buzzer -c 3200 30 60; sleep 0.08; done) >/dev/null 2>&1 &",
             n >= 3 ? "1 2 3" : n == 2 ? "1 2" : "1");
    if (system(c)) {}
}

static duss_hal_device_desc_t g_devs[] = {
    {"/dev/dji_display", duss_hal_attach_disp, duss_hal_detach_disp, 0},
    {"/dev/ion", duss_hal_attach_ion_mem, duss_hal_detach_ion_mem, 0},
    {0, 0, 0, 0},
};

int main(int argc, char **argv) {
    setvbuf(stdout, 0, _IONBF, 0);
    if (argc > 1 && !strcmp(argv[1], "cmd")) return send_cmd(argc, argv);
    double secs = argc > 1 && atof(argv[1]) > 0 ? atof(argv[1]) : 120;
    float f = argc > 2 && atof(argv[2]) > 0 ? (float)atof(argv[2]) : 814.f;
    double delay = (argc > 3 && argv[3][0] ? atof(argv[3]) : 80) / 1000.0;
    g_testpat = getenv("G3AR_TEST") && atoi(getenv("G3AR_TEST")) > 0;
    int bench = getenv("G3AR_BENCH") && atoi(getenv("G3AR_BENCH")) > 0;
    int posfilter = !(getenv("G3AR_POSFILTER") && !atoi(getenv("G3AR_POSFILTER")));
    const char *course = getenv("G3AR_COURSE") ? getenv("G3AR_COURSE")
                       : bench ? DIR "/bench_course.txt" : DIR "/course.txt";
    core_beep = buzz;
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGHUP, on_signal);

    int ts = bind_abstract("g3ar"), cs = bind_abstract("g3arcmd");
    if (ts < 0 || cs < 0) return 1;

    /* flight recorder */
    double t0 = now_s();
    g_rec_t0 = t0;
    mkdir(DIR "/flights", 0755);
    char rp[160];
    time_t wall = time(0);
    struct tm lt;
    localtime_r(&wall, &lt);
    snprintf(rp, sizeof(rp), DIR "/flights/%04d%02d%02d-%02d%02d%02d%s.g3r", lt.tm_year + 1900, lt.tm_mon + 1,
             lt.tm_mday, lt.tm_hour, lt.tm_min, lt.tm_sec, bench ? "-bench" : "");
    g_rec = fopen(rp, "w");
    if (g_rec) fprintf(g_rec, "# g3ar flight v1 f %.0f delay %.0f bench %d posfilter %d\n", f, delay * 1000, bench, posfilter);
    g_status_path = DIR "/status.txt";
    core_init(course, bench, posfilter, f, delay);
    if (getenv("G3AR_BEEPS")) g_beeps_on = atoi(getenv("G3AR_BEEPS")) != 0;
    if (getenv("G3AR_HORIZON")) g_horizon = atoi(getenv("G3AR_HORIZON")) != 0;
    if (getenv("G3AR_HOME")) g_home_on = atoi(getenv("G3AR_HOME")) != 0;
    keys_init();

    duss_hal_obj_handle_t dev = 0;
    duss_disp_instance_handle_t *inst = 0;
    uint64_t unknown = 0;
    int8_t plane = 6;
    duss_result_t r;
    if ((r = duss_hal_initialize(g_devs)) || (r = duss_hal_device_open("/dev/dji_display", &unknown, &dev))) {
        printf("FAIL hal/device %d\n", r);
        return 1;
    }
    if ((r = duss_hal_display_open(dev, &inst, 0))) { printf("FAIL display_open %d\n", r); return 1; }
    if ((r = duss_hal_display_aquire_plane(inst, 6, &plane)) || plane != 6) {
        printf("FAIL plane 6 (%d, got %d): is dji_arhome stopped?\n", r, plane);
        duss_hal_device_close(dev);
        return 2;
    }
    duss_disp_plane_blending_t bl;
    memset(&bl, 0, sizeof(bl));
    bl.is_enable = 1;
    bl.glb_alpha_val = 255;
    bl.order = 1;
    duss_hal_display_plane_blending_set(inst, plane, &bl);
    fb_mem_init();
    void *fb[NBUF];
    uint32_t *px[NBUF];
    for (int i = 0; i < NBUF; i++) {
        fb[i] = calloc(1, G3_FB_STRUCT_SIZE);
        px[i] = fb_mem_alloc_with_info(0, W, H, G3_PIXFMT_BGRA, 0x100, 1, 0, fb[i]);
        if (!px[i]) { printf("FAIL fb alloc\n"); g_stop = 1; break; }
        memset(px[i], 0, W * H * 4);
    }
    printf("g3ar: plane 6, f %.0f px/rad, delay %.0f ms%s, recording %s\n", f, delay * 1000,
           bench ? " (BENCH: no GPS, fixed origin)" : "", g_rec ? rp : "(failed)");

    float autodrop = getenv("G3AR_AUTODROP") ? (float)atof(getenv("G3AR_AUTODROP")) : 0;
    double last = t0, last_st = t0;
    int cur = 0, frames = 0;
    while (!g_stop && !g_quit_req && now_s() - t0 < secs) {
        tele_poll(ts);
        cmd_poll(cs);
        double t = now_s();
        keys_poll(t, core_cmd);
        if (g_extend_s > 0) { secs += g_extend_s; g_extend_s = 0; }
        g_session_rem = secs - (t - t0);
        keys_grab(core_menu_open());
        if (autodrop > 0 && t - t0 > 5 && g_fc_n > 0) {
            char m[32];
            snprintf(m, sizeof(m), "drop %.0f", autodrop);
            core_cmd(t, m);
            autodrop = 0;
        }
        core_frame(t, px[cur]);
        keys_grab(core_menu_open());
        duss_hal_mem_sync(G3_FB_MEM_HANDLE(fb[cur]), 0);
        duss_hal_display_push_frame(inst, plane, fb[cur]);
        cur = (cur + 1) % NBUF;
        frames++;
        if (t - last_st >= 0.5) { core_status(t); last_st = t; }
        if (t - last >= 2.0) {
            core_log(t, frames / (t - last));
            if (g_rec) fflush(g_rec);
            frames = 0, last = t;
        }
        double spare = 0.0099 - (now_s() - t);
        if (spare > 0) usleep((useconds_t)(spare * 1e6));
    }
    keys_close();
    memset(px[cur], 0, W * H * 4);
    duss_hal_mem_sync(G3_FB_MEM_HANDLE(fb[cur]), 0);
    duss_hal_display_push_frame(inst, plane, fb[cur]);
    usleep(100000);
    duss_hal_display_release_plane(inst, plane);
    ((duss_result_t(*)(duss_hal_obj_handle_t, duss_disp_instance_handle_t **))duss_hal_display_close)(dev, &inst);
    duss_hal_device_close(dev);
    if (g_rec) fclose(g_rec);
    remove(DIR "/status.txt");
    printf("g3ar: released plane 6, done\n");
    return 0;
}
