/*
 * g3ar keys: reads the Goggles 3 5-way joystick and Back button for the in-goggles menu.
 *
 * Reads every /dev/input/event* advertising the keys below without a grab while the menu is closed, so
 * DJI's own UI keeps normal button behavior. Only while the G3AR menu is open does it grab (EVIOCGRAB)
 * those devices so presses go to g3ar alone; it releases immediately when the menu closes. The kernel
 * also drops any grab when the fd closes, so if g3ar exits or crashes DJI gets the buttons back at once.
 * Devices are rescanned every 2 s because DJI's virtual devices (ext_key, omc_keys) belong to dji_glasses,
 * which is restarted around AR.
 *
 * Default Linux keycodes (override with G3AR_KEYMAP="up=103,down=108,left=106,right=105,ok=28,back=158"):
 *   up KEY_UP, down KEY_DOWN, left KEY_RIGHT, right KEY_LEFT (Goggles 3 5D reports L/R inverted),
 *   ok KEY_ENTER (gpio_keys "5d_key"), back KEY_BACK (gpio_keys "back_key").
 * Set G3AR_KEYS=0 to disable the button reader.
 */
#include "g3ar_keys.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define MAXD 8
#define NK 6
static const char *const KN[NK] = {"up", "down", "left", "right", "ok", "back"};
static int g_code[NK] = {KEY_UP, KEY_DOWN, KEY_RIGHT, KEY_LEFT, KEY_ENTER, KEY_BACK};

static struct { int fd; char node[24], name[64]; unsigned has; } g_d[MAXD];
static int g_nd, g_off, g_grabbed;
static unsigned g_have_sent = ~0u;
static double g_scan_t = -99;

#define NBITS(x) ((((x) - 1) / (8 * sizeof(long))) + 1)
#define TEST(b, a) (((a)[(b) / (8 * sizeof(long))] >> ((b) % (8 * sizeof(long)))) & 1)

void keys_init(void) {
    const char *e = getenv("G3AR_KEYS");
    g_off = e && !atoi(e);
    const char *m = getenv("G3AR_KEYMAP");
    for (const char *p = m; p && *p;) { /* name=code,... */
        for (int k = 0; k < NK; k++) {
            size_t n = strlen(KN[k]);
            if (!strncmp(p, KN[k], n) && p[n] == '=') g_code[k] = atoi(p + n + 1);
        }
        p = strchr(p, ',');
        if (p) p++;
    }
    if (g_off) printf("keys: off (G3AR_KEYS=0)\n");
}

static void drop(int i, const char *why) {
    printf("keys: %s \"%s\" %s\n", g_d[i].node, g_d[i].name, why);
    close(g_d[i].fd);
    g_d[i] = g_d[--g_nd];
}

static void scan(void) {
    DIR *dir = opendir("/dev/input");
    if (!dir) return;
    struct dirent *e;
    while ((e = readdir(dir)) && g_nd < MAXD) {
        if (strncmp(e->d_name, "event", 5)) continue;
        int have = 0;
        for (int i = 0; i < g_nd; i++) have |= !strcmp(g_d[i].node, e->d_name);
        if (have) continue;
        char p[300];
        snprintf(p, sizeof(p), "/dev/input/%s", e->d_name);
        int fd = open(p, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        unsigned long kb[NBITS(KEY_MAX + 1)];
        memset(kb, 0, sizeof(kb));
        unsigned has = 0;
        if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(kb)), kb) >= 0)
            for (int k = 0; k < NK; k++)
                if (g_code[k] > 0 && g_code[k] <= KEY_MAX && TEST(g_code[k], kb)) has |= 1u << k;
        if (!has) { close(fd); continue; }
        g_d[g_nd].fd = fd, g_d[g_nd].has = has;
        snprintf(g_d[g_nd].node, sizeof(g_d[g_nd].node), "%s", e->d_name);
        g_d[g_nd].name[0] = 0;
        ioctl(fd, EVIOCGNAME(sizeof(g_d[g_nd].name)), g_d[g_nd].name);
        if (g_grabbed && ioctl(fd, EVIOCGRAB, 1)) printf("keys: grab %s: %s\n", e->d_name, strerror(errno));
        printf("keys: reading %s \"%s\" (", g_d[g_nd].node, g_d[g_nd].name);
        for (int k = 0; k < NK; k++)
            if (has >> k & 1) printf(" %s", KN[k]);
        printf(" )\n");
        g_nd++;
    }
    closedir(dir);
}

void keys_poll(double t, void (*cmd)(double t, const char *m)) {
    if (g_off) return;
    if (t - g_scan_t >= 2.0) {
        g_scan_t = t;
        scan();
        unsigned have = 0;
        for (int i = 0; i < g_nd; i++) have |= g_d[i].has;
        if (have != g_have_sent) { /* tell the core (and the recorder) which keys are present */
            char m[64] = "key have";
            for (int k = 0; k < NK; k++)
                if (have >> k & 1) strcat(m, " "), strcat(m, KN[k]);
            cmd(t, m);
            g_have_sent = have;
        }
    }
    for (int i = 0; i < g_nd; i++) {
        struct input_event ev[16];
        ssize_t r;
        while ((r = read(g_d[i].fd, ev, sizeof(ev))) > 0) {
            for (int j = 0; j < (int)(r / sizeof(ev[0])); j++) {
                if (ev[j].type != EV_KEY || ev[j].value == 2) continue; /* 2: autorepeat */
                for (int k = 0; k < NK; k++) {
                    if (ev[j].code != g_code[k] || !(g_d[i].has >> k & 1)) continue;
                    char m[32];
                    snprintf(m, sizeof(m), "key %s %d", KN[k], ev[j].value ? 1 : 0);
                    cmd(t, m);
                }
            }
        }
        if (r < 0 && errno != EAGAIN && errno != EINTR) { drop(i, "gone"); i--; }
    }
}

void keys_grab(int on) {
    if (g_off || on == g_grabbed) return;
    g_grabbed = on;
    for (int i = 0; i < g_nd; i++)
        if (ioctl(g_d[i].fd, EVIOCGRAB, on ? 1 : 0) && on) printf("keys: grab %s: %s\n", g_d[i].node, strerror(errno));
    printf("keys: %s\n", on ? "grabbed (menu open)" : "released");
}

void keys_close(void) {
    keys_grab(0);
    while (g_nd) close(g_d[--g_nd].fd);
}
