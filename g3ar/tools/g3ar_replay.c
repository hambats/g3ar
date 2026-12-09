/*
 * g3ar_replay: play a recorded g3ar flight (.g3r, from the goggles' flights/ folder) through the same
 * core on the PC: gates, passes, laps, ghost and centipede run exactly as in the goggles, at 50 frames
 * a second. Prints the core's log; --shot saves frames as PPM for looking at.
 *
 *   g3ar_replay flight.g3r [--course file] [--shot t1,t2,...] [--out dir] [--delay ms] [--status file]
 *
 * The course file starts empty (gates come from the recording's g0 lines and its drops); the default
 * is replay_course.txt next to the output. Build: tools/build_replay.ps1 (clang-cl).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/g3ar_core.h"

#define EARTH_R 6371000.0

static int g_beeps;
static void beep_log(int n) { g_beeps++; printf("  [beep x%d]\n", n); }

static void save_ppm(const char *path, const uint32_t *px) {
    FILE *f = fopen(path, "wb");
    if (!f) return;
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    unsigned char *row = malloc(W * 3);
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            uint32_t c = px[y * W + x];
            unsigned a = c >> 24, r = (c >> 16) & 255, g = (c >> 8) & 255, b = c & 255;
            /* over a mid-grey "sky", so the overlay can be judged */
            row[x * 3] = (unsigned char)((r * a + 90 * (255 - a)) / 255);
            row[x * 3 + 1] = (unsigned char)((g * a + 110 * (255 - a)) / 255);
            row[x * 3 + 2] = (unsigned char)((b * a + 130 * (255 - a)) / 255);
        }
        fwrite(row, 1, W * 3, f);
    }
    free(row);
    fclose(f);
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: g3ar_replay flight.g3r [--course f] [--shot t,..] [--out dir] [--delay ms]\n"); return 2; }
    const char *out = ".", *course = 0;
    double shots[64];
    int nshot = 0, ishot = 0;
    double delay = 0.08;
    for (int i = 2; i + 1 < argc; i += 2) {
        if (!strcmp(argv[i], "--out")) out = argv[i + 1];
        else if (!strcmp(argv[i], "--course")) course = argv[i + 1];
        else if (!strcmp(argv[i], "--delay")) delay = atof(argv[i + 1]) / 1000;
        else if (!strcmp(argv[i], "--status")) g_status_path = argv[i + 1];
        else if (!strcmp(argv[i], "--shot"))
            for (char *p = strtok(argv[i + 1], ","); p && nshot < 64; p = strtok(0, ",")) shots[nshot++] = atof(p);
    }
    static char cpath[400], bpath[420], cfgpath[420];
    snprintf(cpath, sizeof(cpath), "%s/%s", out, course ? course : "replay_course.txt");
    snprintf(bpath, sizeof(bpath), "%s.best", cpath);
    snprintf(cfgpath, sizeof(cfgpath), "%s.cfg", cpath);
    remove(cpath), remove(bpath), remove(cfgpath);
    FILE *in = fopen(argv[1], "r");
    if (!in) { perror(argv[1]); return 1; }
    core_beep = beep_log;
    g_rec = 0, g_rec_t0 = 0;
    float f = 814;
    char line[256];
    long pos0 = ftell(in);
    if (fgets(line, sizeof(line), in) && line[0] == '#') {
        char *p = strstr(line, " f ");
        if (p) f = (float)atof(p + 3);
    } else {
        fseek(in, pos0, SEEK_SET);
    }
    core_init(cpath, 0, 1, f, delay);
    core_set_origin(0, 0);

    uint32_t *px = malloc((size_t)W * H * 4);
    double tf = 0, last_log = 0;
    int have = 0, frames = 0;
    char ev[256];
    double te = 0;
    int done = 0;
    /* read one event ahead; draw frames every 20 ms up to each event's time */
    while (!done) {
        if (!fgets(ev, sizeof(ev), in)) { done = 1; te = tf + 1; }
        else if (ev[0] == '#' || ev[0] == '\n') continue;
        else if (!strncmp(ev, "g0 ", 3)) { /* a gate, no time: add it now */
            float n, e, h, hd, sz = 4;
            if (sscanf(ev, "g0 %f %f %f %f %f", &n, &e, &h, &hd, &sz) >= 4) core_add_gate_ned(n, e, h, hd, sz);
            continue;
        } else if (sscanf(ev, "%*s %lf", &te) != 1) continue;
        if (!have) { tf = te; have = 1; }
        while (tf + 0.02 <= te) {
            tf += 0.02;
            core_frame(tf, px);
            frames++;
            while (ishot < nshot && shots[ishot] <= tf) {
                char sp[440];
                snprintf(sp, sizeof(sp), "%s/shot_%07.2f.ppm", out, shots[ishot]);
                save_ppm(sp, px);
                printf("  [shot %s]\n", sp);
                ishot++;
            }
            if (tf - last_log >= 2.0) { printf("t %6.1f ", tf); core_log(tf, 50); core_status(tf); last_log = tf; }
        }
        if (done) break;
        char tag[8];
        sscanf(ev, "%7s", tag);
        if (!strcmp(tag, "G")) {
            float q[4];
            if (sscanf(ev, "G %lf %f %f %f %f", &te, &q[0], &q[1], &q[2], &q[3]) == 5) core_gimbal(te, q);
        } else if (!strcmp(tag, "F")) {
            float n, e, h, vn, ve, vd, hdg, pitch;
            int16_t v[7];
            if (sscanf(ev, "F %lf %f %f %f %f %f %f %f %f", &te, &n, &e, &h, &vn, &ve, &vd, &hdg, &pitch) == 9) {
                v[0] = (int16_t)lrintf(h * 10), v[1] = (int16_t)lrintf(vn * 10), v[2] = (int16_t)lrintf(ve * 10);
                v[3] = (int16_t)lrintf(vd * 10), v[4] = (int16_t)lrintf(pitch * 10), v[5] = 0, v[6] = (int16_t)lrintf(hdg * 10);
                double lat = n / EARTH_R, lon = e / EARTH_R;
                if (lat == 0 && lon == 0) lat = 1e-8; /* (0,0) means "no fix" to the core */
                core_fc(te, lat, lon, v);
            } else if (sscanf(ev, "F %lf nofix %f %f %f %f %f %f", &te, &h, &vn, &ve, &vd, &hdg, &pitch) == 7) {
                v[0] = (int16_t)lrintf(h * 10), v[1] = (int16_t)lrintf(vn * 10), v[2] = (int16_t)lrintf(ve * 10);
                v[3] = (int16_t)lrintf(vd * 10), v[4] = (int16_t)lrintf(pitch * 10), v[5] = 0, v[6] = (int16_t)lrintf(hdg * 10);
                core_fc(te, 0, 0, v);
            }
        } else if (!strcmp(tag, "H")) {
            float hn, he;
            if (sscanf(ev, "H %lf %f %f", &te, &hn, &he) == 3) core_home_ned(te, hn, he);
        } else if (!strcmp(tag, "M")) {
            char m[128];
            if (sscanf(ev, "M %lf %127[^\n]", &te, m) == 2) core_cmd(te, m);
        } else if (!strcmp(tag, "g0")) {
            float n, e, h, hd, sz = 4;
            if (sscanf(ev, "g0 %f %f %f %f %f", &n, &e, &h, &hd, &sz) >= 4) core_add_gate_ned(n, e, h, hd, sz);
        } /* B P L K: legacy button presses and goggles results, ignored/recomputed here */
    }
    printf("replay: %d frames, %.1f s, %d beeps\n", frames, tf, g_beeps);
    fclose(in);
    free(px);
    return 0;
}
