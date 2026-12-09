/*
 * g3ar core (see g3ar_core.h and g3ar.c for the telemetry sources and the frames).
 *
 * World frame: NED metres from the first GPS fix. Attitude = gimbal quaternion turned by a yaw offset
 * that is pulled slowly (YAW_TAU) towards the FC compass, so motion is smooth and gates stay on north.
 * The compass is unreliable near the ground (it swung 20 deg on the 2026-12-04 flight after landing):
 * before the first time airborne (AIR_M) the offset follows it so there is a reference; after that it
 * only learns while airborne and is held on the ground.
 * Horizontal position: the GPS fixes are blended with the FC velocity (POS_TAU), which takes out the
 * metre-scale jitter. The velocity axes (vgx/vgy = north/east) are checked against the GPS track while
 * moving; if they disagree, raw GPS is used.
 * Everything is drawn delay seconds in the past, interpolated between the 10 Hz samples.
 * Camera: equidistant fisheye r = f * theta (814 px/rad held through a pinning test).
 *
 * Course: square gates (default 4 m, configurable) in the course file (lat lon rad, height, heading deg,
 * size m); best lap and its ghost path in <course>.best (metres from gate 1, no coordinates). Any change
 * to the gates drops both. Settings (gate size, horizon, beeps, menu key) live in <course>.cfg.
 * Race: fly through the gates in order; a pass needs the drone to cross the gate's plane inside the
 * square plus PASS_SLACK (GPS error). Passing gate 1 starts a lap, coming back through gate 1 after
 * the others ends it. Centipede ("bugs"): CP_N segments circling a loop ahead of the drone; a segment
 * dies when the drone flies within CP_HIT of it, or when it is held in the centre crosshair for
 * CP_DWELL seconds. Killing a segment splits the chain, and the rear part turns round.
 * Menu: driven by the goggles' 5D joystick and Back button via "key" commands (push Left to open,
 * Up/Down to move, Left/Right to change values, OK to run, Back to close; auto-closes when idle).
 */
#define _USE_MATH_DEFINES
#include "g3ar_core.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "font5x7.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define NS 16            /* sample rings */
#define MAXG 32          /* gates */
#define GATE_HALF 2.0f   /* default: 4 m square (a course line can give its own size) */
#define MAX_TOP_M 61.0f  /* 200 ft */
#define YAW_TAU 5.0      /* s, compass pull on the gimbal yaw */
#define AIR_M 2.0f       /* m above take-off: airborne, the compass is trusted */
#define POS_TAU 2.0      /* s, GPS pull on the velocity-integrated position */
#define EARTH_R 6371000.0
#define PASS_SLACK 1.5f  /* m outside the square that still counts as through it */
#define MAXTRACK 6000    /* lap path samples at 10 Hz: 10 minutes */
#define CP_N 12          /* centipede segments */
#define CP_SP 2.5f       /* m between segments along the loop */
#define CP_R 12.0f       /* m, loop radius */
#define CP_SEG_R 1.0f    /* m, segment radius as drawn */
#define CP_HIT 3.0f      /* m, fly-through kill distance (segment + GPS slack) */
#define CP_DWELL 0.4f    /* s in the crosshair to kill */
#define CP_AIM 0.10f     /* rad (5.7 deg) crosshair cone: GPS, 10 Hz attitude and thumbs are coarse */
#define NDEB 160         /* debris particles */

FILE *g_rec;
double g_rec_t0;
const char *g_status_path;
void (*core_beep)(int n);
int g_fc_n, g_gim_n;
int g_beeps_on = 1;
int g_horizon = 1;
int g_home_on = 1;
double g_session_rem = -1.0;
double g_extend_s = 0.0;
int g_quit_req = 0;

static float wrapf(float a) {
    while (a > (float)M_PI) a -= 2 * (float)M_PI;
    while (a < -(float)M_PI) a += 2 * (float)M_PI;
    return a;
}
static void beep(int n) { if (g_beeps_on && core_beep) core_beep(n); }

/* ---------------- telemetry ---------------- */
typedef struct { double t; float q[4]; } qsample;
typedef struct { double t, lat, lon; float h, vn, ve, vd, hdg, pitch, n, e; } fsample; /* n e: filtered */
static qsample g_qs[NS];
static fsample g_fs[NS];
static int g_qn, g_qhead, g_fn, g_fhead;
static int g_have_origin, g_bench, g_posfilter = 1;
static double g_lat0, g_lon0, g_coslat0 = 1;
static double g_home_lat, g_home_lon;
static int g_home_ok, g_home_from_fc, g_home_manual, g_home_pending_rec, g_home_rec_set;
static float g_home_rec_n, g_home_rec_e;
static int g_have_off, g_been_air;
static float g_yaw_off;
static int g_vchk_n;
static float g_vchk_sum;
static float g_f = 814.f;
static double g_delay = 0.08;
static int g_warn60, g_warn30;

static void ned(double lat, double lon, float h, float p[3]) {
    p[0] = (float)((lat - g_lat0) * EARTH_R);
    p[1] = (float)((lon - g_lon0) * EARTH_R * g_coslat0);
    p[2] = -h;
}
static void ned_to_ll(const float p[3], double *lat, double *lon) {
    *lat = g_lat0 + p[0] / EARTH_R;
    *lon = g_lon0 + p[1] / (EARTH_R * g_coslat0);
}
static float quat_yaw(const float q[4]) {
    return atan2f(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}
static void quat_mat(const float q[4], float R[3][3]) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z);     R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);     R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);     R[2][1] = 2 * (y * z + w * x);     R[2][2] = 1 - 2 * (x * x + y * y);
}

/* ---------------- course & settings ---------------- */
typedef struct { double lat, lon; float h, hdg, half; } gate_t; /* half: half the side, m */
static gate_t g_gates[MAXG];
static int g_ng;
static const char *g_course;
static char g_best_path[300];
static char g_cfg_path[300];
static int g_cfg_loading;
static int g_gates_pending; /* course loaded before the origin: write to the recorder once it is known */
static const float GATE_SIZES[] = {4.0f, 6.0f, 8.0f, 10.0f};
#define NGATE_SIZES ((int)(sizeof(GATE_SIZES) / sizeof(GATE_SIZES[0])))
static float g_gate_size = 2.0f * GATE_HALF;

static void race_reset(int forget_best);
static void rec_gates(void);
static void cfg_load(void);
static void cfg_save(void);
static void core_exec(double t, const char *m);

static void course_load(void) {
    FILE *f = fopen(g_course, "r");
    g_ng = 0;
    if (!f) return;
    char line[160];
    while (g_ng < MAXG && fgets(line, sizeof(line), f)) {
        gate_t g;
        float size = 2 * GATE_HALF;
        if (line[0] == '#' || sscanf(line, "%lf %lf %f %f %f", &g.lat, &g.lon, &g.h, &g.hdg, &size) < 4) continue;
        g.half = size > 1 && size < 30 ? size / 2 : GATE_HALF;
        g.hdg *= (float)M_PI / 180;
        g_gates[g_ng++] = g;
    }
    fclose(f);
}
static void course_save(void) {
    FILE *f = fopen(g_course, "w");
    if (!f) { printf("cannot write %s\n", g_course); return; }
    fprintf(f, "# g3ar course: lat lon (rad) height_m (above take-off) heading_deg size_m\n");
    for (int i = 0; i < g_ng; i++)
        fprintf(f, "%.10f %.10f %.1f %.1f %.1f\n", g_gates[i].lat, g_gates[i].lon, g_gates[i].h, g_gates[i].hdg * 180 / M_PI,
                2 * g_gates[i].half);
    fclose(f);
}

/* ---------------- inputs ---------------- */
void core_init(const char *course_path, int bench, int posfilter, float f, double delay) {
    g_course = course_path;
    g_bench = bench;
    g_posfilter = posfilter;
    if (f > 0) g_f = f;
    g_delay = delay;
    if (course_path) {
        snprintf(g_best_path, sizeof(g_best_path), "%s.best", course_path);
        snprintf(g_cfg_path, sizeof(g_cfg_path), "%s.cfg", course_path);
        course_load();
        cfg_load();
    }
    g_gates_pending = g_ng > 0;
    race_reset(0);
}
void core_set_origin(double lat0, double lon0) {
    g_lat0 = lat0, g_lon0 = lon0, g_coslat0 = cos(lat0), g_have_origin = 1;
    if (!g_home_ok) g_home_lat = lat0, g_home_lon = lon0, g_home_ok = 1;
}
void core_add_gate_ned(float n, float e, float h, float hdg_deg, float size) {
    if (g_ng >= MAXG) return;
    float c[3] = {n, e, -h};
    gate_t g;
    ned_to_ll(c, &g.lat, &g.lon);
    g.h = h, g.hdg = hdg_deg * (float)M_PI / 180, g.half = size > 1 ? size / 2 : GATE_HALF;
    g_gates[g_ng++] = g;
    race_reset(0);
}

void core_gimbal(double t, const float q[4]) {
    g_qhead = (g_qhead + 1) % NS;
    g_qs[g_qhead].t = t;
    memcpy(g_qs[g_qhead].q, q, 16);
    if (g_qn < NS) g_qn++;
    g_gim_n++;
    if (g_rec) fprintf(g_rec, "G %.3f %.5f %.5f %.5f %.5f\n", t - g_rec_t0, q[0], q[1], q[2], q[3]);
}

void core_home(double t, double lat, double lon) {
    if (g_bench || g_home_manual) return;
    if (!isfinite(lat) || !isfinite(lon)) return;
    if (fabs(lat) < 1e-6 && fabs(lon) < 1e-6) return; /* no home point recorded yet */
    if (fabs(lat) > M_PI * 0.5 || fabs(lon) > M_PI) return;
    if (g_have_origin) {
        float p[3];
        ned(lat, lon, 0.0f, p);
        if (hypotf(p[0], p[1]) > 5000.0f) return; /* sanity guard against unexpected packet layout */
        g_home_lat = lat, g_home_lon = lon, g_home_ok = 1, g_home_from_fc = 1;
        if (!g_home_rec_set || hypotf(p[0] - g_home_rec_n, p[1] - g_home_rec_e) > 0.5f) {
            g_home_rec_n = p[0], g_home_rec_e = p[1], g_home_rec_set = 1;
            if (g_rec) fprintf(g_rec, "H %.3f %.2f %.2f\n", t - g_rec_t0, p[0], p[1]);
            printf("home: FC home point N %.1f E %.1f m\n", p[0], p[1]);
        }
    } else {
        g_home_lat = lat, g_home_lon = lon, g_home_ok = 1, g_home_from_fc = 1, g_home_pending_rec = 1;
    }
}

void core_home_ned(double t, float n, float e) {
    float c[3] = {n, e, 0.0f};
    ned_to_ll(c, &g_home_lat, &g_home_lon);
    g_home_ok = 1, g_home_from_fc = 1;
    (void)t;
}

void core_fc(double t, double lat, double lon, const int16_t v[7]) {
    g_fc_n++;
    float hdg = v[6] / 10.0f * (float)M_PI / 180, pitch = v[4] / 10.0f, hnow = v[0] / 10.0f;
    if (hnow > AIR_M) g_been_air = 1;
    /* compass pull on the gimbal yaw (skip near-vertical attitudes, where yaw is meaningless) */
    if (g_qn && fabsf(pitch) < 60 && (!g_been_air || hnow > AIR_M)) {
        float meas = wrapf(hdg - quat_yaw(g_qs[g_qhead].q));
        if (!g_have_off) g_yaw_off = meas, g_have_off = 1;
        else g_yaw_off = wrapf(g_yaw_off + (float)(1 - exp(-0.1 / YAW_TAU)) * wrapf(meas - g_yaw_off));
    }
    if (g_bench) lat = lon = 0; /* bench: always stand at a made-up origin, fix or not */
    else if (fabs(lat) < 1e-9 && fabs(lon) < 1e-9) {
        if (g_rec) fprintf(g_rec, "F %.3f nofix %.1f %.1f %.1f %.1f %.1f %.1f\n", t - g_rec_t0, hnow,
                           v[1] / 10.0, v[2] / 10.0, v[3] / 10.0, v[6] / 10.0, pitch);
        return; /* no GPS fix */
    }
    if (!g_have_origin) {
        g_lat0 = lat, g_lon0 = lon, g_coslat0 = cos(lat), g_have_origin = 1;
        if (!g_home_ok) g_home_lat = lat, g_home_lon = lon, g_home_ok = 1;
        else if (g_home_from_fc && g_home_pending_rec) {
            float hp[3];
            ned(g_home_lat, g_home_lon, 0.0f, hp);
            if (hypotf(hp[0], hp[1]) > 5000.0f) {
                g_home_lat = lat, g_home_lon = lon, g_home_from_fc = 0;
            } else {
                g_home_rec_n = hp[0], g_home_rec_e = hp[1], g_home_rec_set = 1;
                if (g_rec) fprintf(g_rec, "H %.3f %.2f %.2f\n", t - g_rec_t0, hp[0], hp[1]);
                printf("home: FC home point N %.1f E %.1f m\n", hp[0], hp[1]);
            }
            g_home_pending_rec = 0;
        }
    }
    if (g_gates_pending) { g_gates_pending = 0; rec_gates(); }
    g_fhead = (g_fhead + 1) % NS;
    fsample *f = &g_fs[g_fhead];
    f->t = t, f->lat = lat, f->lon = lon, f->h = hnow;
    f->vn = v[1] / 10.0f, f->ve = v[2] / 10.0f, f->vd = v[3] / 10.0f;
    f->hdg = hdg, f->pitch = pitch;
    float gp[3];
    ned(lat, lon, f->h, gp);
    if (g_rec) /* metres from the first fix, never coordinates */
        fprintf(g_rec, "F %.3f %.2f %.2f %.1f %.1f %.1f %.1f %.1f %.1f\n", t - g_rec_t0, gp[0], gp[1], hnow,
                f->vn, f->ve, f->vd, v[6] / 10.0, pitch);
    const fsample *pr = &g_fs[(g_fhead - 1 + NS) % NS];
    float dt = g_fn ? (float)(t - pr->t) : 0;
    if (!g_fn || dt <= 0 || dt > 1.0f) {
        f->n = gp[0], f->e = gp[1]; /* first fix or a gap: start on GPS */
    } else {
        /* check the velocity axes against the GPS track over ~1 s while moving */
        const fsample *old = &g_fs[(g_fhead - 10 + NS) % NS];
        if (g_fn >= 11 && t - old->t > 0.8 && t - old->t < 1.3 && g_vchk_n < 30) {
            float on[3];
            ned(old->lat, old->lon, old->h, on);
            float gn = (gp[0] - on[0]) / (float)(t - old->t), ge = (gp[1] - on[1]) / (float)(t - old->t);
            float gs = sqrtf(gn * gn + ge * ge), fs = sqrtf(f->vn * f->vn + f->ve * f->ve);
            if (gs > 2 && fs > 2 && gs < 2 * fs + 3) { /* skip GPS jumps */
                g_vchk_sum += (gn * f->vn + ge * f->ve) / (gs * fs);
                if (++g_vchk_n == 30) {
                    float m = g_vchk_sum / g_vchk_n;
                    printf("velocity check: mean cos %.2f over %d moving samples: %s\n", m, g_vchk_n,
                           m > 0.7f ? "FC velocity is north/east, blend stays on" : "axes disagree, raw GPS from now");
                    if (m <= 0.7f) g_posfilter = 0;
                }
            }
        }
        if (g_posfilter) {
            float k = (float)(1 - exp(-dt / POS_TAU));
            float pn = pr->n + 0.5f * (pr->vn + f->vn) * dt, pe = pr->e + 0.5f * (pr->ve + f->ve) * dt;
            f->n = pn + k * (gp[0] - pn), f->e = pe + k * (gp[1] - pe);
        } else {
            f->n = gp[0], f->e = gp[1];
        }
    }
    if (g_fn < NS) g_fn++;
}

static int attitude_at(double t, float q[4]) {
    if (!g_qn) return 0;
    const qsample *nw = &g_qs[g_qhead];
    if (t >= nw->t || g_qn == 1) { memcpy(q, nw->q, 16); return 1; }
    for (int k = 0; k < g_qn - 1; k++) {
        const qsample *b = &g_qs[(g_qhead - k + NS) % NS], *a = &g_qs[(g_qhead - k - 1 + NS) % NS];
        if (t >= a->t) {
            float u = (float)((t - a->t) / (b->t - a->t + 1e-9));
            float d = a->q[0] * b->q[0] + a->q[1] * b->q[1] + a->q[2] * b->q[2] + a->q[3] * b->q[3];
            float sgn = d < 0 ? -1.f : 1.f, m = 0;
            for (int i = 0; i < 4; i++) { q[i] = a->q[i] * (1 - u) + sgn * b->q[i] * u; m += q[i] * q[i]; }
            m = sqrtf(m);
            for (int i = 0; i < 4; i++) q[i] /= m;
            return 1;
        }
    }
    memcpy(q, g_qs[(g_qhead - g_qn + 1 + NS) % NS].q, 16);
    return 1;
}

static int position_at(double t, float p[3]) {
    if (!g_fn) return 0;
    const fsample *nw = &g_fs[g_fhead];
    if (t >= nw->t || g_fn == 1) {
        float dt = (float)fmin(t - nw->t, 0.2);
        if (dt < 0) dt = 0;
        p[0] = nw->n + nw->vn * dt, p[1] = nw->e + nw->ve * dt, p[2] = -nw->h + nw->vd * dt;
        return 1;
    }
    for (int k = 0; k < g_fn - 1; k++) {
        const fsample *b = &g_fs[(g_fhead - k + NS) % NS], *a = &g_fs[(g_fhead - k - 1 + NS) % NS];
        if (t >= a->t) {
            float u = (float)((t - a->t) / (b->t - a->t + 1e-9));
            p[0] = a->n + (b->n - a->n) * u, p[1] = a->e + (b->e - a->e) * u;
            p[2] = -(a->h + (b->h - a->h) * u);
            return 1;
        }
    }
    const fsample *o = &g_fs[(g_fhead - g_fn + 1 + NS) % NS];
    p[0] = o->n, p[1] = o->e, p[2] = -o->h;
    return 1;
}

/* ---------------- frame state ---------------- */
static float g_R[3][3]; /* camera (x forward, y right, z down) to world NED */
static float g_pos[3], g_prev[3];
static int g_pos_ok, g_prev_ok;
static uint32_t *g_px;

/* ---------------- race ---------------- */
static int g_next;            /* index of the gate to fly through next */
static int g_lap_on, g_laps, g_all_done;
static double g_lap_t0, g_last_lap, g_best;
static int g_flash_gate = -1;
static double g_flash_t, g_msg_t;
static char g_msg[48];
typedef struct { float t, p[3]; } tpt; /* p: metres from gate 1's centre */
static tpt *g_track, *g_ghost;
static int g_ntrack, g_nghost;
static double g_track_last;

static void gate_c(int i, float c[3]) { ned(g_gates[i].lat, g_gates[i].lon, g_gates[i].h, c); }

static void best_load(void) {
    g_best = 0, g_nghost = 0;
    FILE *f = fopen(g_best_path, "r");
    if (!f) return;
    char line[128];
    int ng = -1;
    if (fgets(line, sizeof(line), f) && sscanf(line, "best %lf gates %d", &g_best, &ng) == 2 && ng == g_ng) {
        while (g_nghost < MAXTRACK && fgets(line, sizeof(line), f)) {
            tpt *p = &g_ghost[g_nghost];
            if (sscanf(line, "%f %f %f %f", &p->t, &p->p[0], &p->p[1], &p->p[2]) == 4) g_nghost++;
        }
    } else {
        g_best = 0;
    }
    fclose(f);
}
static void best_save(void) {
    FILE *f = fopen(g_best_path, "w");
    if (!f) return;
    fprintf(f, "best %.2f gates %d\n", g_best, g_ng);
    for (int i = 0; i < g_ntrack; i++)
        fprintf(f, "%.2f %.2f %.2f %.2f\n", g_track[i].t, g_track[i].p[0], g_track[i].p[1], g_track[i].p[2]);
    fclose(f);
}

static void race_reset(int forget_best) {
    if (!g_track) g_track = calloc(MAXTRACK, sizeof(tpt)), g_ghost = calloc(MAXTRACK, sizeof(tpt));
    g_next = 0, g_lap_on = 0, g_laps = 0, g_all_done = 0, g_ntrack = 0, g_last_lap = 0;
    if (forget_best) { remove(g_best_path); g_best = 0, g_nghost = 0; }
    else best_load();
}

static void say(double t, const char *m) { snprintf(g_msg, sizeof(g_msg), "%s", m); g_msg_t = t; }

static void fmt_time(char *s, size_t n, double sec) {
    if (sec < 0) sec = 0;
    int m = (int)(sec / 60);
    snprintf(s, n, "%d:%04.1f", m, sec - 60 * m);
}

/* did the drone go through gate i between g_prev and g_pos? */
static int gate_crossed(int i) {
    float c[3];
    gate_c(i, c);
    float hd = g_gates[i].hdg, nr[3] = {cosf(hd), sinf(hd), 0}, rt[3] = {-sinf(hd), cosf(hd), 0};
    float a[3], b[3];
    for (int j = 0; j < 3; j++) a[j] = g_prev[j] - c[j], b[j] = g_pos[j] - c[j];
    float da = a[0] * nr[0] + a[1] * nr[1], db = b[0] * nr[0] + b[1] * nr[1];
    if ((da > 0) == (db > 0) || fabsf(da) > 6 || fabsf(db) > 6) return 0;
    float u = da / (da - db), x[3];
    for (int j = 0; j < 3; j++) x[j] = a[j] + (b[j] - a[j]) * u;
    float lat = x[0] * rt[0] + x[1] * rt[1], up = -x[2];
    float hf = g_gates[i].half;
    return fabsf(lat) < hf + PASS_SLACK && fabsf(up) < hf + PASS_SLACK;
}

static void race_step(double t) {
    if (!g_ng || !g_pos_ok || !g_prev_ok) return;
    char s[48], a[16], b[16];
    for (int i = 0; i < g_ng; i++) {
        if (!gate_crossed(i)) continue;
        if (i != g_next) continue; /* out of order: no credit */
        g_flash_gate = i, g_flash_t = t;
        if (i == 0) {
            if (g_lap_on && (g_ng == 1 || g_all_done)) {
                g_last_lap = t - g_lap_t0, g_laps++;
                int pb = g_best == 0 || g_last_lap < g_best;
                fmt_time(a, sizeof(a), g_last_lap);
                printf("lap %d: %s%s\n", g_laps, a, pb ? " (best)" : "");
                if (g_rec) fprintf(g_rec, "L %.3f %d %.2f %d\n", t - g_rec_t0, g_laps, g_last_lap, pb);
                if (pb) {
                    g_best = g_last_lap;
                    best_save();
                    memcpy(g_ghost, g_track, g_ntrack * sizeof(tpt)), g_nghost = g_ntrack;
                    snprintf(s, sizeof(s), "BEST LAP %s", a);
                    beep(3);
                } else {
                    fmt_time(b, sizeof(b), g_last_lap - g_best);
                    snprintf(s, sizeof(s), "LAP %s  +%s", a, b);
                    beep(2);
                }
                say(t, s);
            } else {
                beep(1);
                say(t, "GO");
            }
            g_lap_on = 1, g_lap_t0 = t, g_all_done = g_ng == 1, g_ntrack = 0, g_track_last = 0;
        } else {
            beep(1);
            if (i == g_ng - 1) g_all_done = 1;
        }
        if (g_rec) fprintf(g_rec, "P %.3f %d\n", t - g_rec_t0, i + 1);
        g_next = (i + 1) % g_ng;
        break;
    }
    if (g_lap_on && t - g_track_last >= 0.1 && g_ntrack < MAXTRACK) {
        float c[3];
        gate_c(0, c);
        tpt *p = &g_track[g_ntrack++];
        p->t = (float)(t - g_lap_t0);
        for (int j = 0; j < 3; j++) p->p[j] = g_pos[j] - c[j];
        g_track_last = t;
    }
}

/* place a gate `ahead` metres in front of the camera, level, facing away; 1 on success */
static int drop_gate(double t, float ahead, float size_m, const char *who) {
    if (!g_pos_ok || !g_have_origin) {
        printf("%s drop: no GPS position yet, not dropped\n", who);
        say(t, "NO GPS");
        return 0;
    }
    if (g_ng >= MAXG) {
        printf("%s drop: course full (%d)\n", who, MAXG);
        say(t, "COURSE FULL");
        return 0;
    }
    float fn = g_R[0][0], fe = g_R[1][0], fl = sqrtf(fn * fn + fe * fe);
    if (fl < 0.2f) {
        printf("%s drop: camera points straight up or down, not dropped\n", who);
        say(t, "LEVEL CAMERA");
        return 0;
    }
    fn /= fl, fe /= fl;
    float sz = size_m > 1.0f && size_m < 30.0f ? size_m : g_gate_size;
    float half = sz * 0.5f;
    float h = -g_pos[2];
    if (h < half) h = half;
    if (h + half > MAX_TOP_M) {
        printf("%s drop: gate top would be over %.0f m, not dropped\n", who, MAX_TOP_M);
        say(t, "TOO HIGH");
        return 0;
    }
    float c[3] = {g_pos[0] + ahead * fn, g_pos[1] + ahead * fe, -h};
    gate_t g;
    ned_to_ll(c, &g.lat, &g.lon);
    g.h = h;
    g.hdg = atan2f(fe, fn);
    g.half = half;
    g_gates[g_ng++] = g;
    course_save();
    race_reset(1);
    printf("%s drop: gate %d (%.0f m), %.0f m ahead, centre %.1f m up, heading %.0f deg\n", who, g_ng, sz, ahead, h,
           g.hdg * 180 / M_PI);
    char s[32];
    snprintf(s, sizeof(s), "GATE %d  %.0fM", g_ng, sz);
    say(t, s);
    beep(1);
    return 1;
}

static void undo_gate(double t) {
    if (g_ng <= 0) {
        printf("cmd undo: no gates\n");
        say(t, "NO GATES");
        return;
    }
    int removed = g_ng--;
    course_save();
    race_reset(1);
    printf("cmd undo: removed gate %d (%d left)\n", removed, g_ng);
    char s[32];
    snprintf(s, sizeof(s), "UNDO GATE %d", removed);
    say(t, s);
    beep(1);
}

static void rec_gates(void) {
    if (!g_rec) return;
    for (int i = 0; i < g_ng; i++) {
        float c[3];
        gate_c(i, c);
        fprintf(g_rec, "g0 %.2f %.2f %.1f %.1f %.1f\n", c[0], c[1], g_gates[i].h, g_gates[i].hdg * 180 / M_PI, 2 * g_gates[i].half);
    }
}

/* ---------------- centipede ---------------- */
typedef struct { float s, dwell; int dir, alive; } seg_t;
static seg_t g_seg[CP_N];
static int g_cp_on, g_cp_kills;
static float g_cp_c[3], g_cp_h0;
static double g_cp_t0, g_cp_last;
typedef struct { float p[3], v[3], life; uint32_t col; } deb_t;
static deb_t g_deb[NDEB];

static void cp_pos(float s, float p[3]) {
    float th = s / CP_R;
    p[0] = g_cp_c[0] + CP_R * cosf(th);
    p[1] = g_cp_c[1] + CP_R * sinf(th);
    p[2] = -(g_cp_h0 + 1.5f * sinf(3 * th)); /* bobs up and down 1.5 m, three times a lap */
}

static void cp_spawn(double t) {
    if (!g_pos_ok) {
        printf("bugs: no GPS position yet\n");
        say(t, "NO GPS");
        return;
    }
    float fn = g_R[0][0], fe = g_R[1][0], fl = sqrtf(fn * fn + fe * fe);
    if (fl < 0.2f) fn = 1, fe = 0, fl = 1;
    fn /= fl, fe /= fl;
    float dist = CP_R + 15; /* loop's near edge 15 m ahead */
    g_cp_c[0] = g_pos[0] + dist * fn, g_cp_c[1] = g_pos[1] + dist * fe;
    float h = -g_pos[2];
    g_cp_h0 = h < 8 ? 8 : h > 45 ? 45 : h; /* top of the bob stays under 61 m */
    float s0 = atan2f(-fe, -fn) * CP_R;    /* head starts at the point nearest the drone */
    for (int i = 0; i < CP_N; i++) g_seg[i].s = s0 - i * CP_SP, g_seg[i].dir = 1, g_seg[i].alive = 1, g_seg[i].dwell = 0;
    g_cp_on = 1, g_cp_kills = 0, g_cp_t0 = t, g_cp_last = t;
    printf("bugs: centipede of %d, loop %.0f m across, %.0f m up\n", CP_N, 2 * CP_R, g_cp_h0);
    say(t, "BUGS");
    beep(1);
    if (g_rec) fprintf(g_rec, "K %.3f spawn\n", t - g_rec_t0);
}

static void cp_clear(double t) {
    g_cp_on = 0;
    for (int i = 0; i < CP_N; i++) g_seg[i].alive = 0, g_seg[i].dwell = 0;
    printf("bugs: off\n");
    say(t, "BUGS OFF");
}

static void cp_kill(double t, int i, const char *how) {
    float p[3];
    cp_pos(g_seg[i].s, p);
    g_seg[i].alive = 0;
    g_cp_kills++;
    for (int k = 0, n = 0; k < NDEB && n < 14; k++) {
        if (g_deb[k].life > 0) continue;
        deb_t *d = &g_deb[k];
        memcpy(d->p, p, 12);
        for (int j = 0; j < 3; j++) d->v[j] = ((rand() % 2001) / 1000.0f - 1) * 6;
        d->v[2] -= 3; /* up a little */
        d->life = 1.2f + (rand() % 100) / 200.0f;
        d->col = n % 3 ? 0xFFFF8C10u : 0xFFFFE040u;
        n++;
    }
    /* the rest of this chain behind the dead segment turns round and becomes its own centipede */
    int d0 = g_seg[i].dir;
    if (d0 > 0) for (int j = i + 1; j < CP_N && g_seg[j].alive; j++) g_seg[j].dir = -d0;
    else for (int j = i - 1; j >= 0 && g_seg[j].alive; j--) g_seg[j].dir = -d0;
    printf("bugs: segment %d down (%s), %d left\n", i + 1, how, CP_N - g_cp_kills);
    if (g_rec) fprintf(g_rec, "K %.3f %d %s\n", t - g_rec_t0, i + 1, how);
    if (g_cp_kills == CP_N) {
        char s[32], a[16];
        fmt_time(a, sizeof(a), t - g_cp_t0);
        snprintf(s, sizeof(s), "BUGS CLEAR %s", a);
        printf("bugs: all down in %s\n", a);
        say(t, s);
        beep(3);
        g_cp_on = 0;
    } else {
        beep(1);
    }
}

static void cp_step(double t) {
    float dt = (float)(t - g_cp_last);
    g_cp_last = t;
    if (dt > 0.2f) dt = 0.2f;
    for (int k = 0; k < NDEB; k++) {
        deb_t *d = &g_deb[k];
        if (d->life <= 0) continue;
        d->v[2] += 9.8f * dt;
        for (int j = 0; j < 3; j++) d->p[j] += d->v[j] * dt;
        d->life -= dt;
    }
    if (!g_cp_on) return;
    float speed = 3.0f + 0.25f * g_cp_kills;
    for (int i = 0; i < CP_N; i++) if (g_seg[i].alive) g_seg[i].s += g_seg[i].dir * speed * dt;
    if (!g_pos_ok) return;
    /* fly-through */
    for (int i = 0; i < CP_N; i++) {
        if (!g_seg[i].alive) continue;
        float p[3];
        cp_pos(g_seg[i].s, p);
        float dx = p[0] - g_pos[0], dy = p[1] - g_pos[1], dz = p[2] - g_pos[2];
        if (dx * dx + dy * dy + dz * dz < CP_HIT * CP_HIT) { cp_kill(t, i, "rammed"); return; }
    }
    /* crosshair: the segment nearest the screen centre inside the cone and 60 m */
    int best = -1;
    float bang = CP_AIM;
    for (int i = 0; i < CP_N; i++) {
        if (!g_seg[i].alive) continue;
        float p[3];
        cp_pos(g_seg[i].s, p);
        float v[3] = {p[0] - g_pos[0], p[1] - g_pos[1], p[2] - g_pos[2]};
        float d = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (d > 60 || d < 0.1f) continue;
        float fx = (g_R[0][0] * v[0] + g_R[1][0] * v[1] + g_R[2][0] * v[2]) / d;
        float ang = acosf(fx > 1 ? 1 : fx < -1 ? -1 : fx);
        if (ang < bang) bang = ang, best = i;
    }
    for (int i = 0; i < CP_N; i++) {
        if (i == best) {
            if ((g_seg[i].dwell += dt) >= CP_DWELL) { cp_kill(t, i, "aimed"); return; }
        } else {
            g_seg[i].dwell = 0;
        }
    }
}

/* ---------------- drawing ---------------- */
static void rect(int x, int y, int w, int h, uint32_t c) {
    int x0 = x < 0 ? 0 : x, y0 = y < 0 ? 0 : y;
    int x1 = x + w > W ? W : x + w, y1 = y + h > H ? H : y + h;
    for (int yy = y0; yy < y1; yy++)
        for (int xx = x0; xx < x1; xx++) g_px[yy * W + xx] = c;
}
static void box(int x, int y, int w, int h, int b, uint32_t c) {
    rect(x, y, w, b, c);
    rect(x, y + h - b, w, b, c);
    rect(x, y, b, h, c);
    rect(x + w - b, y, b, h, c);
}
static void dot(int x, int y, int th, uint32_t c) {
    for (int j = -th / 2; j <= th / 2; j++) {
        int yy = y + j;
        if (yy < 0 || yy >= H) continue;
        for (int i = -th / 2; i <= th / 2; i++) {
            int xx = x + i;
            if (xx >= 0 && xx < W) g_px[yy * W + xx] = c;
        }
    }
}
static void line(int x0, int y0, int x1, int y1, int th, uint32_t c) {
    int dx = abs(x1 - x0), dy = -abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, e = dx + dy;
    if (dx > 3 * W || -dy > 3 * H) return;
    for (;;) {
        dot(x0, y0, th, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * e;
        if (e2 >= dy) { e += dy; x0 += sx; }
        if (e2 <= dx) { e += dx; y0 += sy; }
    }
}
static void disc(int cx, int cy, int r, uint32_t c) {
    if (r < 1) r = 1;
    for (int y = -r; y <= r; y++) {
        int yy = cy + y;
        if (yy < 0 || yy >= H) continue;
        int hw = (int)sqrtf((float)(r * r - y * y));
        int x0 = cx - hw < 0 ? 0 : cx - hw, x1 = cx + hw >= W ? W - 1 : cx + hw;
        for (int x = x0; x <= x1; x++) g_px[yy * W + x] = c;
    }
}
static void tri(float ax, float ay, float bx, float by, float cx, float cy, uint32_t c) {
    int x0 = (int)fminf(ax, fminf(bx, cx)), x1 = (int)fmaxf(ax, fmaxf(bx, cx));
    int y0 = (int)fminf(ay, fminf(by, cy)), y1 = (int)fmaxf(ay, fmaxf(by, cy));
    float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    if (fabsf(area) < 1) return;
    for (int y = y0 < 0 ? 0 : y0; y <= y1 && y < H; y++)
        for (int x = x0 < 0 ? 0 : x0; x <= x1 && x < W; x++) {
            float w0 = ((bx - x) * (cy - y) - (by - y) * (cx - x)) / area;
            float w1 = ((cx - x) * (ay - y) - (cy - y) * (ax - x)) / area;
            if (w0 >= 0 && w1 >= 0 && w0 + w1 <= 1) g_px[y * W + x] = c;
        }
}
static void text(int x, int y, int sc, uint32_t c, const char *s) {
    for (int pass = 0; pass < 2; pass++) { /* dark shadow first, so it reads over sky and ground */
        int ox = pass ? 0 : sc / 2 + 1, oy = ox;
        uint32_t col = pass ? c : 0xC0000000u;
        int cx = x;
        for (const char *p = s; *p; p++, cx += 6 * sc) {
            const unsigned char *g = font_glyph(*p);
            if (!g) continue;
            for (int r = 0; r < 7; r++)
                for (int k = 0; k < 5; k++)
                    if (g[r] & (0x10 >> k))
                        for (int yy = 0; yy < sc; yy++) {
                            int py = y + oy + r * sc + yy;
                            if (py < 0 || py >= H) continue;
                            for (int xx = 0; xx < sc; xx++) {
                                int pxx = cx + ox + k * sc + xx;
                                if (pxx >= 0 && pxx < W) g_px[py * W + pxx] = col;
                            }
                        }
        }
    }
}
static int text_w(int sc, const char *s) { return (int)strlen(s) * 6 * sc - sc; }

/* world vector from the camera (NED) -> camera frame */
static void to_cam(const float vw[3], float b[3]) {
    for (int i = 0; i < 3; i++) b[i] = g_R[0][i] * vw[0] + g_R[1][i] * vw[1] + g_R[2][i] * vw[2];
}
/* world vector (NED, from the camera) -> screen; 0 if outside the lens' 160 deg field */
static int project(const float vw[3], int *u, int *v) {
    float b[3];
    to_cam(vw, b);
    float rr = sqrtf(b[1] * b[1] + b[2] * b[2]);
    float th = atan2f(rr, b[0]);
    if (th > 1.40f) return 0;
    float k = rr > 1e-6f ? g_f * th / rr : 0;
    *u = (int)lrintf(W / 2 + k * b[1]);
    *v = (int)lrintf(H / 2 + k * b[2]);
    return 1;
}
static void seg3(const float a[3], const float b[3], int th, uint32_t c) {
    int pu = 0, pv = 0, pok = 0;
    for (int i = 0; i <= 16; i++) {
        float t = i / 16.f, p[3] = {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t};
        int u, v, ok = project(p, &u, &v);
        if (ok && pok) line(pu, pv, u, v, th, c);
        pu = u, pv = v, pok = ok;
    }
}

/* arrow at the screen edge pointing at a world point that is off screen; nothing if it is in view */
static void edge_arrow(const float vw[3], uint32_t c) {
    int u, v;
    if (project(vw, &u, &v) && u > 80 && u < W - 80 && v > 80 && v < H - 80) return;
    float b[3];
    to_cam(vw, b);
    float a = (fabsf(b[1]) + fabsf(b[2]) < 1e-3f) ? (float)M_PI / 2 : atan2f(b[2], b[1]);
    float ca = cosf(a), sa = sinf(a);
    float tx = W / 2 + ca * 820, ty = H / 2 + sa * 420; /* tip on an ellipse near the edges */
    float bx = tx - ca * 70, by = ty - sa * 70, px = -sa * 38, py = ca * 38;
    tri(tx, ty, bx + px, by + py, bx - px, by - py, c);
}

static void draw_gates(double t, int *next_dist_m) {
    *next_dist_m = -1;
    for (int gi = 0; gi < g_ng; gi++) {
        float c[3];
        gate_c(gi, c);
        for (int j = 0; j < 3; j++) c[j] -= g_pos[j];
        float dist = sqrtf(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
        if (gi == g_next) *next_dist_m = (int)lrintf(dist);
        if (dist > 400) continue;
        int is_next = gi == g_next, is_after = g_ng > 2 && gi == (g_next + 1) % g_ng;
        int flash = gi == g_flash_gate && t - g_flash_t < 0.35;
        uint32_t col = flash ? 0xFFFFFFFFu : is_next ? 0xFF00FF40u : is_after ? 0xB000D838u : 0x6000B030u;
        int th = dist < 10 ? 11 : dist < 40 ? 9 : 6;
        if (!is_next && !flash) th = th * 2 / 3;
        float hd = g_gates[gi].hdg, hf = g_gates[gi].half, r[3] = {-sinf(hd), cosf(hd), 0}, k[4][3];
        int sg[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 3; j++) k[i][j] = c[j] + sg[i][0] * hf * r[j] + (j == 2 ? sg[i][1] * hf : 0);
        for (int i = 0; i < 4; i++) seg3(k[i], k[(i + 1) % 4], th, col);
        /* number above the gate */
        float top[3] = {c[0], c[1], c[2] - hf - 0.8f};
        int u, v;
        if (dist > 3 && project(top, &u, &v)) {
            char s[4];
            snprintf(s, sizeof(s), "%d", gi + 1);
            int sc = dist < 15 ? 6 : dist < 50 ? 4 : 3;
            text(u - text_w(sc, s) / 2, v - 7 * sc, sc, is_next ? 0xFFFFFFFFu : 0xA0E0E0E0u, s);
        }
    }
    if (g_ng && g_next < g_ng) {
        float c[3];
        gate_c(g_next, c);
        for (int j = 0; j < 3; j++) c[j] -= g_pos[j];
        edge_arrow(c, 0xE000FF40u);
    }
}

static void draw_ghost(double t) {
    if (!g_lap_on || g_nghost < 2 || !g_ng) return;
    float tau = (float)(t - g_lap_t0), c0[3];
    gate_c(0, c0);
    int k = 0;
    while (k + 1 < g_nghost && g_ghost[k + 1].t < tau) k++;
    if (k + 1 >= g_nghost) return; /* the ghost has finished */
    float u = (tau - g_ghost[k].t) / (g_ghost[k + 1].t - g_ghost[k].t + 1e-6f);
    if (u < 0) u = 0;
    float p[3];
    for (int j = 0; j < 3; j++) p[j] = c0[j] + g_ghost[k].p[j] + (g_ghost[k + 1].p[j] - g_ghost[k].p[j]) * u - g_pos[j];
    /* a trail of the last 1.5 s, then the ghost itself */
    int pu = 0, pv = 0, pok = 0;
    for (int i = k - 15 < 0 ? 0 : k - 15; i <= k; i++) {
        float q[3];
        for (int j = 0; j < 3; j++) q[j] = c0[j] + g_ghost[i].p[j] - g_pos[j];
        int uu, vv, ok = project(q, &uu, &vv);
        if (ok && pok) line(pu, pv, uu, vv, 4, 0x70C060FFu);
        pu = uu, pv = vv, pok = ok;
    }
    int gu, gv;
    float d = sqrtf(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
    if (project(p, &gu, &gv)) {
        int r = (int)(g_f * atanf(0.6f / (d > 0.3f ? d : 0.3f)));
        disc(gu, gv, r < 12 ? 12 : r > 120 ? 120 : r, 0xC0E040FFu);
    }
}

static void draw_bugs(void) {
    for (int k = 0; k < NDEB; k++) {
        const deb_t *d = &g_deb[k];
        if (d->life <= 0) continue;
        float v[3] = {d->p[0] - g_pos[0], d->p[1] - g_pos[1], d->p[2] - g_pos[2]};
        int u, w;
        if (project(v, &u, &w)) dot(u, w, 7, d->col);
    }
    if (!g_cp_on) return;
    /* far ones first, so near segments draw on top */
    int order[CP_N];
    float dist[CP_N];
    for (int i = 0; i < CP_N; i++) {
        float p[3];
        cp_pos(g_seg[i].s, p);
        float dx = p[0] - g_pos[0], dy = p[1] - g_pos[1], dz = p[2] - g_pos[2];
        dist[i] = sqrtf(dx * dx + dy * dy + dz * dz), order[i] = i;
    }
    for (int i = 1; i < CP_N; i++)
        for (int j = i; j > 0 && dist[order[j]] > dist[order[j - 1]]; j--) {
            int tmp = order[j]; order[j] = order[j - 1]; order[j - 1] = tmp;
        }
    for (int oi = 0; oi < CP_N; oi++) {
        int i = order[oi];
        if (!g_seg[i].alive) continue;
        float p[3];
        cp_pos(g_seg[i].s, p);
        float v[3] = {p[0] - g_pos[0], p[1] - g_pos[1], p[2] - g_pos[2]};
        int u, w;
        if (!project(v, &u, &w)) continue;
        int r = (int)(g_f * atanf(CP_SEG_R / (dist[i] > 0.5f ? dist[i] : 0.5f)));
        if (r < 4) r = 4;
        if (r > 200) r = 200;
        /* head = the leading end of its chain */
        int nb = g_seg[i].dir > 0 ? i - 1 : i + 1;
        int head = nb < 0 || nb >= CP_N || !g_seg[nb].alive;
        int aimed = g_seg[i].dwell > 0;
        /* see-through, so a bug never hides a real tree or wire */
        disc(u, w, r + 3, 0xA0301000u);
        disc(u, w, r, aimed ? 0xC0FFFF60u : head ? 0xB0E02010u : 0xA0F08020u);
        if (head) { dot(u - r / 3, w - r / 3, r / 4 + 2, 0xFF000000u); dot(u + r / 3, w - r / 3, r / 4 + 2, 0xFF000000u); }
        else { line(u - r, w + r / 2, u - r - r / 2, w + r, r / 6 + 2, 0xE0301000u); line(u + r, w + r / 2, u + r + r / 2, w + r, r / 6 + 2, 0xE0301000u); }
    }
    /* crosshair */
    int cx = W / 2, cy = H / 2;
    line(cx - 40, cy, cx - 14, cy, 3, 0xC0FFFFFFu), line(cx + 14, cy, cx + 40, cy, 3, 0xC0FFFFFFu);
    line(cx, cy - 40, cx, cy - 14, 3, 0xC0FFFFFFu), line(cx, cy + 14, cx, cy + 40, 3, 0xC0FFFFFFu);
    /* arrow to the nearest live segment when none is on screen */
    int nearest = -1;
    for (int i = 0; i < CP_N; i++)
        if (g_seg[i].alive && (nearest < 0 || dist[i] < dist[nearest])) nearest = i;
    if (nearest >= 0) {
        float p[3];
        cp_pos(g_seg[nearest].s, p);
        float v[3] = {p[0] - g_pos[0], p[1] - g_pos[1], p[2] - g_pos[2]};
        edge_arrow(v, 0xE0F08020u);
    }
}

/* AR Home Point: replaces DJI's dji_arhome on plane 6 so the pilot keeps a 3D home marker in flight. */
static void draw_home(void) {
    if (!g_home_on || !g_home_ok || !g_have_origin) return;
    float hc[3];
    ned(g_home_lat, g_home_lon, 0.0f, hc);
    float rel[3] = {hc[0] - g_pos[0], hc[1] - g_pos[1], hc[2] - g_pos[2]};
    float hdist = sqrtf(rel[0] * rel[0] + rel[1] * rel[1]);
    float dist = sqrtf(rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2]);
    uint32_t cyan = 0xE030E8FFu;

    /* 1.5 m radius landing pad ring on the ground + centre cross when close */
    if (dist < 300.0f) {
        const int segs = 20;
        int pu = 0, pv = 0, pok = 0;
        int th = dist < 40.0f ? 4 : 3;
        for (int i = 0; i <= segs; i++) {
            float a = (float)i * 2.0f * (float)M_PI / segs;
            float p[3] = {rel[0] + 1.5f * cosf(a), rel[1] + 1.5f * sinf(a), rel[2]};
            int u, v, ok = project(p, &u, &v);
            if (ok && pok) line(pu, pv, u, v, th, 0xB030E8FFu);
            pu = u, pv = v, pok = ok;
        }
        if (dist < 80.0f) {
            float a0[3] = {rel[0] - 0.6f, rel[1], rel[2]}, a1[3] = {rel[0] + 0.6f, rel[1], rel[2]};
            float b0[3] = {rel[0], rel[1] - 0.6f, rel[2]}, b1[3] = {rel[0], rel[1] + 0.6f, rel[2]};
            seg3(a0, a1, 3, 0x9030E8FFu);
            seg3(b0, b1, 3, 0x9030E8FFu);
        }
    }

    /* vertical pin from pad to floating H beacon (2.5 m above take-off elevation) */
    float top[3] = {rel[0], rel[1], rel[2] - 2.5f};
    if (dist < 400.0f) seg3(rel, top, 3, 0xA030E8FFu);

    int u = 0, v = 0;
    int in_fov = project(top, &u, &v);
    if (in_fov && u > -40 && u < W + 40 && v > -40 && v < H + 40) {
        int close = dist < 80.0f;
        int r = close ? 26 : 22;
        int sc = close ? 4 : 3;
        disc(u, v, r + 3, cyan);
        disc(u, v, r, 0xC8081C24u);
        text(u - text_w(sc, "H") / 2, v - 7 * sc / 2, sc, 0xFFFFFFFFu, "H");
        char ds[16];
        if (hdist < 3.0f) snprintf(ds, sizeof(ds), "HOME");
        else if (hdist >= 1000.0f) snprintf(ds, sizeof(ds), "%.1f KM", hdist / 1000.0f);
        else snprintf(ds, sizeof(ds), "%d M", (int)lrintf(hdist));
        text(u - text_w(3, ds) / 2, v - r - 29, 3, cyan, ds);
    }

    /* compact off-screen edge indicator when Home is out of view and > 15 m away */
    if (hdist > 15.0f && !(in_fov && u > 80 && u < W - 80 && v > 80 && v < H - 80)) {
        float b[3];
        to_cam(top, b);
        float a = (fabsf(b[1]) + fabsf(b[2]) < 1e-3f) ? (float)M_PI / 2 : atan2f(b[2], b[1]);
        float ca = cosf(a), sa = sinf(a);
        float tx = W / 2 + ca * 845, ty = H / 2 + sa * 440;
        float bx = tx - ca * 28, by = ty - sa * 28, px = -sa * 16, py = ca * 16;
        tri(tx, ty, bx + px, by + py, bx - px, by - py, cyan);
        int hu = (int)lrintf(bx - ca * 22), hv = (int)lrintf(by - sa * 22);
        disc(hu, hv, 18, cyan);
        disc(hu, hv, 15, 0xC8081C24u);
        text(hu - text_w(2, "H") / 2, hv - 7, 2, 0xFFFFFFFFu, "H");
    }
}

/* ---------------- 5-way menu & settings ---------------- */
enum { K_UP, K_DOWN, K_LEFT, K_RIGHT, K_OK, K_BACK, NKEY };
static const char *const KEYN[NKEY] = {"up", "down", "left", "right", "ok", "back"};

#define MENU_IDLE_S 10.0 /* auto-close if untouched, so the menu never lingers in flight */
#define MENU_LONG_S 0.5  /* two-key fallback: hold OK this long to select */

enum {
    MI_DROP_HERE,
    MI_DROP_15,
    MI_UNDO,
    MI_SIZE,
    MI_BUGS,
    MI_RESET_LAP,
    MI_CLEAR,
    MI_HOME,
    MI_HORIZON,
    MI_BEEPS,
    MI_EXTEND,
    MI_STOP,
    MI_EXIT,
    MI_COUNT
};
static const char *const MI_LABEL[MI_COUNT] = {
    "DROP HERE", "DROP 15 M", "UNDO GATE", "GATE SIZE", "BUGS",       "RESET LAP",
    "CLEAR GATES", "AR HOME", "HORIZON",   "BEEPS",     "EXTEND +5M", "STOP AR",
    "EXIT MENU",
};

static int g_menu_open, g_menu_cur, g_menu_conf = -1;
static double g_menu_conf_t = -99, g_menu_act_t = -99;
static int g_key_down[NKEY];
static double g_key_t[NKEY];
static int g_have_dirs;
static int g_menukey = K_LEFT; /* left push on Goggles 3 5D: DJI's live view leaves it unused */
static double g_hold_s = 1.0;

static void cfg_save(void) {
    if (g_cfg_loading || !g_cfg_path[0]) return;
    FILE *f = fopen(g_cfg_path, "w");
    if (!f) return;
    fprintf(f, "# g3ar settings\n");
    fprintf(f, "size %.0f\n", g_gate_size);
    fprintf(f, "home %d\n", g_home_on);
    fprintf(f, "horizon %d\n", g_horizon);
    fprintf(f, "beeps %d\n", g_beeps_on);
    fprintf(f, "set menukey %s\n", KEYN[g_menukey]);
    fprintf(f, "set hold %.1f\n", g_hold_s);
    fclose(f);
}

static void cfg_load(void) {
    if (!g_cfg_path[0]) return;
    FILE *f = fopen(g_cfg_path, "r");
    if (!f) return;
    g_cfg_loading = 1;
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        size_t l = strlen(line);
        while (l && (line[l - 1] == '\n' || line[l - 1] == '\r')) line[--l] = 0;
        if (!l || line[0] == '#') continue;
        core_exec(0, line);
    }
    g_cfg_loading = 0;
    g_msg[0] = 0;
    fclose(f);
}

static int key_of(const char *s, size_t n) {
    for (int k = 0; k < NKEY; k++)
        if (strlen(KEYN[k]) == n && !strncmp(s, KEYN[k], n)) return k;
    return -1;
}
static const char *next_word(const char *s, size_t *n) {
    while (*s == ' ') s++;
    *n = 0;
    while (s[*n] && s[*n] != ' ') (*n)++;
    return s;
}

static void menu_open(double t) {
    g_menu_open = 1, g_menu_cur = 0, g_menu_conf = -1, g_menu_act_t = t;
}
static void menu_close(void) {
    g_menu_open = 0, g_menu_conf = -1;
}

static int menu_is_value(int idx) {
    return idx == MI_SIZE || idx == MI_HOME || idx == MI_HORIZON || idx == MI_BEEPS;
}
static int menu_needs_confirm(int idx) {
    return idx == MI_CLEAR || idx == MI_STOP;
}

static void menu_change(double t, int dir) {
    g_menu_act_t = t;
    if (g_menu_cur == MI_SIZE) core_exec(t, dir < 0 ? "size -" : "size +");
    else if (g_menu_cur == MI_HOME) core_exec(t, "home");
    else if (g_menu_cur == MI_HORIZON) core_exec(t, "horizon");
    else if (g_menu_cur == MI_BEEPS) core_exec(t, "beeps");
}

static void menu_activate(double t) {
    g_menu_act_t = t;
    if (g_menu_cur == MI_EXIT) { menu_close(); return; }
    if (menu_is_value(g_menu_cur)) { menu_change(t, 1); return; }
    if (menu_needs_confirm(g_menu_cur) && !(g_menu_conf == g_menu_cur && t - g_menu_conf_t < 3.0)) {
        g_menu_conf = g_menu_cur, g_menu_conf_t = t;
        return;
    }
    g_menu_conf = -1;
    switch (g_menu_cur) {
    case MI_DROP_HERE: core_exec(t, "drop 0"); menu_close(); break;
    case MI_DROP_15:   core_exec(t, "drop 15"); menu_close(); break;
    case MI_UNDO:      core_exec(t, "undo"); break;
    case MI_BUGS:      core_exec(t, "bugs"); menu_close(); break;
    case MI_RESET_LAP: core_exec(t, "race"); menu_close(); break;
    case MI_CLEAR:     core_exec(t, "clear"); menu_close(); break;
    case MI_EXTEND:    core_exec(t, "extend 300"); break;
    case MI_STOP:      core_exec(t, "stop"); menu_close(); break;
    default: break;
    }
}

static void menu_key(double t, int k, int down) {
    if (down) {
        if (g_key_down[k]) return;
        g_key_down[k] = 1, g_key_t[k] = t;
        if (k == K_UP || k == K_DOWN || k == K_LEFT || k == K_RIGHT) g_have_dirs = 1;
        if (!g_menu_open) {
            if (k == g_menukey && k == K_LEFT) menu_open(t);
            return;
        }
        g_menu_act_t = t;
        if (g_have_dirs) {
            if (k == K_UP) { g_menu_cur = (g_menu_cur + MI_COUNT - 1) % MI_COUNT; g_menu_conf = -1; }
            else if (k == K_DOWN) { g_menu_cur = (g_menu_cur + 1) % MI_COUNT; g_menu_conf = -1; }
            else if (k == K_LEFT) menu_change(t, -1);
            else if (k == K_RIGHT) menu_change(t, 1);
        }
        return;
    }
    if (!g_key_down[k]) return;
    g_key_down[k] = 0;
    double held = t - g_key_t[k];
    if (!g_menu_open) {
        if (k == g_menukey && k != K_LEFT && held >= g_hold_s) menu_open(t);
        return;
    }
    g_menu_act_t = t;
    if (k == K_OK) {
        if (!g_have_dirs && held < MENU_LONG_S) {
            g_menu_cur = (g_menu_cur + 1) % MI_COUNT;
            g_menu_conf = -1;
        } else {
            menu_activate(t);
        }
    } else if (k == K_BACK) {
        if (g_menu_conf >= 0) g_menu_conf = -1;
        else menu_close();
    }
}

static int menu_cmd(double t, const char *m) {
    size_t n;
    const char *w = next_word(m, &n);
    if (n == 3 && !strncmp(w, "key", 3)) {
        const char *a = next_word(w + n, &n);
        if (n == 4 && !strncmp(a, "have", 4)) {
            int dirs = 0;
            for (a = next_word(a + n, &n); n; a = next_word(a + n, &n)) {
                int k = key_of(a, n);
                dirs |= k == K_UP || k == K_DOWN || k == K_LEFT || k == K_RIGHT;
            }
            if (!dirs) g_have_dirs = 0;
            return 1;
        }
        int k = key_of(a, n);
        const char *v = next_word(a + n, &n);
        if (k >= 0 && n) menu_key(t, k, atoi(v) != 0);
        else printf("key ?: %s\n", m);
        return 1;
    }
    if (n == 4 && !strncmp(w, "menu", 4)) {
        const char *a = next_word(w + n, &n);
        if (n == 4 && !strncmp(a, "open", 4)) menu_open(t);
        else if (n == 5 && !strncmp(a, "close", 5)) menu_close();
        else if (g_menu_open) menu_close();
        else menu_open(t);
        return 1;
    }
    if (n == 3 && !strncmp(w, "set", 3)) {
        const char *a = next_word(w + n, &n), *v;
        size_t vn;
        v = next_word(a + n, &vn);
        if (n == 4 && !strncmp(a, "hold", 4) && vn) {
            double h = atof(v);
            g_hold_s = h < 0.3 ? 0.3 : h > 5.0 ? 5.0 : h;
            cfg_save();
            return 1;
        }
        if (n == 7 && !strncmp(a, "menukey", 7) && vn) {
            int k = key_of(v, vn);
            if (k == K_LEFT || k == K_OK || k == K_BACK) {
                g_menukey = k;
                cfg_save();
            } else {
                printf("set menukey ?: left, ok or back\n");
            }
            return 1;
        }
    }
    return 0;
}

int core_menu_open(void) { return g_menu_open; }

static void menu_val(int idx, char *out, size_t n, uint32_t *col) {
    out[0] = 0;
    *col = 0xFFC8D8D0u;
    switch (idx) {
    case MI_UNDO:
        if (g_ng > 0) snprintf(out, n, "%d", g_ng);
        else { snprintf(out, n, "NONE"); *col = 0xFF809088u; }
        break;
    case MI_SIZE:
        snprintf(out, n, "%.0f M", g_gate_size);
        *col = 0xFFFFFFFFu;
        break;
    case MI_BUGS:
        snprintf(out, n, "%s", g_cp_on ? "ON" : "OFF");
        *col = g_cp_on ? 0xFFF08020u : 0xFF809088u;
        break;
    case MI_HOME:
        snprintf(out, n, "%s", g_home_on ? "ON" : "OFF");
        *col = g_home_on ? 0xFF30E8FFu : 0xFF809088u;
        break;
    case MI_HORIZON:
        snprintf(out, n, "%s", g_horizon ? "ON" : "OFF");
        *col = g_horizon ? 0xFF40FF80u : 0xFF809088u;
        break;
    case MI_BEEPS:
        snprintf(out, n, "%s", g_beeps_on ? "ON" : "OFF");
        *col = g_beeps_on ? 0xFF40FF80u : 0xFF809088u;
        break;
    case MI_EXTEND:
        if (g_session_rem >= 0) {
            int rem = (int)g_session_rem;
            if (rem < 0) rem = 0;
            snprintf(out, n, "%d:%02d", rem / 60, rem % 60);
            *col = rem <= 60 ? 0xFFFFD040u : 0xFFC8D8D0u;
        }
        break;
    default:
        break;
    }
}

static void menu_draw(double t) {
    if (!g_menu_open) {
        if (g_menukey != K_LEFT && g_key_down[g_menukey] && t - g_key_t[g_menukey] >= 0.25) {
            double u = (t - g_key_t[g_menukey]) / g_hold_s;
            if (u > 1.0) u = 1.0;
            int full = u >= 1.0;
            int bw = 260, bh = 18, bx = W / 2 - bw / 2, by = H - 200;
            rect(bx - 4, by - 4, bw + 8, bh + 8, 0xB0000000u);
            rect(bx, by, (int)(bw * u), bh, full ? 0xFF00FF40u : 0xFFFFFFFFu);
            const char *lbl = full ? "RELEASE FOR MENU" : "HOLD FOR MENU";
            text(W / 2 - text_w(3, lbl) / 2, by + 28, 3, full ? 0xFF00FF40u : 0xFFFFFFFFu, lbl);
        }
        return;
    }
    const int mx = 100, my = 160, mw = 620, rh = 46;
    /* header */
    rect(mx, my, mw, 48, 0xD00A1418u);
    box(mx, my, mw, 48, 2, 0xFF00C040u);
    text(mx + 22, my + 13, 3, 0xFF00FF40u, "G3AR MENU");
    if (g_ng > 0) {
        char gs[24];
        snprintf(gs, sizeof(gs), "%d GATES", g_ng);
        text(mx + mw - 22 - text_w(2, gs), my + 17, 2, 0xFFA0B8B0u, gs);
    }
    /* rows */
    int y = my + 56;
    for (int i = 0; i < MI_COUNT; i++, y += rh) {
        int sel = i == g_menu_cur;
        rect(mx, y, mw, 42, sel ? 0xE0144C2Eu : 0xA80A1014u);
        if (sel) rect(mx, y, 6, 42, 0xFF00FF40u);
        uint32_t lcol = sel ? 0xFFFFFFFFu : 0xFFC8D8D0u;
        text(mx + 24, y + 10, 3, lcol, MI_LABEL[i]);

        char raw[32], val[40] = "";
        uint32_t vcol = lcol;
        menu_val(i, raw, sizeof(raw), &vcol);
        if (g_menu_conf == i && t - g_menu_conf_t < 3.0) {
            snprintf(val, sizeof(val), "PRESS AGAIN");
            vcol = 0xFFFF9830u;
        } else if (raw[0]) {
            if (sel && menu_is_value(i)) {
                snprintf(val, sizeof(val), "< %s >", raw);
                vcol = 0xFFFFFFFFu;
            } else {
                snprintf(val, sizeof(val), "%s", raw);
            }
        }
        if (val[0]) text(mx + mw - 22 - text_w(3, val), y + 10, 3, vcol, val);
    }
    /* footer hint */
    const char *hint = g_have_dirs ? "UP/DN MOVE  L/R VAL  OK RUN  BACK EXIT"
                                   : "TAP NEXT  HOLD SELECT  BACK EXIT";
    rect(mx, y + 4, mw, 34, 0xB80A1014u);
    text(mx + (mw - text_w(2, hint)) / 2, y + 14, 2, 0xFFB0C4BCu, hint);
}

static void draw_hud(double t, int next_dist_m) {
    char s[64], a[16], b[16];
    int sc = 4, y = 30;
    if (g_ng) {
        if (g_lap_on) fmt_time(a, sizeof(a), t - g_lap_t0); else snprintf(a, sizeof(a), "-:--.-");
        if (g_best > 0) { fmt_time(b, sizeof(b), g_best); snprintf(s, sizeof(s), "LAP %s  BEST %s", a, b); }
        else snprintf(s, sizeof(s), "LAP %s", a);
        text(W / 2 - text_w(sc, s) / 2, y, sc, 0xFFFFFFFFu, s);
        y += 40;
        if (next_dist_m >= 0) snprintf(s, sizeof(s), "GATE %d/%d  %d M", g_next + 1, g_ng, next_dist_m);
        else snprintf(s, sizeof(s), "GATE %d/%d", g_next + 1, g_ng);
        text(W / 2 - text_w(3, s) / 2, y, 3, 0xE000FF40u, s);
        y += 32;
    }
    if (g_cp_on) {
        fmt_time(a, sizeof(a), t - g_cp_t0);
        snprintf(s, sizeof(s), "BUGS %d/%d  %s", CP_N - g_cp_kills, CP_N, a);
        text(W / 2 - text_w(3, s) / 2, y, 3, 0xFFF08020u, s);
    }
    if (g_pos_ok) { /* height in feet, right side, against the 200 ft limit */
        int ft = (int)lrintf(-g_pos[2] * 3.28084f);
        snprintf(s, sizeof(s), "%d FT", ft);
        text(W - 60 - text_w(4, s), H / 2 + 90, 4, ft > 180 ? 0xFFFF4040u : 0xD0FFFFFFu, s);
    }
    if (g_session_rem >= 0 && g_session_rem <= 60.0) {
        int rem = (int)ceil(g_session_rem);
        if (rem < 0) rem = 0;
        snprintf(s, sizeof(s), "AR %d:%02d", rem / 60, rem % 60);
        text(W - 60 - text_w(3, s), H / 2 + 138, 3, rem <= 15 ? 0xFFFF4040u : 0xFFFFD040u, s);
    }
    if (g_msg[0] && t - g_msg_t < 2.5) text(W / 2 - text_w(7, g_msg) / 2, H / 2 - 220, 7, 0xFFFFFFFFu, g_msg);
}

/* ---------------- frame ---------------- */
static void step_gate_size(int dir) {
    int cur = 0;
    for (int i = 0; i < NGATE_SIZES; i++)
        if (fabsf(g_gate_size - GATE_SIZES[i]) < fabsf(g_gate_size - GATE_SIZES[cur])) cur = i;
    g_gate_size = GATE_SIZES[(cur + dir + NGATE_SIZES) % NGATE_SIZES];
}

static void core_exec(double t, const char *m) {
    while (*m == ' ') m++;
    if (menu_cmd(t, m)) return;
    if (!strncmp(m, "clear", 5) && (!m[5] || m[5] == ' ')) {
        g_ng = 0;
        course_save();
        race_reset(1);
        printf("cmd clear: no gates\n");
        say(t, "CLEARED");
    } else if (!strncmp(m, "undo", 4) && (!m[4] || m[4] == ' ')) {
        undo_gate(t);
    } else if (!strncmp(m, "drop", 4) && (!m[4] || m[4] == ' ')) {
        float ahead = 0, sz = 0;
        int na = sscanf(m + 4, "%f %f", &ahead, &sz);
        drop_gate(t, na >= 1 ? ahead : 0, na >= 2 ? sz : 0, "cmd");
    } else if (!strncmp(m, "size", 4) && (!m[4] || m[4] == ' ')) {
        const char *a = m + 4;
        while (*a == ' ') a++;
        if (a[0] == '+') step_gate_size(1);
        else if (a[0] == '-') step_gate_size(-1);
        else if (a[0]) {
            float sz = (float)atof(a);
            if (sz >= 2.0f && sz <= 20.0f) g_gate_size = sz;
        } else {
            step_gate_size(1);
        }
        cfg_save();
        if (!g_cfg_loading) {
            char s[32];
            snprintf(s, sizeof(s), "SIZE %.0f M", g_gate_size);
            printf("cmd size: %.0f m\n", g_gate_size);
            say(t, s);
        }
    } else if (!strncmp(m, "bugs", 4) && (!m[4] || m[4] == ' ')) {
        const char *a = m + 4;
        while (*a == ' ') a++;
        if (!strncmp(a, "off", 3)) cp_clear(t);
        else if (!strncmp(a, "on", 2)) cp_spawn(t);
        else if (g_cp_on) cp_clear(t);
        else cp_spawn(t);
    } else if (!strncmp(m, "race", 4) && (!m[4] || m[4] == ' ')) {
        race_reset(0);
        printf("cmd race: lap reset\n");
        say(t, "READY");
    } else if (!strncmp(m, "home", 4) && (!m[4] || m[4] == ' ')) {
        const char *a = m + 4;
        while (*a == ' ') a++;
        if (!strncmp(a, "set", 3)) {
            if (!g_pos_ok || !g_have_origin) {
                printf("cmd home set: no GPS position yet\n");
                say(t, "NO GPS");
            } else {
                ned_to_ll(g_pos, &g_home_lat, &g_home_lon);
                g_home_ok = 1, g_home_manual = 1, g_home_on = 1;
                if (g_rec) fprintf(g_rec, "H %.3f %.2f %.2f\n", t - g_rec_t0, g_pos[0], g_pos[1]);
                printf("cmd home set: N %.1f E %.1f m\n", g_pos[0], g_pos[1]);
                say(t, "HOME SET");
                beep(1);
            }
        } else {
            if (!strncmp(a, "on", 2) || a[0] == '1') g_home_on = 1;
            else if (!strncmp(a, "off", 3) || a[0] == '0') g_home_on = 0;
            else g_home_on = !g_home_on;
            cfg_save();
            if (!g_cfg_loading) {
                printf("cmd home: %s\n", g_home_on ? "on" : "off");
                say(t, g_home_on ? "HOME ON" : "HOME OFF");
            }
        }
    } else if (!strncmp(m, "horizon", 7) && (!m[7] || m[7] == ' ')) {
        const char *a = m + 7;
        while (*a == ' ') a++;
        if (!strncmp(a, "on", 2) || a[0] == '1') g_horizon = 1;
        else if (!strncmp(a, "off", 3) || a[0] == '0') g_horizon = 0;
        else g_horizon = !g_horizon;
        cfg_save();
        if (!g_cfg_loading) {
            printf("cmd horizon: %s\n", g_horizon ? "on" : "off");
            say(t, g_horizon ? "HORIZON ON" : "HORIZON OFF");
        }
    } else if (!strncmp(m, "beeps", 5) && (!m[5] || m[5] == ' ')) {
        const char *a = m + 5;
        while (*a == ' ') a++;
        if (!strncmp(a, "on", 2) || a[0] == '1') g_beeps_on = 1;
        else if (!strncmp(a, "off", 3) || a[0] == '0') g_beeps_on = 0;
        else g_beeps_on = !g_beeps_on;
        cfg_save();
        if (!g_cfg_loading) {
            printf("cmd beeps: %s\n", g_beeps_on ? "on" : "off");
            say(t, g_beeps_on ? "BEEPS ON" : "BEEPS OFF");
        }
    } else if (!strncmp(m, "extend", 6) && (!m[6] || m[6] == ' ')) {
        float add = 300.0f;
        sscanf(m + 6, "%f", &add);
        if (add < 30.0f) add = 30.0f;
        if (add > 3600.0f) add = 3600.0f;
        g_extend_s += add;
        if (g_session_rem >= 0) {
            g_session_rem += add;
            if (g_session_rem > 60.0) g_warn60 = 0;
            if (g_session_rem > 30.0) g_warn30 = 0;
        }
        char s[32];
        int mins = (int)lrintf(add / 60.0f);
        if (mins >= 1 && fabsf(add - mins * 60.0f) < 1.0f) snprintf(s, sizeof(s), "AR +%d MIN", mins);
        else snprintf(s, sizeof(s), "AR +%.0f S", add);
        printf("cmd extend: +%.0f s\n", add);
        say(t, s);
        beep(1);
    } else if (!strncmp(m, "stop", 4) && (!m[4] || m[4] == ' ')) {
        g_quit_req = 1;
        printf("cmd stop: exiting AR\n");
        say(t, "STOPPING AR");
    } else {
        printf("cmd ?: %s\n", m);
    }
}

void core_cmd(double t, const char *m) {
    if (g_rec) fprintf(g_rec, "M %.3f %s\n", t - g_rec_t0, m);
    core_exec(t, m);
}

static void indicators(double t) {
    /* top-left labeled badges: red = no gimbal data for 1 s, amber = no GPS for 1.5 s */
    if (!g_qn || t - g_qs[g_qhead].t > 1.0) {
        rect(40, 34, 146, 40, 0xD8B01818u);
        box(40, 34, 146, 40, 2, 0xFFFF4040u);
        text(60, 44, 3, 0xFFFFFFFFu, "NO GIM");
    }
    if (!g_fn || t - g_fs[g_fhead].t > 1.5) {
        rect(200, 34, 146, 40, 0xD8B05800u);
        box(200, 34, 146, 40, 2, 0xFFFFA020u);
        text(220, 44, 3, 0xFFFFFFFFu, "NO GPS");
    }
}

int g_testpat;
/* G3AR_TEST: a fixed test card, no telemetry needed (does a recording or the display show plane 6?) */
static void test_card(double t) {
    uint32_t g = 0xFF00FF40u, y = 0xFFFFD000u;
    int m = 40;
    line(m, m, W - m, m, 8, g), line(W - m, m, W - m, H - m, 8, g);
    line(W - m, H - m, m, H - m, 8, g), line(m, H - m, m, m, 8, g);
    line(W / 2 - 60, H / 2, W / 2 + 60, H / 2, 4, g), line(W / 2, H / 2 - 60, W / 2, H / 2 + 60, 4, g);
    const char *s1 = "AR TEST HUD";
    text(W / 2 - text_w(10, s1) / 2, 140, 10, y, s1);
    char s2[32];
    snprintf(s2, sizeof(s2), "T %.1f", t);
    text(W / 2 - text_w(6, s2) / 2, H - 220, 6, 0xFFFFFFFFu, s2);
    float a = (float)fmod(t, 4.0) / 4 * 2 * (float)M_PI;
    disc(W / 2 + (int)(300 * cosf(a)), H / 2 + (int)(300 * sinf(a)), 30, 0xFFFF3030u);
}

static void session_check(double t) {
    if (g_session_rem < 0) return;
    if (g_session_rem > 65.0) g_warn60 = 0;
    if (g_session_rem > 35.0) g_warn30 = 0;
    if (g_session_rem <= 60.0 && !g_warn60) { g_warn60 = 1; say(t, "AR 60S LEFT"); beep(1); }
    if (g_session_rem <= 30.0 && !g_warn30) { g_warn30 = 1; say(t, "AR 30S LEFT"); beep(2); }
}

void core_frame(double t, uint32_t *px) {
    g_px = px;
    memset(g_px, 0, (size_t)W * H * 4);
    if (g_testpat) { test_card(t); return; }
    if (g_menu_open && t - g_menu_act_t >= MENU_IDLE_S) menu_close();
    session_check(t);
    float q[4], Rg[3][3];
    if (!attitude_at(t - g_delay, q)) {
        g_pos_ok = 0;
        draw_hud(t, -1);
        indicators(t);
        menu_draw(t);
        return;
    }
    quat_mat(q, Rg);
    float c = cosf(g_yaw_off), s = sinf(g_yaw_off);
    for (int j = 0; j < 3; j++) {
        g_R[0][j] = c * Rg[0][j] - s * Rg[1][j];
        g_R[1][j] = s * Rg[0][j] + c * Rg[1][j];
        g_R[2][j] = Rg[2][j];
    }
    memcpy(g_prev, g_pos, 12), g_prev_ok = g_pos_ok;
    g_pos_ok = position_at(t - g_delay, g_pos);
    race_step(t);
    cp_step(t);

    if (g_horizon) {
        int pu = 0, pv = 0, pok = 0;
        for (int d = 0; d <= 360; d += 2) { /* horizon */
            float a = d * (float)M_PI / 180, p[3] = {cosf(a), sinf(a), 0};
            int u, v, ok = project(p, &u, &v);
            if (ok && pok) line(pu, pv, u, v, 3, 0x90FFFFFFu);
            pu = u, pv = v, pok = ok;
        }
    }
    int nd = -1;
    if (g_pos_ok) {
        draw_home();
        draw_ghost(t);
        draw_gates(t, &nd);
        draw_bugs();
    }
    draw_hud(t, nd);
    indicators(t);
    menu_draw(t);
}

void core_log(double t, double fps) {
    char a[16] = "-";
    if (g_best > 0) fmt_time(a, sizeof(a), g_best);
    printf("g3ar: %.0f fps, gim %d fc %d | pos N %.1f E %.1f up %.1f m | yaw off %.1f%s | gates %d next %d laps %d best %s%s%s\n",
           fps, g_gim_n, g_fc_n, g_pos[0], g_pos[1], -g_pos[2], g_yaw_off * 180 / M_PI,
           g_been_air && -g_pos[2] <= AIR_M ? " (held)" : "", g_ng, g_next + 1, g_laps, a,
           g_cp_on ? " | bugs on" : "", g_posfilter ? "" : " | raw GPS");
    (void)t;
}

void core_status(double t) {
    if (!g_status_path) return;
    char tmp[320];
    snprintf(tmp, sizeof(tmp), "%s.tmp", g_status_path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    float cam_hdg = atan2f(g_R[1][0], g_R[0][0]) * 180 / (float)M_PI;
    fprintf(f, "T %.1f\n", t - g_rec_t0);
    if (g_pos_ok) fprintf(f, "D %.1f %.1f %.1f %.0f\n", g_pos[0], g_pos[1], -g_pos[2], cam_hdg);
    if (g_home_ok && g_have_origin) {
        float hc[3];
        ned(g_home_lat, g_home_lon, 0.0f, hc);
        fprintf(f, "H %.1f %.1f %d\n", hc[0], hc[1], g_home_on);
    }
    for (int i = 0; i < g_ng; i++) {
        float c[3];
        gate_c(i, c);
        fprintf(f, "G %d %.1f %.1f %.1f %.0f %d %.1f\n", i + 1, c[0], c[1], g_gates[i].h, g_gates[i].hdg * 180 / M_PI,
                i == g_next, 2 * g_gates[i].half);
    }
    for (int i = 0; g_cp_on && i < CP_N; i++) {
        if (!g_seg[i].alive) continue;
        float p[3];
        cp_pos(g_seg[i].s, p);
        fprintf(f, "S %.1f %.1f %.1f\n", p[0], p[1], -p[2]);
    }
    fprintf(f, "L %d %.1f %.1f %.1f %d\n", g_laps, g_lap_on ? t - g_lap_t0 : -1.0, g_best, g_last_lap, g_cp_on ? CP_N - g_cp_kills : -1);
    fprintf(f, "C %.0f %d %d %.0f %d\n", g_gate_size, g_horizon, g_beeps_on, g_session_rem, g_menu_open);
    fclose(f);
#ifdef _WIN32
    remove(g_status_path); /* Windows rename does not replace */
#endif
    rename(tmp, g_status_path);
}
