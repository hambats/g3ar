/*
 * g3cap: what the pilot sees in the goggles (display plane 7, the writeback of the composed screen:
 * drone video + DJI's HUD + the AR layer) as a stream of JPEGs on stdout, for G3AR's live view on the
 * Android device.  Each frame: "G3CJ" | u32 LE length | JPEG bytes.
 *
 *   g3cap [max_fps (15)] [quality (70)] [half (1): 1 = 960x540, 0 = 1920x1080]
 *   G3CAP_SMOOTH=1: average 2x2 when halving (slower) instead of taking every other pixel
 *
 * Grabs with the display driver's dumpframe test command into tmpfs (no effect on what the pilot sees,
 * see dji-goggles3-display-unit/LIVEVIEW_CAPTURE.md). Plane 7 is 1920x1080 BGRX, linear. (Plane 4, the
 * bare video, is stored tiled, so it isn't used.) The next dump runs while this frame is converted and
 * encoded. Stops when stdout closes (the app went away) or after 30 minutes. Logs go to stderr.
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "turbojpeg.h"

#define W 1920
#define H 1080
#define FRAME_B ((size_t)W * H * 4)

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

/* one dump of plane 7 into path, mapped read-only (munmap with FRAME_B); NULL if it failed */
static const uint8_t *grab(const char *path) {
    unlink(path);
    int fd = open("/proc/display/testcmd", O_WRONLY);
    if (fd < 0) return NULL;
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "dumpframe,vop=0,plane=7,num=1,path=%s", path);
    int w = write(fd, cmd, strlen(cmd));
    close(fd);
    if (w < 0) return NULL;
    /* the dump may finish after the write returns: wait for the full size */
    int ok = 0;
    for (double t0 = now(); now() - t0 < 0.4;) {
        struct stat st;
        if (stat(path, &st) == 0 && st.st_size == (off_t)FRAME_B) { ok = 1; break; }
        usleep(1000);
    }
    if (!ok) return NULL;
    fd = open(path, O_RDONLY);
    if (fd < 0) return NULL;
    void *p = mmap(NULL, FRAME_B, PROT_READ, MAP_PRIVATE, fd, 0);
    close(fd);
    return p == MAP_FAILED ? NULL : p;
}

/* grabber thread: alternates two dump files, hands each mapped frame over through a one-slot mailbox */
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static const uint8_t *slot;   /* a grabbed frame waiting to be encoded */
static double slot_ms;        /* how long that dump took */
static int stop_grab;
static double min_period;

static void *grabber(void *arg) {
    const char *paths[2] = {"/mnt/g3cap0.bin", "/mnt/g3cap1.bin"};
    int k = 0, bad = 0;
    (void)arg;
    while (1) {
        pthread_mutex_lock(&mu);
        while (slot && !stop_grab) pthread_cond_wait(&cv, &mu); /* wait until the encoder took the last one */
        int stop = stop_grab;
        pthread_mutex_unlock(&mu);
        if (stop) break;
        double t0 = now();
        const uint8_t *f = grab(paths[k]);
        if (!f) {
            if (++bad % 20 == 1) fprintf(stderr, "g3cap: dump failed (%d so far)\n", bad);
            usleep(50000);
            continue;
        }
        k ^= 1;
        pthread_mutex_lock(&mu);
        slot = f;
        slot_ms = (now() - t0) * 1000;
        pthread_cond_broadcast(&cv);
        pthread_mutex_unlock(&mu);
        double wait = min_period - (now() - t0);
        if (wait > 0) usleep((useconds_t)(wait * 1e6));
    }
    unlink(paths[0]), unlink(paths[1]);
    return NULL;
}

/* killed (the app stopped the live view): remove the two 8 MB dumps from tmpfs */
static void on_term(int sig) {
    (void)sig;
    unlink("/mnt/g3cap0.bin"), unlink("/mnt/g3cap1.bin");
    _exit(0);
}

static int put_all(const void *p, size_t n) {
    const uint8_t *b = p;
    while (n) {
        ssize_t w = write(1, b, n);
        if (w < 0) { if (errno == EINTR) continue; return 0; }
        b += w, n -= w;
    }
    return 1;
}

int main(int argc, char **argv) {
    double fps = argc > 1 ? atof(argv[1]) : 15;
    int q = argc > 2 ? atoi(argv[2]) : 70, half = argc > 3 ? atoi(argv[3]) : 1;
    int smooth = getenv("G3CAP_SMOOTH") && atoi(getenv("G3CAP_SMOOTH")) > 0;
    if (fps <= 0 || fps > 60) fps = 15;
    if (q < 20 || q > 95) q = 70;
    min_period = 1.0 / fps;
    signal(SIGPIPE, SIG_IGN);
    signal(SIGTERM, on_term), signal(SIGINT, on_term), signal(SIGHUP, on_term);
    pthread_t th;
    pthread_create(&th, NULL, grabber, NULL);

    tjhandle tj = tjInitCompress();
    int ow = half ? W / 2 : W, oh = half ? H / 2 : H;
    uint8_t *rgb = malloc((size_t)ow * oh * 3), *jpg = NULL;
    unsigned long jcap = 0;
    int frames = 0;
    double t_grab = 0, t_conv = 0, t_jpg = 0, t_start = now();
    double t_end = now() + 30 * 60, t_log = now() + 5;
    while (now() < t_end) {
        pthread_mutex_lock(&mu);
        while (!slot) pthread_cond_wait(&cv, &mu);
        const uint8_t *raw = slot;
        t_grab += slot_ms;
        slot = NULL;
        pthread_cond_broadcast(&cv); /* the grabber starts the next dump now */
        pthread_mutex_unlock(&mu);

        double t1 = now();
        for (int y = 0; y < oh; y++) {
            uint8_t *d = rgb + (size_t)y * ow * 3;
            if (half && smooth) { /* average 2x2; source bytes are B G R X */
                const uint8_t *a = raw + (size_t)(2 * y) * W * 4, *c = a + (size_t)W * 4;
                for (int x = 0; x < ow; x++, a += 8, c += 8, d += 3)
                    for (int k = 0; k < 3; k++) d[k] = (uint8_t)((a[2 - k] + a[6 - k] + c[2 - k] + c[6 - k] + 2) >> 2);
            } else {
                const uint8_t *a = raw + (size_t)(half ? 2 * y : y) * W * 4;
                int step = half ? 8 : 4;
                for (int x = 0; x < ow; x++, a += step, d += 3) d[0] = a[2], d[1] = a[1], d[2] = a[0];
            }
        }
        munmap((void *)raw, FRAME_B);
        double t2 = now();
        unsigned long jsize = jcap;
        if (tjCompress2(tj, rgb, ow, ow * 3, oh, TJPF_RGB, &jpg, &jsize, TJSAMP_420, q, TJFLAG_FASTDCT) != 0) {
            fprintf(stderr, "g3cap: jpeg: %s\n", tjGetErrorStr());
            break;
        }
        if (jsize > jcap) jcap = jsize;
        double t3 = now();
        t_conv += t2 - t1, t_jpg += t3 - t2;
        uint8_t hdr[8] = {'G', '3', 'C', 'J', (uint8_t)jsize, (uint8_t)(jsize >> 8), (uint8_t)(jsize >> 16), (uint8_t)(jsize >> 24)};
        if (!put_all(hdr, 8) || !put_all(jpg, jsize)) break; /* reader gone */
        frames++;
        if (now() > t_log) {
            fprintf(stderr, "g3cap: %d frames, %.1f fps, %dx%d, %lu B; per frame: dump %.0f ms, convert %.0f ms, jpeg %.0f ms\n",
                    frames, frames / (now() - t_start), ow, oh, jsize, t_grab / frames, t_conv * 1000 / frames, t_jpg * 1000 / frames);
            t_log = now() + 5;
        }
    }
    pthread_mutex_lock(&mu);
    stop_grab = 1;
    pthread_cond_broadcast(&cv);
    pthread_mutex_unlock(&mu);
    pthread_join(th, NULL);
    tjDestroy(tj);
    return 0;
}
