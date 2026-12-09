/*
 * g3arhook.so: LD_PRELOAD into a manually started dji_glasses to tap drone telemetry for g3ar.
 *
 * dji_glasses receives DJI's internal bus as datagrams through libc recvfrom(). Each frame starts with
 * the magic 21 12 ad de and a 24-byte header (u16 cmd_id at +16, u16 cmd_set at +18). This wrapper
 * copies the frames g3ar uses to the abstract unix datagram socket "\0g3ar", non-blocking, and never
 * changes what dji_glasses receives:
 *   03/43 flight controller OSD general (10 Hz)   03/44 flight controller OSD home (2 Hz)
 *   04/05 gimbal quaternion (10 Hz)
 * Runtime only: restarting the dji_glasses service without LD_PRELOAD removes it.
 */
#include <dlfcn.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/un.h>

static ssize_t (*real_recvfrom)(int, void *, size_t, int, struct sockaddr *, socklen_t *);
static int g_sock = -1;
static struct sockaddr_un g_addr;
static socklen_t g_addrlen;

static void tap(const uint8_t *b, ssize_t n) {
    if (n < 24 || b[0] != 0x21 || b[1] != 0x12 || b[2] != 0xad || b[3] != 0xde) return;
    uint16_t id = b[16] | b[17] << 8, set = b[18] | b[19] << 8;
    if (!((set == 3 && (id == 0x43 || id == 0x44)) || (set == 4 && id == 5))) return;
    if (g_sock < 0) {
        g_sock = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        memset(&g_addr, 0, sizeof(g_addr));
        g_addr.sun_family = AF_UNIX;
        memcpy(g_addr.sun_path, "\0g3ar", 5);
        g_addrlen = offsetof(struct sockaddr_un, sun_path) + 5;
    }
    if (g_sock >= 0) sendto(g_sock, b, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&g_addr, g_addrlen);
}

ssize_t recvfrom(int fd, void *buf, size_t len, int flags, struct sockaddr *src, socklen_t *alen) {
    if (!real_recvfrom) real_recvfrom = dlsym(RTLD_NEXT, "recvfrom");
    ssize_t n = real_recvfrom(fd, buf, len, flags, src, alen);
    if (n > 0) {
        int e = errno;
        tap(buf, n);
        errno = e;
    }
    return n;
}
