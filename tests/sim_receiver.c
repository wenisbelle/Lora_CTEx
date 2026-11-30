// sim_receiver.c - the Pico receiver + both E32 modules, simulated on a PC.
//
// Creates a pseudo-terminal that behaves like the Pi's /dev/serial0 with a working
// radio link behind it: transmitter_pi3 talks to it as if it were the real thing.
// The receiver side runs the same receiver_logic.c as the Pico firmware.
//
//   ./sim_receiver [--delay MS]          prints "PTY /dev/pts/N"
//   ./transmitter_pi3 --no-gpio --port /dev/pts/N
//
// --delay is the one-way radio delay (default 250 ms, about what a 2.4k air rate gives).
//
// Commands on stdin, to inject faults:
//   mute / unmute     receiver out of range: nothing gets through either way
//   lose-next-ack     the next release command runs, but its answer is lost
//   delay MS          change the one-way delay (e.g. longer than the timeout)
//   noise             sends junk to the transmitter (old ping-pong bytes, C1 C1 C1)
//   reboot            receiver restarts: servo back to center
//   status            prints position and counters
//   quit

#define _XOPEN_SOURCE 700
#define _DEFAULT_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "receiver_logic.h"

#define PACKET_GAP_MS   10    // like the Pico: 10 ms of silence ends a packet
#define TURNAROUND_MS   20
#define MAX_EVENTS      64

typedef enum { TO_RECEIVER, TO_TRANSMITTER } direction_t;

typedef struct {
    bool        used;
    long long   at_ms;
    direction_t dir;
    uint8_t     data[64];
    int         len;
} event_t;

static event_t    g_events[MAX_EVENTS];
static receiver_t g_rx;
static int        g_master = -1;
static int        g_delay_ms = 250;
static bool       g_muted = false;
static bool       g_lose_next_ack = false;

static long long now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void print_hex(const uint8_t *d, int n) {
    for (int i = 0; i < n; i++) printf(" %02X", d[i]);
}

static void schedule(direction_t dir, const uint8_t *data, int len, long long at_ms) {
    for (int i = 0; i < MAX_EVENTS; i++) {
        if (!g_events[i].used) {
            g_events[i].used  = true;
            g_events[i].at_ms = at_ms;
            g_events[i].dir   = dir;
            g_events[i].len   = len > 64 ? 64 : len;
            memcpy(g_events[i].data, data, (size_t)g_events[i].len);
            return;
        }
    }
    printf("sim: event queue full, packet dropped\n");
}

// A packet reached the receiver's E32: run the real receiver logic on it.
static void receiver_gets(const uint8_t *data, int len) {
    if (g_muted) {
        printf("sim: muted, receiver didn't hear:");
        print_hex(data, len);
        printf("\n");
        return;
    }
    uint8_t reply[RP_REPLY_LEN];
    const int before = g_rx.position_deg;
    const int n = receiver_handle_packet(&g_rx, data, len, reply);
    printf("sim: RX");
    print_hex(data, len);
    if (n == 0) {
        printf(" -> ignored (ignored=%lu)\n", (unsigned long)g_rx.packets_ignored);
        return;
    }
    const servo_cal_t cal = SERVO_CAL_DEFAULT;
    const int delta = g_rx.position_deg - before;
    printf(" -> position %d -> %d, spin %u us for %lu ms, moves=%lu, reply", before, g_rx.position_deg,
           (unsigned)servo_spin_pulse_us(&cal, delta), (unsigned long)servo_spin_ms(&cal, delta),
           (unsigned long)g_rx.moves);
    print_hex(reply, n);

    if (g_lose_next_ack && data[0] != RP_CMD_PING) {
        g_lose_next_ack = false;
        printf(" LOST (lose-next-ack)\n");
        return;
    }
    printf("\n");
    schedule(TO_TRANSMITTER, reply, n, now_ms() + TURNAROUND_MS + g_delay_ms);
}

static void deliver(const event_t *e) {
    if (e->dir == TO_RECEIVER) {
        receiver_gets(e->data, e->len);
        return;
    }
    if (g_muted) return;  // the reply was in the air when the receiver went out of range
    if (write(g_master, e->data, (size_t)e->len) != e->len) printf("sim: write to pty failed: %s\n", strerror(errno));
}

static void handle_control(char *line) {
    line[strcspn(line, "\r\n")] = '\0';
    if (strcmp(line, "mute") == 0) {
        g_muted = true;
    } else if (strcmp(line, "unmute") == 0) {
        g_muted = false;
    } else if (strcmp(line, "lose-next-ack") == 0) {
        g_lose_next_ack = true;
    } else if (strncmp(line, "delay ", 6) == 0) {
        g_delay_ms = atoi(line + 6);
    } else if (strcmp(line, "noise") == 0) {
        static const uint8_t junk[] = {0x01, 0x00, 0x00, 0x00, 0xC1, 0xC1, 0xC1, 0xE0};
        if (write(g_master, junk, sizeof junk) != (ssize_t)sizeof junk) printf("sim: write failed\n");
    } else if (strcmp(line, "reboot") == 0) {
        receiver_init(&g_rx);
    } else if (strcmp(line, "status") == 0) {
        // fall through to the status line below
    } else if (strcmp(line, "quit") == 0) {
        exit(0);
    } else if (line[0] != '\0') {
        printf("sim: unknown command '%s'\n", line);
        return;
    }
    printf("sim: %s -> position=%d moves=%lu ignored=%lu muted=%d delay=%d\n", line, g_rx.position_deg,
           (unsigned long)g_rx.moves, (unsigned long)g_rx.packets_ignored, g_muted, g_delay_ms);
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--delay") == 0 && i + 1 < argc) {
            g_delay_ms = atoi(argv[++i]);
        } else {
            fprintf(stderr, "Usage: %s [--delay MS]\n", argv[0]);
            return 2;
        }
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    receiver_init(&g_rx);

    g_master = posix_openpt(O_RDWR | O_NOCTTY);
    if (g_master < 0 || grantpt(g_master) != 0 || unlockpt(g_master) != 0) {
        perror("posix_openpt");
        return 1;
    }
    const char *slave_path = ptsname(g_master);

    // Keep the slave open in raw mode: no echo or newline translation even before
    // transmitter_pi3 configures it, and no EIO on the master while nobody has it open.
    const int slave = open(slave_path, O_RDWR | O_NOCTTY);
    struct termios tty;
    if (slave < 0 || tcgetattr(slave, &tty) != 0) {
        perror("open pty slave");
        return 1;
    }
    cfmakeraw(&tty);
    tcsetattr(slave, TCSANOW, &tty);

    printf("PTY %s\n", slave_path);
    printf("sim: receiver at position %d, one-way delay %d ms\n", g_rx.position_deg, g_delay_ms);

    uint8_t   pkt[64];
    int       pkt_len = 0;
    long long pkt_last = 0;
    bool      stdin_open = true;
    char      line[256];
    size_t    line_len = 0;

    while (true) {
        // Sleep until the next radio event, the end of the packet being collected, or input.
        const long long now = now_ms();
        long long wake = now + 1000;
        for (int i = 0; i < MAX_EVENTS; i++)
            if (g_events[i].used && g_events[i].at_ms < wake) wake = g_events[i].at_ms;
        if (pkt_len > 0 && pkt_last + PACKET_GAP_MS < wake) wake = pkt_last + PACKET_GAP_MS;
        int timeout = (int)(wake - now);
        if (timeout < 0) timeout = 0;

        struct pollfd fds[2] = {{g_master, POLLIN, 0}, {STDIN_FILENO, POLLIN, 0}};
        if (poll(fds, stdin_open ? 2 : 1, timeout) < 0 && errno != EINTR) {
            perror("poll");
            return 1;
        }

        if (fds[0].revents & POLLIN) {
            uint8_t buf[64];
            const ssize_t n = read(g_master, buf, sizeof buf);
            for (ssize_t i = 0; i < n; i++) {
                if (pkt_len < (int)sizeof pkt) pkt[pkt_len++] = buf[i];
            }
            if (n > 0) pkt_last = now_ms();
        }

        if (stdin_open && (fds[1].revents & (POLLIN | POLLHUP))) {
            const ssize_t n = read(STDIN_FILENO, line + line_len, sizeof line - 1 - line_len);
            if (n <= 0) {
                stdin_open = false;
            } else {
                line_len += (size_t)n;
                line[line_len] = '\0';
                char *nl;
                while ((nl = strchr(line, '\n')) != NULL) {
                    *nl = '\0';
                    handle_control(line);
                    const size_t rest = line_len - (size_t)(nl + 1 - line);
                    memmove(line, nl + 1, rest + 1);
                    line_len = rest;
                }
                if (line_len >= sizeof line - 1) line_len = 0;  // overlong line: drop it
            }
        }

        // A quiet gap ends the packet: it goes "on the air" towards the receiver.
        const long long t = now_ms();
        if (pkt_len > 0 && t - pkt_last >= PACKET_GAP_MS) {
            schedule(TO_RECEIVER, pkt, pkt_len, pkt_last + g_delay_ms);
            pkt_len = 0;
        }

        // Deliver everything that is due, earliest first.
        while (true) {
            int next = -1;
            for (int i = 0; i < MAX_EVENTS; i++) {
                if (g_events[i].used && g_events[i].at_ms <= t &&
                    (next < 0 || g_events[i].at_ms < g_events[next].at_ms)) {
                    next = i;
                }
            }
            if (next < 0) break;
            const event_t e = g_events[next];  // copy: delivering may schedule into this slot
            g_events[next].used = false;
            deliver(&e);
        }
    }
}
