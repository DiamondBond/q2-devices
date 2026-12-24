/* q2-devices: Bluetooth Classic HID devices, and Bluetooth LE and USB keyboards, as the Q2's own
 * wheel and buttons.
 *
 * The Q2's kernel has HIDP and hid-input but no hid-generic, and its bluetoothd no input plugin,
 * so a controller links and nothing reads it. This app is the HID host itself: it holds the two
 * HID channels (L2CAP PSM 17, control, and 19, interrupt), listening for a device that connects
 * in and connecting out to one that links from the Bluetooth menu, decodes the reports, and writes
 * what they mean into the Q2's own input devices, as Q2 Pod's tools/q2remote.py does: Centre,
 * Return, Play/Pause and the side buttons into md-gpio-keys, and the wheel as a finger on
 * hyn_sliderbar. demo, its menus and every card game see the Q2's hardware and need no change.
 *
 *   q2-devices [-v] [-n]
 *   -v  print every report and what it maps to
 *   -n  print only: inject nothing (a first look at a new device's reports)
 *   -c  first let every key go and lift the finger (run's restart after a failure)
 *
 * Decoded: the Xbox One S / Xbox Wireless Controller's Classic HID reports: report 1, 16 bytes on
 * older firmware (buttons packed, as read from a 1708's log) or 17 (SDL's HIDAPI Xbox One layout);
 * report 2, the Xbox button; another gamepad's buttons, hat and axes, and a media remote's
 * Play/Pause, Next and Previous, read by their report descriptors. Other reports are printed under
 * -v and otherwise ignored.
 *
 * The Xbox decoder, the mapping, the wheel finger and the game feed are Carbon-66's q2pad, from
 * Q2 Pod's pull request #528. */

#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>

#define PSM_CTRL 17
#define PSM_INTR 19
#define FRAME_MS 20    /* a wheel sample, as q2remote's SAMPLE_US */
#define WHEEL_STEP 11  /* units a sample, as q2remote's WHEEL_STEP */
#define WHEEL_SETTLE 4 /* last position repeated before the lift: tslib's dejitter */
#define WHEEL_UNITS 28 /* travel a tick at 50% Wheel Sensitivity */
#define REPEAT_FIRST_MS 380
#define REPEAT_MS 110
#define STICK_ON 0x5000       /* stick past this from centre is a direction (of 0x8000) */
#define STICK_OFF 0x3800      /* and back under this lets it go */
#define CONNECT_DELAY_MS 1500 /* after a link, the device's own channels first */
#define RETRY_MS 3000         /* the HID PSMs and hci0, while missing */
#define HELD_MS 500           /* a held key's snapshot again, for the app that reads the keyboard */
#define SEEN_MS 2000          /* SEEN's touch, while a game reads the controller */
#ifndef SEEN
#define SEEN "/tmp/q2-addon.seen"
#endif
#ifndef PAD_SOCK
#define PAD_SOCK "/tmp/q2-devices.pad"
#endif
#ifndef KEYBOARD_SOCK
#define KEYBOARD_SOCK "/tmp/q2-devices.keyboard"
#endif
#ifndef PASSKEY_FILE
#define PASSKEY_FILE "/tmp/q2-devices.passkey" /* the code to type on a keyboard being paired */
#endif
#ifndef CONFIG_INI
#define CONFIG_INI "/mnt/data/config.ini"
#endif
#ifndef INPUT_DEVICES
#define INPUT_DEVICES "/proc/bus/input/devices"
#endif
#ifndef BT_STORE
#define BT_STORE "/mnt/data/bluetooth" /* bluetoothd's STORAGEDIR on the Q2 */
#endif
#ifndef ERTM_PARAM
#define ERTM_PARAM "/sys/module/bluetooth/parameters/disable_ertm"
#endif
#ifndef ERTM_SAVE
#define ERTM_SAVE "/tmp/q2-devices.ertm"
#endif
#ifndef BUTTONS_FILE
#define BUTTONS_FILE "/mnt/mmc/.devices/buttons" /* the owner's (bind_read) */
#endif

#define AF_BT 31
#define BTPROTO_L2CAP 0
#define BTPROTO_HCI 1
#define SOL_BT 274
#define BT_SECURITY 4
#define BT_SECURITY_MEDIUM 2
#define SOL_HCI 0
#define HCI_FILTER 2
#define EV_SYN 0
#define EV_KEY 1
#define EV_ABS 3
#define BTN_TOUCH 0x14a
#define ABS_X 0
#define ABS_Y 1
#define ABS_PRESSURE 0x18

typedef unsigned char u8;
typedef unsigned short u16;

struct sockaddr_l2 {
    u16 family, psm;
    u8 mac[6];
    u16 cid;
    u8 type, pad;
};
struct sockaddr_hci {
    u16 family, dev, channel;
};
struct hci_filter {
    unsigned type_mask, event_mask[2];
    u16 opcode, pad;
};
struct input_event { /* the Q2's: a 32-bit timeval */
    unsigned sec, usec;
    u16 type, code;
    int value;
};

static int verbose, dry;
static volatile sig_atomic_t quit;

static long now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void say(const char *fmt, ...) {
    va_list a;
    long ms = now_ms();
    fprintf(stderr, "q2-devices %ld.%03ld: ", ms / 1000 % 100000, ms % 1000);
    va_start(a, fmt);
    vfprintf(stderr, fmt, a);
    va_end(a);
    fputc('\n', stderr);
}

static void mac_text(const u8 *m, char *s) { /* bdaddr is little-endian */
    snprintf(s, 18, "%02X:%02X:%02X:%02X:%02X:%02X", m[5], m[4], m[3], m[2], m[1], m[0]);
}

/* ---- the controller's state ---- */

enum {
    B_A = 1 << 0,
    B_B = 1 << 1,
    B_X = 1 << 2,
    B_Y = 1 << 3,
    B_LB = 1 << 4,
    B_RB = 1 << 5,
    B_VIEW = 1 << 6,
    B_MENU = 1 << 7,
    B_GUIDE = 1 << 8,
    B_LS = 1 << 9,
    B_RS = 1 << 10,
    D_UP = 1 << 11,
    D_DOWN = 1 << 12,
    D_LEFT = 1 << 13,
    D_RIGHT = 1 << 14,
};

struct pad {
    unsigned btn;
    u16 lx, ly, rx, ry, lt, rt;
};

static u16 le16(const u8 *p) { return (u16)(p[0] | p[1] << 8); }

/* A hat's ways, 1 (up) on clockwise; 0 none. */
static const unsigned hat[9] = {
    0,      D_UP,         D_UP | D_RIGHT, D_RIGHT, D_DOWN | D_RIGHT, D_DOWN, D_DOWN | D_LEFT,
    D_LEFT, D_UP | D_LEFT
};
/* Older Xbox firmware's packed buttons, and another gamepad's buttons 1 to 10 (pad_read). */
static const unsigned packed[10] = { B_A, B_B, B_X, B_Y, B_LB, B_RB, B_VIEW, B_MENU, B_LS, B_RS };

/* r: the report from its ID, n bytes. 1 when it changed the state. */
static int xbox_decode(const u8 *r, int n, struct pad *p) {
    if (n >= 16 && r[0] == 0x01) {
        unsigned b = p->btn & B_GUIDE; /* report 2's */
        p->lx = le16(r + 1), p->ly = le16(r + 3), p->rx = le16(r + 5), p->ry = le16(r + 7);
        p->lt = le16(r + 9), p->rt = le16(r + 11);
        if (r[13] <= 8) b |= hat[r[13]];
        if (n == 16) { /* older firmware (16 bytes): packed A B X Y LB RB View Menu, then LS RS */
            unsigned bits = (unsigned)(r[14] | r[15] << 8);
            for (int i = 0; i < 10; ++i)
                if (bits & 1u << i) b |= packed[i];
            p->btn = b;
            return 1;
        }
        if (r[14] & 0x01) b |= B_A;
        if (r[14] & 0x02) b |= B_B;
        if (r[14] & 0x08) b |= B_X;
        if (r[14] & 0x10) b |= B_Y;
        if (r[14] & 0x40) b |= B_LB;
        if (r[14] & 0x80) b |= B_RB;
        if (r[15] & 0x08) b |= B_MENU;
        if (r[15] & 0x10) b |= B_GUIDE;
        if (r[15] & 0x20) b |= B_LS;
        if (r[15] & 0x40) b |= B_RS;
        if (n >= 17 && (r[16] & 0x01)) b |= B_VIEW; /* newer firmware: Consumer AC Back */
        p->btn = b;
        return 1;
    }
    if (n >= 2 && r[0] == 0x02) {
        p->btn = (p->btn & ~(unsigned)B_GUIDE) | (r[1] & 0x01 ? (unsigned)B_GUIDE : 0);
        return 1;
    }
    return 0;
}

/* ---- what it means on a Q2 ---- */

/* md-gpio-keys codes, as tools/q2remote.py's KEYS: Centre is KEY_POWER, Return KEY_UP. */
static const u16 KEYCODE[] = { 116, 103, 108, 165, 163 };
enum { K_CENTRE = 1 << 0, K_RETURN = 1 << 1, K_PLAY = 1 << 2, K_PREV = 1 << 3, K_NEXT = 1 << 4 };
#define NKEYS 5

struct want {
    int wheel; /* -1 up (back), +1 down (next) */
    unsigned keys;
};

/* A stick's axis as -1, 0 or 1, with hysteresis kept in *held. */
static int stick(u16 v, int *held) {
    int d = (int)v - 0x8000, m = d < 0 ? -d : d;
    if (m >= STICK_ON)
        *held = d < 0 ? -1 : 1;
    else if (m < STICK_OFF)
        *held = 0;
    return *held;
}

static void map_pad(const struct pad *p, int *sx, int *sy, struct want *w) {
    int x = stick(p->lx, sx), y = stick(p->ly, sy); /* y: 0 is up */
    w->wheel = 0;
    if ((p->btn & D_UP) || y < 0) w->wheel = -1;
    if ((p->btn & D_DOWN) || y > 0) w->wheel = w->wheel ? 0 : 1;
    w->keys = 0;
    if (p->btn & B_A) w->keys |= K_CENTRE;
    if (p->btn & (B_B | B_VIEW)) w->keys |= K_RETURN;
    if (p->btn & (B_MENU | B_Y)) w->keys |= K_PLAY;
    if ((p->btn & (D_LEFT | B_LB)) || x < 0) w->keys |= K_PREV;
    if ((p->btn & (D_RIGHT | B_RB)) || x > 0) w->keys |= K_NEXT;
}

/* ---- the Q2's input devices ---- */

struct out {
    int keyfd, wheelfd;
    unsigned keys;
    int touching, dir, last, travel16, owed16, settle, flip, units16, raw;
    long next_frame, next_tick;
};

static struct input_event evs[16];
static int nev;

static void ev(u16 type, u16 code, int value) {
    if (nev < 16) evs[nev].type = type, evs[nev].code = code, evs[nev].value = value, ++nev;
}

static void flush(int fd) {
    if (nev && fd >= 0 && !dry && write(fd, evs, (size_t)nev * sizeof evs[0]) < 0)
        say("input write: errno %d", errno);
    nev = 0;
}

/* /dev/input/eventN of the device whose name is name, opened for writing, or -1. */
static int input_open(const char *name) {
    static char buf[8192];
    char want[64], path[32];
    FILE *f = fopen(INPUT_DEVICES, "r");
    if (!f) return -1;
    size_t n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[n] = 0;
    snprintf(want, sizeof want, "N: Name=\"%s\"", name);
    char *at = strstr(buf, want), *h = at ? strstr(at, "H: Handlers=") : 0,
         *e = h ? strstr(h, "event") : 0;
    if (!e) return -1;
    snprintf(path, sizeof path, "/dev/input/event%d", atoi(e + 5));
    return open(path, O_WRONLY | O_CLOEXEC);
}

static void out_open(struct out *o) {
    if (o->keyfd < 0) o->keyfd = input_open("md-gpio-keys");
    if (o->wheelfd < 0) o->wheelfd = input_open("hyn_sliderbar");
}

/* Travel a tick, in sixteenths, from Q2POD WHEELSENSITIVITY as tools/q2remote.py's wheel_units. */
static int wheel_units16(void) {
    char buf[4096], *k;
    int fd = open(CONFIG_INI, O_RDONLY), pct = 0;
    ssize_t n = fd < 0 ? 0 : read(fd, buf, sizeof buf - 1);
    if (fd >= 0) close(fd);
    buf[n < 0 ? 0 : n] = 0;
    if ((k = strstr(buf, "\nWHEELSENSITIVITY=")))
        for (k += 18; *k >= '0' && *k <= '9' && pct < 1000; ++k) pct = pct * 10 + *k - '0';
    if (pct < 10 || pct > 200 || pct % 10) pct = 50;
    return (WHEEL_UNITS * 16 * 50 + pct / 2) / pct;
}

static void keys_apply(struct out *o, unsigned keys) {
    unsigned d = o->keys ^ keys;
    for (int i = 0; i < NKEYS; ++i)
        if (d & 1u << i) ev(EV_KEY, KEYCODE[i], keys & 1u << i ? 1 : 0);
    if (!d) return;
    ev(EV_SYN, 0, 0);
    flush(o->keyfd);
    o->keys = keys;
}

static int wheel_x(const struct out *o) {
    /* As q2remote's wheel_positions: 1-200 a turn from 100, falling for next. */
    int x = (100 + o->travel16 / 16 - 1) % 200;
    return (x < 0 ? x + 200 : x) + 1;
}

static void wheel_sample(struct out *o) {
    ev(EV_ABS, ABS_X, wheel_x(o));
    ev(EV_ABS, ABS_Y, 100 + (o->flip ^= 1)); /* the input core drops a frame with nothing changed */
    ev(EV_SYN, 0, 0);
    flush(o->wheelfd);
}

static void wheel_lift(struct out *o) {
    ev(EV_ABS, ABS_PRESSURE, 0);
    ev(EV_KEY, BTN_TOUCH, 0);
    ev(EV_SYN, 0, 0);
    flush(o->wheelfd);
    o->touching = o->owed16 = o->settle = o->last = 0;
}

/* The wheel direction wanted now: start, extend, reverse or let go of the finger. The first tick a
 * way gets half a tick over, so rounding never loses one (q2remote's wheel_positions); later ticks
 * the same way ride on that carry. */
static void wheel_want(struct out *o, int dir, long now) {
    if (dir == o->dir) return;
    o->dir = dir;
    if (!dir) return; /* the owed travel runs out, then settles and lifts */
    int first = o->units16 * 3 / 2;
    if (!o->touching) {
        o->units16 = wheel_units16();
        first = o->units16 * 3 / 2;
        o->travel16 = 0;
        ev(EV_ABS, ABS_X, 100);
        ev(EV_ABS, ABS_Y, 100);
        ev(EV_ABS, ABS_PRESSURE, 1);
        ev(EV_KEY, BTN_TOUCH, 1);
        ev(EV_SYN, 0, 0);
        flush(o->wheelfd);
        o->touching = 1;
        o->owed16 = dir * first;
    } else if (o->last != dir) {
        o->owed16 = dir * first; /* reversed */
    } else {
        o->owed16 += dir * o->units16;
    }
    o->last = dir;
    o->settle = 0;
    o->next_frame = now;
    o->next_tick = now + REPEAT_FIRST_MS;
}

/* One step of the finger, when due. The ms until the next, or -1 with the finger lifted. */
static int wheel_run(struct out *o, long now) {
    if (!o->touching) return -1;
    if (o->dir && now >= o->next_tick) {
        int cap = o->units16 * 5 / 2;
        o->owed16 += o->dir * o->units16;
        if (o->owed16 > cap) o->owed16 = cap;
        if (o->owed16 < -cap) o->owed16 = -cap;
        o->next_tick += REPEAT_MS;
    }
    if (now < o->next_frame) return (int)(o->next_frame - now);
    o->next_frame = now + FRAME_MS;
    if (o->owed16) {
        int s = o->owed16 > 0 ? WHEEL_STEP * 16 : -WHEEL_STEP * 16;
        if ((s > 0 && s > o->owed16) || (s < 0 && s < o->owed16)) s = o->owed16;
        o->owed16 -= s;
        o->travel16 -= s; /* next (+) falls */
        wheel_sample(o);
        o->settle = 0;
    } else if (!o->dir) {
        if (o->settle++ < WHEEL_SETTLE)
            wheel_sample(o);
        else
            wheel_lift(o);
    }
    return o->touching ? FRAME_MS : -1;
}

static void out_release(struct out *o) {
    keys_apply(o, 0);
    o->dir = 0;
    if (o->touching) wheel_lift(o);
}

/* Every key up and the finger lifted, whatever this run thinks is held: a run that ended with a
 * key down (a crash) leaves none stuck. The input core drops an up for a key that is up. Only on a
 * restart after a failure (-c), as it would end a press of the Q2's own key held then. */
static void out_clear(struct out *o) {
    o->keys = (1u << NKEYS) - 1;
    keys_apply(o, 0);
    o->touching = 1;
    wheel_lift(o);
}

/* ---- a game that reads the controller itself ----
 * A game binds a datagram socket at PAD_SOCK; while one is there the app sends it every report as
 * one text line and presses none of the Q2's controls, except the Xbox button as Return (held, it
 * leaves the game, as Return's hold does). The line:
 *   p BUTTONS LX LY RX RY LT RT
 * BUTTONS in hex as B_* above (A 1, B 2, X 4, Y 8, LB 10, RB 20, View 40, Menu 80, Xbox 100,
 * LS 200, RS 400, D-pad up 800, down 1000, left 2000, right 4000); the sticks -32768..32767 from
 * centre, x rising right and y rising down; the triggers 0..1023. A disconnect sends all zeros. */
static int ufd = -1;

static int raw_send(const struct pad *p) {
    struct sockaddr_un a;
    char s[96];
    if (ufd < 0) return 0;
    memset(&a, 0, sizeof a);
    a.sun_family = AF_UNIX;
    memcpy(a.sun_path, PAD_SOCK, sizeof PAD_SOCK);
    int n = snprintf(s, sizeof s, "p %x %d %d %d %d %u %u\n", p->btn, p->lx - 0x8000,
                     p->ly - 0x8000, p->rx - 0x8000, p->ry - 0x8000, p->lt, p->rt);
    if (sendto(ufd, s, (size_t)n, MSG_DONTWAIT, (void *)&a, sizeof a) == n) return 1;
    return errno == EAGAIN; /* a full queue: the game is there, just behind */
}

/* ---- a media remote, another gamepad ----
 * A remote's reports are laid out by its HID report descriptor (from bluetoothd's cache, below).
 * Of it only the Input fields on the Consumer page (0x0C) and the Keyboard page (7) are kept, and
 * of their usages only Play/Pause, Play, Pause, Next and Previous are read (as the kernel's
 * hid-input maps them: Consumer 0xCD, 0xB0, 0xB1, 0xB5, 0xB6; Keyboard 0xE8, 0xEB, 0xEA). The Q2
 * has no volume key a program can press, so a remote's volume keys do nothing. After a Gamepad or
 * Joystick collection opens, the Generic Desktop (1), Simulation (2) and Button (9) pages' fields
 * are kept too, for pad_read.
 * ponytail: a field keeps USAGES usages (the rest read as none); a descriptor that needs more
 * misses some keys. */
#define FIELDS 48
#define USAGES 24
struct field {
    u8 id, array, has_min, cut;
    u16 page, size, count, umin, umax, nu, u[USAGES];
    unsigned bit;
    int lmin, lmax;
};
struct hid {
    int ids, gamepad, keyboard, nf, insize; /* the longest input report, bytes with its ID */
    unsigned bind[32]; /* a gamepad's Button k is bind[k - 1] of the pad's buttons */
    struct field f[FIELDS];
};

static void hid_parse(const u8 *d, int n, struct hid *h) {
    static unsigned bits[256]; /* each report's bits so far */
    unsigned page = 0, upage = 0, size = 0, count = 0, umin = 0, umax = 0, nu = 0, u[USAGES],
             id = 0;
    int lmin = 0, lmax = 0, has_min = 0, depth = 0;
    struct {
        unsigned page, size, count, id;
        int lmin, lmax;
    } stack[4]; /* Push's */
    memset(h, 0, sizeof *h);
    memset(bits, 0, sizeof bits);
    memcpy(h->bind, packed, sizeof packed);
    for (int i = 0; i < n;) {
        u8 b = d[i++];
        if (b == 0xfe) { /* a long item: its size, its tag, its data */
            if (i >= n) break;
            i += 2 + d[i];
            continue;
        }
        int sz = (b & 3) == 3 ? 4 : b & 3;
        if (n - i < sz) break;
        unsigned v = 0;
        for (int k = 0; k < sz; ++k) v |= (unsigned)d[i + k] << 8 * k;
        int sv = sz == 1 ? (signed char)v : sz == 2 ? (short)v : (int)v;
        i += sz;
        switch (b & 0xfc) {
        case 0x04:
            page = v;
            break;
        case 0x14:
            lmin = sv;
            break;
        case 0x24: /* as Linux reads it: unsigned unless the minimum is negative */
            lmax = lmin < 0 ? sv : (int)v;
            break;
        case 0x74:
            size = v;
            break;
        case 0x94:
            count = v;
            break;
        case 0x84:
            id = v & 0xff, h->ids = 1;
            break;
        case 0xa4: /* Push, Pop */
            if (depth < 4)
                stack[depth].page = page, stack[depth].size = size, stack[depth].count = count,
                stack[depth].id = id, stack[depth].lmin = lmin, stack[depth].lmax = lmax;
            ++depth;
            break;
        case 0xb4:
            if (depth && --depth < 4)
                page = stack[depth].page, size = stack[depth].size, count = stack[depth].count,
                id = stack[depth].id, lmin = stack[depth].lmin, lmax = stack[depth].lmax;
            break;
        case 0x08: /* a usage; in 4 bytes it names its page */
            if (sz == 4) upage = v >> 16;
            if (nu < USAGES) u[nu] = v & 0xffff;
            ++nu;
            break;
        case 0x18:
            if (sz == 4) upage = v >> 16;
            umin = v & 0xffff, umax = 0xffff, has_min = 1;
            break;
        case 0x28:
            umax = v & 0xffff;
            break;
        case 0xa0: /* a collection: an application Gamepad or Joystick is a controller */
            if (v == 1 && (upage ? upage : page) == 1 && nu && (u[0] == 4 || u[0] == 5))
                h->gamepad = 1;
            if (v == 1 && (upage ? upage : page) == 1 && nu &&
                (u[0] == 6 || u[0] == 7)) /* Keyboard, Keypad */
                h->keyboard = 1;
            nu = upage = has_min = 0;
            break;
        case 0x80: { /* Input */
            unsigned fp = upage ? upage : page;
            int pad = h->gamepad && (fp == 1 || fp == 2 || fp == 9);
            if ((fp == 0x0c || fp == 7 || pad) && !(v & 1) && size && size <= 16 && count &&
                count <= 4096 && h->nf < FIELDS && (nu || has_min)) {
                struct field *f = &h->f[h->nf++];
                f->id = (u8)id, f->array = !(v & 2), f->has_min = (u8)has_min;
                f->page = (u16)fp, f->size = (u16)size, f->count = (u16)count;
                f->umin = (u16)umin, f->umax = (u16)umax, f->nu = (u16)(nu < USAGES ? nu : USAGES),
                f->cut = nu > USAGES, f->lmin = lmin, f->lmax = lmax, f->bit = bits[id];
                for (unsigned k = 0; k < f->nu; ++k) f->u[k] = (u16)u[k];
            }
            if (size <= 32 && count <= 4096) bits[id] += size * count;
            int bytes = (int)((bits[id] + 7) / 8) + h->ids;
            if (bytes > h->insize) h->insize = bytes;
        }
            /* fall through */
        case 0x90: /* Output, Feature: their locals end too */
        case 0xb0:
            nu = upage = has_min = 0;
            break;
        }
    }
}

static unsigned media_key(unsigned page, unsigned usage) {
    if (page == 0x0c)
        return usage == 0xcd || usage == 0xb0 || usage == 0xb1 ? K_PLAY
               : usage == 0xb5                                 ? K_NEXT
               : usage == 0xb6                                 ? K_PREV
                                                               : 0;
    return usage == 0xe8 ? K_PLAY : usage == 0xeb ? K_NEXT : usage == 0xea ? K_PREV : 0;
}

/* Field f's value c in report r (n bytes, after its ID) into *v: its usage, or -1 with none or past
 * the report. */
static long field_get(const struct field *f, const u8 *r, int n, unsigned c, unsigned *v) {
    unsigned bit = f->bit + c * f->size;
    *v = 0;
    if (bit + f->size > (unsigned)n * 8) return -1;
    for (unsigned k = 0; k < f->size; ++k)
        *v |= (unsigned)(r[(bit + k) / 8] >> (bit + k) % 8 & 1) << k;
    if (f->array) {
        long i = (long)*v - f->lmin;
        return f->has_min ? f->umin + i : i >= 0 && i < f->nu ? f->u[i] : -1;
    }
    /* past its list a field repeats its last usage, if the list is whole */
    return f->has_min ? f->umin + (long)c : c < f->nu ? f->u[c] : f->cut ? -1 : f->u[f->nu - 1];
}

/* The Q2's keys a remote's report r (n bytes, from its ID) holds down. */
static unsigned remote_keys(const struct hid *h, const u8 *r, int n) {
    unsigned id = 0, keys = 0, v;
    if (h->ids) {
        if (n < 1) return 0;
        id = *r++, --n;
    }
    for (const struct field *f = h->f; f < h->f + h->nf; ++f) {
        if (f->id != id) continue;
        for (unsigned c = 0; c < f->count; ++c) {
            long usage = field_get(f, r, n, c, &v);
            if (usage > 0 && (f->array || v)) keys |= media_key(f->page, (unsigned)usage);
        }
    }
    return keys;
}

/* A gamepad's report r (n bytes, from its ID) into p, by its descriptor: Button k is
 * h->bind[k - 1], the hat the D-pad, the X, Y, Z, Rx, Ry and Rz it holds, in the descriptor's
 * order, LX LY RX RY LT RT, and Brake and Accelerator LT and RT. 1 when the report holds any.
 * ponytail: the axes can't be bound; a pad that lists its sticks otherwise needs a second part to
 * its line in BUTTONS_FILE. */
static int pad_read(const struct hid *h, const u8 *r, int n, struct pad *p) {
    u16 *axis[6] = { &p->lx, &p->ly, &p->rx, &p->ry, &p->lt, &p->rt };
    unsigned id = 0, btn = 0, v, ax = 0;
    int got = 0;
    if (h->ids) {
        if (n < 1) return 0;
        id = *r++, --n;
    }
    for (const struct field *f = h->f; f < h->f + h->nf; ++f) {
        if (f->id != id || f->page == 0x0c || f->page == 7) continue;
        got = 1;
        for (unsigned c = 0; c < f->count; ++c) {
            long u = field_get(f, r, n, c, &v);
            int x = f->lmin < 0 && v >> (f->size - 1) ? (int)v - (1 << f->size) : (int)v;
            unsigned d = (unsigned)x - (unsigned)f->lmin,
                     range = (unsigned)f->lmax - (unsigned)f->lmin, slot = 6;
            if (f->page == 9 && u > 0 && u <= 32 && (f->array || v)) btn |= h->bind[u - 1];
            if (f->page == 1 && u == 0x39 && d < 8) btn |= hat[d + 1];
            if (f->page == 1 && u >= 0x30 && u <= 0x35) slot = ax++;
            if (f->page == 2 && (u == 0xc5 || u == 0xc4)) slot = u == 0xc5 ? 4 : 5;
            if (slot < 6 && f->lmin < f->lmax && d <= range) /* d wraps below the minimum */
                *axis[slot] = (u16)(d * (slot < 4 ? 65535u : 1023u) / range);
        }
    }
    if (got) p->btn = btn;
    return got;
}

/* The device's line in BUTTONS_FILE, found by the Name= in its info, as the Bluetooth list shows
 * it, into h->bind: word k names Button k's pad button, anything else none. */
static void bind_read(const char *info, struct hid *h) {
    static const char *const name[15] = { "A",    "B",  "X",  "Y",  "LB",   "RB",   "View", "Menu",
                                          "Xbox", "LS", "RS", "Up", "Down", "Left", "Right" };
    static char buf[4096];
    const char *nm = strstr(info, "\nName=");
    char key[260], *at;
    const char *dir = getenv("Q2_APP_DIR");
    char path[256];
    if (dir && *dir && snprintf(path, sizeof path, "%s/buttons", dir) >= (int)sizeof path) return;
    FILE *f = nm ? fopen(dir && *dir ? path : BUTTONS_FILE, "r") : 0;
    if (!f) return;
    buf[0] = '\n';
    buf[1 + fread(buf + 1, 1, sizeof buf - 2, f)] = 0;
    fclose(f);
    snprintf(key, sizeof key, "\n%.*s=", (int)strcspn(nm + 6, "\r\n"), nm + 6);
    if (!(at = strstr(buf, key))) return;
    at += strlen(key);
    at[strcspn(at, "\r\n")] = 0;
    int k = 0;
    for (char *w = strtok(at, " \t"); w && k < 32; w = strtok(0, " \t"), ++k) {
        h->bind[k] = 0;
        for (int i = 0; i < 15; ++i)
            if (!strcasecmp(w, name[i])) h->bind[k] = 1u << i;
    }
}

/* ---- Bluetooth ---- */

/* a link's kind: an Xbox controller, a remote, a device not read, another gamepad */
enum { PAD, REMOTE, NONE, GAMEPAD, KEYBOARD };

struct link {
    int ctrl, intr, sx, sy, kind;
    u8 mac[6];
    struct pad pad;
    struct hid hid;
    u8 keyboard_reports[256][32];
    unsigned keyboard_media[256];
};

/* A file of bluetoothd's for the device (fmt, the MAC as its %s), read whole into buf: its length,
 * or -1 with none. /mnt/data/bluetooth/<adapter>/cache/<MAC> holds its SDP records (BlueZ's
 * store_sdp_record: "0x<handle>=<hex>" lines under [ServiceRecords], each a sequence of attribute
 * IDs and values), and <adapter>/<MAC>/info its Device ID ([DeviceID] Vendor=, in decimal). */
static int bt_file(const char *fmt, const u8 *mac, char *buf, int size) {
    char m[18], pat[sizeof BT_STORE + 40];
    glob_t g;
    int n = -1;
    mac_text(mac, m);
    snprintf(pat, sizeof pat, fmt, m);
    if (glob(pat, 0, 0, &g)) return -1;
    FILE *f = fopen(g.gl_pathv[0], "r");
    if (f) n = (int)fread(buf, 1, (size_t)size - 1, f), fclose(f), buf[n] = 0;
    globfree(&g);
    return n;
}

/* An SDP data element at p (before end): its type, its value and the value's length. The next
 * element, or 0 if it runs past end. */
static const u8 *sdp_elem(const u8 *p, const u8 *end, int *type, const u8 **val, unsigned *len) {
    if (p >= end) return 0;
    int t = *p >> 3, s = *p & 7;
    unsigned n;
    ++p;
    if (t == 0)
        n = 0;
    else if (s < 5)
        n = 1u << s;
    else {
        int k = 1 << (s - 5); /* 1, 2 or 4 bytes of length */
        if (end - p < k) return 0;
        for (n = 0; k--;) n = n << 8 | *p++;
    }
    if ((unsigned)(end - p) < n) return 0;
    *type = t, *val = p, *len = n;
    return p + n;
}

/* The HID descriptor (HIDDescriptorList, attribute 0x0206: a sequence of sequences of a type,
 * 0x22 for a report descriptor, and a string) in one record, rec..end. Its length, or -1. */
static int sdp_hid_desc(const u8 *rec, const u8 *end, const u8 **desc) {
    int t;
    const u8 *v, *next;
    unsigned n;
    if (!sdp_elem(rec, end, &t, &v, &n) || t != 6) return -1;
    for (const u8 *p = v, *e = v + n; (next = sdp_elem(p, e, &t, &v, &n));) {
        int id = t == 1 && n == 2 ? v[0] << 8 | v[1] : -1;
        if (!(p = sdp_elem(next, e, &t, &v, &n))) return -1;
        if (id != 0x0206 || t != 6) continue;
        const u8 *ve = v + n;
        while ((next = sdp_elem(v, ve, &t, &v, &n))) { /* each (type, string) */
            const u8 *w = v, *we = v + n, *s;
            unsigned sn;
            int kind = -1;
            if (t == 6 && (w = sdp_elem(w, we, &t, &s, &sn)) && t == 1 && sn == 1) kind = *s;
            if (kind == 0x22 && w && sdp_elem(w, we, &t, &s, &sn) && t == 4)
                return *desc = s, (int)sn;
            v = next;
        }
        return -1;
    }
    return -1;
}

static int hexval(int c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* The device's HID report descriptor from bluetoothd's cache, into out (size bytes, cut there):
 * its length, or -1 with none cached. */
static int hid_desc(const u8 *mac, u8 *out, int size) {
    static char buf[65536];
    static u8 rec[16384];
    if (bt_file(BT_STORE "/*/cache/%s", mac, buf, sizeof buf) < 0) return -1;
    for (char *line = buf; line && *line; line = strchr(line, '\n'), line = line ? line + 1 : 0) {
        char *h = strchr(line, '=');
        if (strncmp(line, "0x", 2) || !h) continue;
        int n = 0, a, b;
        for (++h; n < (int)sizeof rec && (a = hexval(h[0])) >= 0 && (b = hexval(h[1])) >= 0; h += 2)
            rec[n++] = (u8)(a << 4 | b);
        const u8 *d;
        int len = sdp_hid_desc(rec, rec + n, &d);
        if (len < 0) continue;
        if (len > size) len = size;
        memcpy(out, d, (size_t)len);
        return len;
    }
    return -1;
}

/* Xbox One S controllers on Classic firmware drop the control channel when the host offers ERTM,
 * L2CAP's enhanced retransmission (the disable_ertm workaround xpadneo documents). The offer is
 * the stack's: the feature mask in its information response and the RFC option in its config
 * requests both follow the module's disable_ertm alone, and no socket option reaches them (a
 * SOCK_SEQPACKET channel is already basic mode), so it is set while the app runs and the old value
 * put back at its end. ERTM_SAVE keeps the old value across a crash and a restart. */
static int file_char(const char *path) {
    char c = 0;
    int fd = open(path, O_RDONLY);
    if (fd >= 0) {
        if (read(fd, &c, 1) != 1) c = 0;
        close(fd);
    }
    return c;
}

static int file_put(const char *path, const char *s) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0644),
        ok = fd >= 0 && write(fd, s, 1) == 1;
    if (fd >= 0) close(fd);
    return ok;
}

static void ertm_off(void) {
    if (file_char(ERTM_PARAM) != 'N') return say("ERTM already off");
    if (!file_put(ERTM_SAVE, "N") || !file_put(ERTM_PARAM, "1"))
        return say("can't turn ERTM off (errno %d)", errno);
    say("ERTM turned off");
}

static void ertm_restore(void) {
    if (file_char(ERTM_SAVE) == 'N' && file_put(ERTM_PARAM, "0")) say("ERTM back on");
    unlink(ERTM_SAVE);
}

static int l2_socket(void) {
    int fd = socket(AF_BT, SOCK_SEQPACKET | SOCK_CLOEXEC, BTPROTO_L2CAP);
    u8 sec[2] = { BT_SECURITY_MEDIUM, 0 };
    if (fd >= 0 && setsockopt(fd, SOL_BT, BT_SECURITY, sec, sizeof sec)) {
        say("BT_SECURITY: errno %d", errno);
        close(fd);
        return -1;
    }
    return fd;
}

static int l2_listen(u16 psm) {
    struct sockaddr_l2 a;
    memset(&a, 0, sizeof a);
    a.family = AF_BT, a.psm = psm;
    int fd = l2_socket();
    if (fd < 0) return -1;
    if (bind(fd, (void *)&a, sizeof a) || listen(fd, 2)) {
        int e = errno;
        close(fd);
        return e == EADDRINUSE ? -2 : -1;
    }
    return fd;
}

static int l2_connect(const u8 *mac, u16 psm) {
    struct sockaddr_l2 a;
    memset(&a, 0, sizeof a);
    a.family = AF_BT, a.psm = psm;
    memcpy(a.mac, mac, 6);
    int fd = l2_socket();
    if (fd >= 0 && connect(fd, (void *)&a, sizeof a)) {
        say("connect PSM %d: errno %d", psm, errno);
        close(fd);
        return -1;
    }
    return fd;
}

static int hci_open(void) {
    struct sockaddr_hci a = { AF_BT, 0, 0 };
    struct hci_filter f;
    memset(&f, 0, sizeof f);
    f.type_mask = 1u << 1 | 1u << 4;           /* commands (a PIN's reply) and events */
    f.event_mask[0] = 1u << 0x03 | 1u << 0x05; /* Connection Complete, Disconnection Complete */
    int fd = socket(AF_BT, SOCK_RAW | SOCK_CLOEXEC, BTPROTO_HCI);
    if (fd < 0) return -1;
    if (setsockopt(fd, SOL_HCI, HCI_FILTER, &f, sizeof f) || bind(fd, (void *)&a, sizeof a)) {
        close(fd);
        return -1;
    }
    return fd;
}

/* A keyboard is paired by typing a code on it, which the Q2's pairing dialog doesn't show: it knows
 * only a code to compare. mgmt, the kernel's Bluetooth management channel, tells it, for Classic
 * and LE alike (Passkey Notification); the PIN of a keyboard older than Bluetooth 2.1 is made by
 * bluetoothd and seen in the HCI command that answers with it. Each reads packet b, n bytes: 1 with
 * the code in code, 2 when a pairing or its link ended, else 0. */
static int hci_code(const u8 *b, int n, char code[17]) {
    if (n < 11 || b[0] != 1 || b[1] != 0x0d || b[2] != 0x04) return 0; /* PIN Code Request Reply */
    int len = b[10];
    if (len < 1 || len > 16 || n < 11 + len) return 0;
    for (int i = 0; i < len; ++i)
        if (b[11 + i] < '0' || b[11 + i] > '9') return 0;
    memcpy(code, b + 11, (size_t)len);
    code[len] = 0;
    return 1;
}
static int mgmt_code(const u8 *b, int n, char code[17]) { /* event, index, length, then its own */
    if (n < 6 || le16(b + 2)) return 0;                   /* hci0's */
    unsigned e = le16(b);
    if (e == 0x17 && n >= 17) {
        unsigned v = b[13] | b[14] << 8 | b[15] << 16 | (unsigned)b[16] << 24;
        if (v > 999999) return 0;
        snprintf(code, 17, "%06u", v);
        return 1;
    }
    /* New Link Key, New Long Term Key, Device Disconnected, Authentication Failed */
    return e == 0x09 || e == 0x0a || e == 0x0c || e == 0x11 ? 2 : 0;
}

/* The code into PASSKEY_FILE, whole (a temporary file renamed) and root's alone, for the screen
 * that shows it; 0 takes it away. */
static void passkey_put(const char *code) {
    static const char tmp[] = PASSKEY_FILE ".tmp";
    if (!code) {
        unlink(PASSKEY_FILE);
        return;
    }
    unlink(tmp);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
    size_t n = strlen(code);
    int ok = fd >= 0 && write(fd, code, n) == (ssize_t)n;
    if (fd >= 0) close(fd);
    if (!ok || rename(tmp, PASSKEY_FILE)) unlink(tmp), say("can't write the pairing code");
}

static void passkey_seen(int what, const char *code) {
    static char last[17];
    if (what == 2) last[0] = 0, passkey_put(0);
    if (what != 1 || !strcmp(last, code)) return; /* mgmt says it again at each digit typed */
    strcpy(last, code);
    passkey_put(code);
    say("pairing code to type: %s", code);
}

/* mgmt, and the paired LE keyboards it is asked to connect whenever they are there. The kernel
 * scans for them while they are away, as it does on any Linux. */
#define AUTOS 8
static int mgmt = -1;
static struct {
    u8 addr[7]; /* its type, 1 public or 2 random, last */
    int kept;
} autos[AUTOS];

static int mgmt_open(void) {
    struct sockaddr_hci a = { AF_BT, 0xffff, 3 }; /* no one adapter, the control channel */
    int fd = socket(AF_BT, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, BTPROTO_HCI);
    if (fd >= 0 && bind(fd, (void *)&a, sizeof a)) close(fd), fd = -1;
    return fd;
}

/* 0x33 Add Device, 0x34 Remove Device: 1 when the kernel took it */
static int mgmt_device(int op, const u8 addr[7]) {
    u8 m[14] = { (u8)op, 0, 0, 0, op == 0x33 ? 8 : 7 };
    memcpy(m + 6, addr, 7);
    m[13] = 2; /* connect it */
    size_t n = op == 0x33 ? 14 : 13;
    return dry || (mgmt >= 0 && write(mgmt, m, n) == (ssize_t)n);
}

/* The paired keyboards, as a listing finds them: first with no address, then each, then _end drops
 * those no longer there. */
static void mgmt_auto(const char *mac, int random) {
    unsigned b[6];
    u8 a[7];
    int slot = -1;
    if (!mac) {
        for (int i = 0; i < AUTOS; ++i) autos[i].kept = 0;
        return;
    }
    if (sscanf(mac, "%2x:%2x:%2x:%2x:%2x:%2x", b, b + 1, b + 2, b + 3, b + 4, b + 5) != 6) return;
    for (int i = 0; i < 6; ++i) a[i] = (u8)b[5 - i];
    a[6] = random ? 2 : 1;
    for (int i = AUTOS; i--;) {
        if (!memcmp(autos[i].addr, a, 7)) {
            autos[i].kept = 1;
            return;
        }
        if (!autos[i].addr[6]) slot = i;
    }
    if (slot < 0) return;
    if (!mgmt_device(0x33, a)) { /* asked again at the next listing */
        say("LE keyboard: the kernel won't connect it by itself");
        return;
    }
    memcpy(autos[slot].addr, a, 7), autos[slot].kept = 1;
}
static void mgmt_auto_end(void) {
    for (int i = 0; i < AUTOS; ++i)
        if (autos[i].addr[6] && !autos[i].kept)
            mgmt_device(0x34, autos[i].addr), autos[i].addr[6] = 0;
}
static void mgmt_auto_clear(void) { /* bluetoothd's start forgets them all itself */
    memset(autos, 0, sizeof autos);
}

static void mgmt_read(void) {
    u8 b[1100];
    char code[17];
    ssize_t n;
    while (mgmt >= 0 && (n = read(mgmt, b, sizeof b)) > 0)
        passkey_seen(mgmt_code(b, (int)n, code), code);
}

/* Full HID usage bitmap, including modifiers, across independent report IDs.
 * Reject short reports and rollover errors without losing the last valid state. */
static int keyboard_read(struct link *l, const u8 *r, int n, u8 keys[32], unsigned *media) {
    unsigned id = 0, v;
    if (l->hid.ids) {
        if (n < 1) return 0;
        id = *r++, --n;
    }
    u8 next[32] = { 0 };
    unsigned m = 0;
    int got = 0;
    for (const struct field *f = l->hid.f; f < l->hid.f + l->hid.nf; ++f) {
        if (f->id != id || (f->page != 7 && f->page != 0x0c)) continue;
        if (f->bit + (unsigned)f->size * f->count > (unsigned)n * 8) return 0;
        got = 1;
        for (unsigned c = 0; c < f->count; ++c) {
            long u = field_get(f, r, n, c, &v);
            if (u <= 0 || (!f->array && !v)) continue;
            if (f->has_min && (u < f->umin || u > f->umax)) continue;
            if (f->page == 7 && u <= 3) return 0;
            if (f->page == 7 && u < 256) next[u / 8] |= 1u << (u % 8);
            m |= media_key(f->page, (unsigned)u);
            if (f->page == 0x0c && (u == 0x223 || u == 0x224)) m |= K_RETURN; /* Home, Back */
        }
    }
    if (!got) return 0;
    memcpy(l->keyboard_reports[id], next, sizeof next);
    l->keyboard_media[id] = m;
    memset(keys, 0, 32);
    *media = 0;
    for (unsigned i = 0; i < 256; ++i) {
        *media |= l->keyboard_media[i];
        for (unsigned j = 0; j < 32; ++j) keys[j] |= l->keyboard_reports[i][j];
    }
    return 1;
}

/* HOGP Report characteristics omit the report ID from their value. The
 * Report Reference descriptor supplies the ID and type separately. Normalize
 * input reports for the shared Classic decoder without changing its state on
 * malformed notifications. A transport must verify the peer is bonded first. */
static int keyboard_gatt_read(struct link *l, unsigned id, unsigned type, const u8 *value, int n,
                              u8 keys[32], unsigned *media) {
    u8 framed[256];
    if (type != 1 || id > 255 || !value || n <= 0 || n > 255 || (l->hid.ids ? !id : id != 0))
        return 0;
    if (!l->hid.ids) return keyboard_read(l, value, n, keys, media);
    framed[0] = (u8)id;
    memcpy(framed + 1, value, (size_t)n);
    return keyboard_read(l, framed, n + 1, keys, media);
}

static int keyboard_down(const u8 keys[32], unsigned u) {
    return !!(keys[u / 8] & (1u << (u % 8)));
}

/* A client receives complete state, not deltas, so a dropped datagram can
 * be recovered on the next report. HID usage page 7, bytes in ascending order. */
static int keyboard_send(const u8 keys[32]) {
    struct sockaddr_un a = { AF_UNIX, KEYBOARD_SOCK };
    char line[68];
    static const char hex[] = "0123456789abcdef";
    if (ufd < 0 || dry) return 0;
    line[0] = 'k', line[1] = ' ';
    for (unsigned i = 0; i < 32; ++i) {
        line[2 + i * 2] = hex[keys[i] >> 4];
        line[3 + i * 2] = hex[keys[i] & 15];
    }
    line[66] = '\n';
    if (sendto(ufd, line, 67, MSG_DONTWAIT, (void *)&a, sizeof a) == 67) return 1;
    return errno == EAGAIN || errno == ENOBUFS;
}

static void keyboard_map(const u8 keys[32], unsigned media, struct want *w) {
    int up = keyboard_down(keys, 0x52) || keyboard_down(keys, 0x4b);
    int down = keyboard_down(keys, 0x51) || keyboard_down(keys, 0x4e);
    w->wheel = down - up;
    w->keys = media;
    if (keyboard_down(keys, 0x28) || keyboard_down(keys, 0x58)) w->keys |= K_CENTRE;
    if (keyboard_down(keys, 0x29) || keyboard_down(keys, 0x2a)) w->keys |= K_RETURN;
    if (keyboard_down(keys, 0x2c)) w->keys |= K_PLAY;
    if (keyboard_down(keys, 0x50)) w->keys |= K_PREV;
    if (keyboard_down(keys, 0x4f)) w->keys |= K_NEXT;
}

/* Where keys come from: the Classic keyboard, and each HID service or interface of the LE and the
 * USB one. They add up, as keyboards on one computer do. */
#define KB_PARTS 4
enum { KB_CLASSIC, KB_LE, KB_USB = KB_LE + KB_PARTS, KB_FROM = KB_USB + KB_PARTS };
/* The keys held now, those let go of by a change of reader, and who reads them. */
static struct {
    struct {
        u8 keys[32];
        unsigned media;
        int linked;
    } from[KB_FROM];
    u8 keys[32], mask[32];
    int app;
    long sent_at, seen_at;
} kbd;
static void keyboard_drop(struct out *o, int from, long now);

static void link_reset(struct link *l) {
    memset(l->keyboard_reports, 0, sizeof l->keyboard_reports);
    memset(l->keyboard_media, 0, sizeof l->keyboard_media);
    l->ctrl = l->intr = -1;
    memset(&l->pad, 0, sizeof l->pad);
    l->pad.lx = l->pad.ly = l->pad.rx = l->pad.ry = 0x8000; /* sticks centred until a report */
    l->sx = l->sy = 0;
}

static void link_close(struct link *l, struct out *o, const char *why) {
    char s[20];
    mac_text(l->mac, s);
    if (l->ctrl >= 0 || l->intr >= 0) say("%s gone (%s)", s, why);
    if (l->ctrl >= 0) close(l->ctrl);
    if (l->intr >= 0) close(l->intr);
    if (l->kind == KEYBOARD) keyboard_drop(o, KB_CLASSIC, now_ms());
    link_reset(l);
    raw_send(&l->pad); /* a reading game lets go too */
    out_release(o);    /* nothing stays held */
    o->raw = 0;
}

/* Whether the device is bonded: bluetoothd keeps a [LinkKey] in its info file. Only a bonded
 * device's channels are taken, so nothing that hasn't paired with the Q2 can press its keys. */
static int bonded(const u8 *mac) {
    static char info[4096];
    return bt_file(BT_STORE "/*/%s/info", mac, info, sizeof info) > 0 &&
           (!strncmp(info, "[LinkKey]\n", 10) || strstr(info, "\n[LinkKey]\n"));
}

/* What the device is, from its descriptor: with a Gamepad or Joystick from Microsoft (Device ID
 * vendor 0x045E), the Xbox decoder's; another gamepad, pad_read's, its buttons bound by
 * BUTTONS_FILE; with Consumer or Keyboard fields, a remote; anything else, not read. With no
 * descriptor cached, the Xbox decoder's when it is Microsoft's or has no Device ID at all (as the
 * PR read every device), else not read. */
static void link_kind(struct link *l) {
    static u8 d[4096];
    static char info[4096];
    static const char *name[] = { "a controller", "a remote", "not read", "a gamepad",
                                  "a keyboard" };
    char s[20];
    int n = hid_desc(l->mac, d, sizeof d);
    hid_parse(d, n < 0 ? 0 : n, &l->hid);
    if (bt_file(BT_STORE "/*/%s/info", l->mac, info, sizeof info) < 0) info[0] = 0;
    int ms = strstr(info, "\nVendor=1118\n") != 0, id = strstr(info, "[DeviceID]") != 0;
    l->kind = n < 0             ? (ms || !id ? PAD : NONE)
              : l->hid.gamepad  ? (ms ? PAD : GAMEPAD)
              : l->hid.keyboard ? KEYBOARD
              : l->hid.nf       ? REMOTE
                                : NONE;
    if (l->kind == GAMEPAD) bind_read(info, &l->hid);
    mac_text(l->mac, s);
    say("%s: %s", s, name[l->kind]);
}

/* An app that binds KEYBOARD_SOCK reads the keys; with none, they are the Q2's controls.
 * A key held while the reader changes belongs to neither until it is let go: the Enter that opens
 * an app isn't typed in it, nor the Escape that closes one Return in the menu under it. */
static void keyboard_route(struct out *o, long now) {
    struct want w;
    u8 keys[32] = { 0 }, shown[32], send[32];
    unsigned media = 0;
    for (int f = 0; f < KB_FROM; ++f) {
        for (int i = 0; i < 32; ++i) keys[i] |= kbd.from[f].keys[i];
        media |= kbd.from[f].media;
    }
    for (int i = 0; i < 32; ++i) {
        kbd.mask[i] &= keys[i];
        shown[i] = keys[i] & ~kbd.mask[i];
        /* sending is what finds an app: a new one must not see the keys held before it */
        send[i] = shown[i] & ~(kbd.app ? 0 : kbd.keys[i]);
    }
    int app = keyboard_send(send);
    if (app != kbd.app) {
        for (int i = 0; i < 32; ++i) {
            kbd.mask[i] |= kbd.keys[i] & keys[i];
            shown[i] = keys[i] & ~kbd.mask[i];
        }
        kbd.app = app;
        say(app ? "an app reads the keyboard"
                : "no app reads the keyboard: driving the Q2's controls");
    }
    memcpy(kbd.keys, keys, 32);
    if (app) {
        if (!o->raw) out_release(o), o->raw = 1;
        kbd.sent_at = now;
        if (!kbd.seen_at || now - kbd.seen_at >= SEEN_MS) file_put(SEEN, "1"), kbd.seen_at = now;
        keys_apply(o, media);
        wheel_want(o, 0, now);
        return;
    }
    if (o->raw) out_release(o), o->raw = 0;
    keyboard_map(shown, media, &w);
    keys_apply(o, w.keys);
    wheel_want(o, w.wheel, now);
}

static void keyboard_output(struct out *o, int from, const u8 keys[32], unsigned media, long now) {
    if (dry) return;
    if (!kbd.from[from].linked) kbd.from[from].linked = 1, say("first keyboard report");
    out_open(o);
    memcpy(kbd.from[from].keys, keys, 32);
    kbd.from[from].media = media;
    keyboard_route(o, now);
}

/* That keyboard went: its keys are let go. */
static void keyboard_drop(struct out *o, int from, long now) {
    if (!kbd.from[from].linked) return;
    memset(&kbd.from[from], 0, sizeof kbd.from[from]);
    keyboard_route(o, now);
    for (int f = 0; f < KB_FROM; ++f)
        if (kbd.from[f].linked) return;
    out_release(o), o->raw = 0;
    memset(&kbd, 0, sizeof kbd);
}

/* A keyboard reports changes alone, and an app lets go of keys it hears nothing of (q2_keyboard.h:
 * 1.5 s), so a held key's snapshot is sent again. The ms until the next, or -1 with none due. */
static int keyboard_tick(struct out *o, long now) {
    static const u8 none[32];
    if (!kbd.app || !memcmp(kbd.keys, none, 32)) return -1;
    if (now - kbd.sent_at >= HELD_MS) {
        keyboard_route(o, now);
        if (!kbd.app) return -1;
    }
    return (int)(kbd.sent_at + HELD_MS - now);
}

static void report(struct link *l, struct out *o, const u8 *buf, int n, long now) {
    if (n < 2 || buf[0] != 0xa1) return; /* DATA | Input */
    if (l->kind == KEYBOARD) {
        u8 keys[32];
        unsigned media;
        if (!keyboard_read(l, buf + 1, n - 1, keys, &media)) {
            if (verbose || dry) say("keyboard report ignored (%d bytes)", n - 1);
            return;
        }
        if (verbose || dry) say("keyboard report accepted (%d bytes), media %x", n - 1, media);
        if (dry) return;
        keyboard_output(o, KB_CLASSIC, keys, media, now);
        return;
    }
    /* a remote presses its keys, held as it holds them; no game feed */
    if (l->kind == REMOTE || l->kind == NONE) {
        unsigned k = l->kind == REMOTE ? remote_keys(&l->hid, buf + 1, n - 1) : 0;
        if (verbose || dry) say("report %02x, %d bytes -> keys %x", buf[1], n - 1, k);
        out_open(o);
        if (l->kind == REMOTE) keys_apply(o, k);
        return;
    }
    int changed = l->kind == PAD ? xbox_decode(buf + 1, n - 1, &l->pad)
                                 : pad_read(&l->hid, buf + 1, n - 1, &l->pad);
    struct want w;
    map_pad(&l->pad, &l->sx, &l->sy, &w);
    if (verbose || dry) {
        char s[3 * 64 + 1];
        int k = 0;
        for (int i = 1; i < n && i <= 64; ++i) k += snprintf(s + k, 4, "%02x ", buf[i]);
        s[k] = 0;
        if (changed)
            say("%s| btn %04x L %04x,%04x R %04x,%04x T %u,%u -> wheel %d keys %x", s, l->pad.btn,
                l->pad.lx, l->pad.ly, l->pad.rx, l->pad.ry, l->pad.lt, l->pad.rt, w.wheel, w.keys);
        else
            say("%s| (not decoded)", s);
    }
    if (!changed) return;
    out_open(o);
    if (raw_send(&l->pad)) {
        static long seen_at;
        if (!o->raw) out_release(o), o->raw = 1, say("a game reads the controller");
        /* the game's input never reaches demo, whose game host ends a game idle for 2 minutes:
         * SEEN's new mtime tells it the controller is in use */
        if (!seen_at || now - seen_at >= SEEN_MS) {
            file_put(SEEN, "1");
            seen_at = now;
        }
        keys_apply(o, l->pad.btn & B_GUIDE ? K_RETURN : 0);
        return;
    }
    if (o->raw)
        out_release(o), o->raw = 0, say("no game reads the controller: driving the Q2's controls");
    keys_apply(o, w.keys);
    wheel_want(o, w.wheel, now);
}

#include "keyboard-le.h"
#include "keyboard-usb.h"

#ifndef NO_MAIN
static void on_term(int sig) { quit = sig; }

int main(int argc, char **argv) {
    struct out o;
    struct link l;
    int clear = 0;
    memset(&o, 0, sizeof o);
    memset(&l, 0, sizeof l);
    link_reset(&l);
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "-v"))
            verbose = 1;
        else if (!strcmp(argv[i], "-n"))
            dry = 1;
        else if (!strcmp(argv[i], "-c"))
            clear = 1;
        else
            return say("usage: q2-devices [-v] [-n] [-c]"), 2;
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_term; /* no SA_RESTART: poll returns at once */
    sigaction(SIGTERM, &sa, 0);
    sigaction(SIGINT, &sa, 0);
    signal(SIGPIPE, SIG_IGN);
    ufd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    o.keyfd = o.wheelfd = -1;
    out_open(&o);
    if (clear) out_clear(&o);
    ertm_off();
    passkey_put(0); /* a run that crashed may have left one */
    /* Q2 Pod starts the app when Bluetooth turns on and stops it when Bluetooth turns off. The
     * Q2's bluetoothd has no input plugin, so the HID PSMs are free; hci0 comes with rtk_hciattach,
     * maybe after the start: both are retried until there. */
    int lc = -1, li = -1, hci = -1, said = 0;
    long retry_at = 0;
    say("started%s", dry ? ", printing only" : "");

    int pend = 0; /* a HID device linked: connect out at pend_at unless it connects in */
    u8 pend_mac[6] = { 0 };
    long pend_at = 0;

    while (!quit) {
        long now = now_ms();
        if ((lc < 0 || li < 0 || hci < 0) && now >= retry_at) {
            if (mgmt < 0) mgmt = mgmt_open();
            if (lc < 0) lc = l2_listen(PSM_CTRL);
            if (li < 0) li = l2_listen(PSM_INTR);
            if (lc == -2 || li == -2) {
                if (!(said & 1)) say("PSM 17/19 taken: retrying");
                said |= 1;
            } else if (lc >= 0 && li >= 0 && !(said & 2)) {
                say("listening for devices");
                said |= 2;
            }
            if (lc < -1 || li < -1) lc = lc < 0 ? -1 : lc, li = li < 0 ? -1 : li;
            if (hci < 0 && (hci = hci_open()) >= 0) say("Bluetooth is up");
            retry_at = now + RETRY_MS;
        }
        if (pend && now >= pend_at) {
            u8 desc[8];
            pend = 0;
            /* looked up now: a link's first records are stored after its pairing's SDP search */
            if (l.ctrl < 0 && bonded(pend_mac) && hid_desc(pend_mac, desc, sizeof desc) >= 0) {
                char s[20];
                mac_text(pend_mac, s);
                int c = l2_connect(pend_mac, PSM_CTRL),
                    d = c < 0 ? -1 : l2_connect(pend_mac, PSM_INTR);
                if (d >= 0)
                    l.ctrl = c, l.intr = d, memcpy(l.mac, pend_mac, 6), say("%s connected", s),
                    link_kind(&l);
                else if (c >= 0)
                    close(c);
            }
        }
        mgmt_read();
        int due[] = { le_poll(&o, now), usb_poll(&o, now), keyboard_tick(&o, now) };
        int wait = wheel_run(&o, now);
        for (int i = 0; i < 3; ++i)
            if (due[i] >= 0 && (wait < 0 || due[i] < wait)) wait = due[i];
        if (lc < 0 || li < 0 || hci < 0) {
            long t = retry_at - now;
            if (wait < 0 || t < wait) wait = t < 0 ? 0 : (int)t;
        }
        if (pend) {
            long t = pend_at - now;
            if (wait < 0 || t < wait) wait = t < 0 ? 0 : (int)t;
        }
        struct pollfd p[9] = {
            { lc, POLLIN, 0 },     { li, POLLIN, 0 },
            { hci, POLLIN, 0 },    { l.ctrl, POLLIN, 0 },
            { l.intr, POLLIN, 0 }, { mgmt, POLLIN, 0 }, /* these four are read above */
            { le.fd, POLLIN, 0 },  { usb.uevent, POLLIN, 0 },
            { usb.fd, POLLOUT, 0 }
        };
        if (poll(p, 9, wait) < 0) continue;
        now = now_ms();
        u8 buf[256];
        struct sockaddr_l2 a;
        socklen_t al = sizeof a;
        if (p[0].revents & POLLIN) { /* a device reconnecting: control first */
            int fd = accept4(lc, (void *)&a, &al, SOCK_CLOEXEC);
            if (fd >= 0) {
                char s[20];
                mac_text(a.mac, s);
                if (!bonded(a.mac)) { /* the link there stays */
                    say("%s opened control, not bonded: closed", s);
                    close(fd);
                    continue;
                }
                if (l.ctrl >= 0) link_close(&l, &o, "replaced");
                l.ctrl = fd, memcpy(l.mac, a.mac, 6), link_kind(&l);
                say("%s opened control", s);
                pend = 0;
            }
            continue; /* the link's fds may have changed: poll again before reading them */
        }
        if (p[1].revents & POLLIN) {
            al = sizeof a;
            int fd = accept4(li, (void *)&a, &al, SOCK_CLOEXEC);
            if (fd >= 0) {
                char s[20];
                mac_text(a.mac, s);
                if (l.ctrl >= 0 && l.intr < 0 && !memcmp(a.mac, l.mac, 6)) {
                    l.intr = fd, say("%s connected in", s);
                } else {
                    say("%s opened interrupt with no control: closed", s);
                    close(fd);
                }
            }
            continue;
        }
        if (p[2].revents & POLLIN) {
            int n = (int)read(hci, buf, sizeof buf);
            char s[20];
            if (n <= 0) { /* hci0 went: retry */
                say("Bluetooth is down");
                close(hci), hci = -1, retry_at = now + RETRY_MS;
                continue;
            }
            char code[17];
            passkey_seen(hci_code(buf, n, code), code);
            /* 04 03 0b status handle(2) bdaddr(6) link_type enc: a new ACL link */
            if (n >= 14 && buf[0] == 4 && buf[1] == 0x03) {
                mac_text(buf + 6, s);
                say("link %s: status 0x%02x type %d", s, buf[3], buf[12]);
                if (!buf[3] && buf[12] == 1 && l.ctrl < 0)
                    pend = 1, memcpy(pend_mac, buf + 6, 6), pend_at = now + CONNECT_DELAY_MS;
            }
            if (n >= 7 && buf[0] == 4 && buf[1] == 0x05) /* status handle(2) reason */
                say("link handle %d dropped: reason 0x%02x", buf[4] | (buf[5] & 0x0f) << 8, buf[6]);
        }
        if (p[3].revents & (POLLIN | POLLERR | POLLHUP)) {
            int n = (int)read(l.ctrl, buf, sizeof buf);
            if (n <= 0) {
                char why[64];
                snprintf(why, sizeof why, "control closed, read %d errno %d", n, n < 0 ? errno : 0);
                link_close(&l, &o, why);
            } else if (verbose || dry) {
                say("control: %d bytes, first %02x", n, buf[0]);
            }
            if (n > 0 && buf[0] == 0x15) link_close(&l, &o, "unplugged");
        }
        if (l.intr >= 0 && (p[4].revents & (POLLIN | POLLERR | POLLHUP))) {
            int n = (int)read(l.intr, buf, sizeof buf);
            if (n <= 0) {
                char why[64];
                snprintf(why, sizeof why, "interrupt closed, read %d errno %d", n,
                         n < 0 ? errno : 0);
                link_close(&l, &o, why);
            } else
                report(&l, &o, buf, n, now);
        }
    }
    le_close(now_ms());
    usb_detach(&o, "stopped", now_ms());
    mgmt_auto(0, 0), mgmt_auto_end();
    link_close(&l, &o, "stopped");
    passkey_put(0);
    ertm_restore();
    say("stopped");
    return 0;
}
#endif
