/* The checks of src/devices.c, on this computer (no Bluetooth, no Q2): the Xbox decoder, the
 * mapping, the wheel finger, the hand-over to a game that reads the controller, bluetoothd's cache,
 * the ERTM switch and another gamepad read by its descriptor. The firmware side is modelled as
 * tools/q2remote.py drives it: a tick per WHEEL_UNITS (28) of travel at 50%, positive (next) as x
 * falls, carried across samples while the finger is down. */
#define NO_MAIN
#define DIR "/tmp/q2-devices-check"
#define PAD_SOCK DIR "/pad"
#define SEEN DIR "/seen"
#define CONFIG_INI DIR "/config.ini"
#define BT_STORE DIR "/bluetooth"
#define ERTM_PARAM DIR "/disable_ertm"
#define ERTM_SAVE DIR "/ertm"
#define BUTTONS_FILE DIR "/buttons"
#define BROWSE_SOCKET DIR "/browse.sock"
#define CAPS DIR "/caps"
#define USB_SYS DIR "/usb"
#define USB_DEV DIR "/usbdev"
#define usb_ioctl fake_usb
static int fake_usb(int fd, unsigned long req, void *arg);
#include "../src/devices.c"

static int fails, checks;
#define CHECK(c, ...)                                                                              \
    do {                                                                                           \
        ++checks;                                                                                  \
        if (!(c)) {                                                                                \
            ++fails;                                                                               \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                            \
            printf(__VA_ARGS__);                                                                   \
            printf("\n");                                                                          \
        }                                                                                          \
    } while (0)

static int wheel_pipe[2], key_pipe[2];

/* The firmware's view: ticks from the samples written since the last call. */
static int fw_ticks(int *down, int *x0, int *acc) {
    struct input_event e[256];
    int n = (int)read(wheel_pipe[0], e, sizeof e) / (int)sizeof e[0], ticks = 0;
    for (int i = 0; i < n; ++i) {
        if (e[i].type == EV_KEY && e[i].code == BTN_TOUCH) {
            *down = e[i].value;
            if (!*down) *acc = 0, *x0 = -1;
        }
        if (e[i].type == EV_ABS && e[i].code == ABS_X) {
            if (*x0 >= 0) {
                int d = *x0 - e[i].value; /* falling x is next (+) */
                if (d > 100) d -= 200;
                if (d < -100) d += 200;
                *acc += d * 16;
                while (*acc >= 28 * 16) *acc -= 28 * 16, ++ticks;
                while (*acc <= -28 * 16) *acc += 28 * 16, --ticks;
            }
            *x0 = e[i].value;
        }
    }
    return ticks;
}

static int key_log(char *s) { /* "+116 -116 " */
    struct input_event e[64];
    int n = (int)read(key_pipe[0], e, sizeof e) / (int)sizeof e[0], k = 0;
    s[0] = 0;
    for (int i = 0; i < n; ++i)
        if (e[i].type == EV_KEY) k += sprintf(s + k, "%c%d ", e[i].value ? '+' : '-', e[i].code);
    return k;
}

static u8 rep[18];
static void set_report(int hat, u8 b14, u8 b15, u16 lx, u16 ly) {
    memset(rep, 0, sizeof rep);
    rep[0] = 0xa1, rep[1] = 0x01;
    rep[2] = (u8)lx, rep[3] = (u8)(lx >> 8), rep[4] = (u8)ly, rep[5] = (u8)(ly >> 8);
    rep[6] = rep[8] = 0x00, rep[7] = rep[9] = 0x80;
    rep[14] = (u8)hat, rep[15] = b14, rep[16] = b15;
}

/* Run the finger from t to t+ms in 1 ms steps, as the main loop would, and count ticks. */
static int run(struct out *o, long *t, int ms, int *down, int *x0, int *acc) {
    int ticks = 0;
    for (long end = *t + ms; *t < end; ++*t) {
        wheel_run(o, *t);
        ticks += fw_ticks(down, x0, acc);
    }
    return ticks;
}

static void put(const char *path, const char *s) {
    FILE *f = fopen(path, "w");
    if (f) fputs(s, f), fclose(f);
}

/* An SDP record as bluetoothd stores it: attribute 0x0001 (a class list) and 0x0206 holding the
 * descriptor d, as hex. */
static void record_hex(const u8 *d, int n, char *hex) {
    u8 r[512];
    int k = 0;
    r[k++] = 0x35, k++;                          /* the record, a sequence (length below) */
    r[k++] = 0x09, r[k++] = 0x00, r[k++] = 0x01; /* ServiceClassIDList */
    r[k++] = 0x35, r[k++] = 3, r[k++] = 0x19, r[k++] = 0x11, r[k++] = 0x24; /* HID */
    r[k++] = 0x09, r[k++] = 0x02, r[k++] = 0x06;                            /* HIDDescriptorList */
    r[k++] = 0x35, r[k++] = (u8)(n + 6), r[k++] = 0x35, r[k++] = (u8)(n + 4);
    r[k++] = 0x08, r[k++] = 0x22, r[k++] = 0x25, r[k++] = (u8)n;
    memcpy(r + k, d, (size_t)n), k += n;
    r[1] = (u8)(k - 2);
    for (int i = 0; i < k; ++i) sprintf(hex + 2 * i, "%02X", r[i]);
}

/* A remote over a link: the report's keys down, then up. */
static void remote_case(const char *what, const u8 *desc, int dn, const u8 *down, const u8 *up,
                        int rn, const char *want) {
    struct out o;
    struct link l;
    char s[256];
    u8 rep[32];
    memset(&o, 0, sizeof o);
    link_reset(&l);
    o.keyfd = key_pipe[1], o.wheelfd = wheel_pipe[1];
    hid_parse(desc, dn, &l.hid);
    l.kind = l.hid.gamepad ? PAD : l.hid.nf ? REMOTE : NONE;
    CHECK(l.kind == REMOTE, "%s: kind %d", what, l.kind);
    rep[0] = 0xa1;
    memcpy(rep + 1, down, (size_t)rn);
    report(&l, &o, rep, rn + 1, 0);
    memcpy(rep + 1, up, (size_t)rn);
    report(&l, &o, rep, rn + 1, 0);
    key_log(s);
    CHECK(!strcmp(s, want), "%s: %s", what, s);
}

/* Another gamepad: report 1 holds X Y (0 to 255, its maximum the one byte ff), Z Rz (-127 to 127),
 * the hat, 14 buttons and Rx Ry (the triggers); report 2 a Consumer key, no pad field. */
static const u8 pad_desc[] = {
    0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x00, 0x25, 0xff,
    0x75, 0x08, 0x95, 0x02, 0x81, 0x02, 0x09, 0x32, 0x09, 0x35, 0x15, 0x81, 0x25, 0x7f, 0x95, 0x02,
    0x81, 0x02, 0x09, 0x39, 0x15, 0x00, 0x25, 0x07, 0x75, 0x04, 0x95, 0x01, 0x81, 0x42, 0x05, 0x09,
    0x19, 0x01, 0x29, 0x0e, 0x25, 0x01, 0x75, 0x01, 0x95, 0x0e, 0x81, 0x02, 0x75, 0x06, 0x95, 0x01,
    0x81, 0x03, 0x05, 0x01, 0x09, 0x33, 0x09, 0x34, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x02, 0x81,
    0x02, 0xc0, 0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x02, 0x0a, 0x23, 0x02, 0x25, 0x01, 0x75,
    0x01, 0x95, 0x01, 0x81, 0x02, 0x75, 0x07, 0x81, 0x03, 0xc0
};

/* a keyboard (the boot layout) sending its media keys */
static const u8 kb[] = { 0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7,
                         0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01,
                         0x75, 0x08, 0x81, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x26, 0xff,
                         0x00, 0x05, 0x07, 0x19, 0x00, 0x2a, 0xff, 0x00, 0x81, 0x00, 0xc0 };

static void remotes(void) {
    /* Consumer Control, report 3: one 16-bit usage, an array (the common remote) */
    static const u8 cc[] = { 0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x03, 0x15,
                             0x00, 0x26, 0xff, 0x03, 0x19, 0x00, 0x2a, 0xff, 0x03,
                             0x75, 0x10, 0x95, 0x01, 0x81, 0x00, 0xc0 };
    remote_case("consumer array", cc, sizeof cc, (const u8 *)"\x03\xcd\x00",
                (const u8 *)"\x03\x00\x00", 3, "+108 -108 ");
    remote_case("consumer next", cc, sizeof cc, (const u8 *)"\x03\xb5\x00",
                (const u8 *)"\x03\x00\x00", 3, "+163 -163 ");
    remote_case("consumer volume", cc, sizeof cc, (const u8 *)"\x03\xe9\x00",
                (const u8 *)"\x03\x00\x00", 3, "");
    remote_case("menu select", cc, sizeof cc, (const u8 *)"\x03\x41\x00",
                (const u8 *)"\x03\x00\x00", 3, "+116 -116 ");
    remote_case("menu left", cc, sizeof cc, (const u8 *)"\x03\x44\x00", (const u8 *)"\x03\x00\x00",
                3, "+165 -165 ");
    remote_case("back", cc, sizeof cc, (const u8 *)"\x03\x24\x02", (const u8 *)"\x03\x00\x00", 3,
                "+103 -103 ");
    remote_case("another report", cc, sizeof cc, (const u8 *)"\x04\xcd\x00",
                (const u8 *)"\x04\x00\x00", 3, "");
    /* a bitmap of usages, no report ID: Vol+, Vol-, Play/Pause, Next, Prev, then 3 bits pad */
    static const u8 bm[] = { 0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x15, 0x00, 0x25, 0x01, 0x75,
                             0x01, 0x95, 0x05, 0x09, 0xe9, 0x09, 0xea, 0x09, 0xcd, 0x09, 0xb5,
                             0x09, 0xb6, 0x81, 0x02, 0x95, 0x03, 0x81, 0x01, 0xc0 };
    remote_case("bitmap prev", bm, sizeof bm, (const u8 *)"\x10", (const u8 *)"\x00", 1,
                "+165 -165 ");
    remote_case("bitmap play+next", bm, sizeof bm, (const u8 *)"\x0c", (const u8 *)"\x00", 1,
                "+108 +163 -108 -163 ");
    /* the same, in 4-byte usages naming their page under a Generic Desktop page */
    static const u8 ext[] = { 0x05, 0x01, 0x0b, 0x01, 0x00, 0x0c, 0x00, 0xa1, 0x01, 0x15,
                              0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x0b, 0xcd, 0x00,
                              0x0c, 0x00, 0x81, 0x02, 0x95, 0x07, 0x81, 0x01, 0xc0 };
    remote_case("extended usage", ext, sizeof ext, (const u8 *)"\x01", (const u8 *)"\x00", 1,
                "+108 -108 ");
    remote_case("keyboard next", kb, sizeof kb, (const u8 *)"\x00\x00\xeb\x00\x00\x00\x00\x00",
                (const u8 *)"\0\0\0\0\0\0\0\0", 8, "+163 -163 ");
    remote_case("keyboard play", kb, sizeof kb, (const u8 *)"\x02\x00\x04\xe8\x00\x00\x00\x00",
                (const u8 *)"\0\0\0\0\0\0\0\0", 8, "+108 -108 ");
    /* twelve usages, one bit each: keys past eight still count */
    static const u8 b12[] = { 0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x15, 0x00, 0x25,
                              0x01, 0x75, 0x01, 0x95, 0x0c, 0x09, 0x30, 0x09, 0x40,
                              0x09, 0x41, 0x09, 0x42, 0x09, 0x43, 0x09, 0x44, 0x09,
                              0x45, 0x09, 0xb5, 0x09, 0xcd, 0x09, 0xb6, 0x09, 0xe9,
                              0x09, 0xea, 0x81, 0x02, 0x95, 0x04, 0x81, 0x01, 0xc0 };
    remote_case("12 usages, the 8th", b12, sizeof b12, (const u8 *)"\x80\x00",
                (const u8 *)"\x00\x00", 2, "+163 -163 ");
    remote_case("12 usages, the 9th", b12, sizeof b12, (const u8 *)"\x00\x01",
                (const u8 *)"\x00\x00", 2, "+108 -108 ");
    /* a controller's descriptor (a Gamepad, and a Consumer report for its Xbox button) */
    static const u8 gp[] = { 0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0x85, 0x01, 0xc0,
                             0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x02, 0x0a,
                             0x23, 0x02, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02, 0xc0 };
    struct hid h;
    hid_parse(gp, sizeof gp, &h);
    CHECK(h.gamepad, "gamepad");
    static const u8 mouse[] = { 0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x75,
                                0x08, 0x95, 0x03, 0x81, 0x06, 0xc0 };
    hid_parse(mouse, sizeof mouse, &h);
    CHECK(!h.gamepad && !h.nf, "mouse");
    /* every cut and noise, descriptors and reports, under ASan: never past their ends */
    srand(2);
    for (int i = 0; i < 60000; ++i) {
        int dn = rand() % 112, rn = rand() % 12;
        const u8 *base = i % 3 == 2 ? pad_desc : i % 3 ? kb : cc;
        int bn = i % 3 == 2 ? (int)sizeof pad_desc : i % 3 ? (int)sizeof kb : (int)sizeof cc;
        u8 *d = malloc((size_t)dn + 1), *r = malloc((size_t)rn + 1);
        struct pad p;
        for (int j = 0; j < dn; ++j) d[j] = j < bn && rand() % 4 ? base[j] : (u8)rand();
        for (int j = 0; j < rn; ++j) r[j] = (u8)rand();
        hid_parse(d, dn, &h);
        struct keyset down;
        remote_keys(&h, r, rn, &down);
        pad_read(&h, r, rn, &p);
        free(d), free(r);
    }
}

/* Another gamepad through a link: its fields as the pad's, its buttons by BUTTONS_FILE; the same
 * layout from Microsoft stays the Xbox decoder's. */
static void gamepads(void) {
    struct out o;
    struct link l;
    char s[256], hex[600], file[700];
    memset(&o, 0, sizeof o);
    o.keyfd = key_pipe[1], o.wheelfd = wheel_pipe[1];
    link_reset(&l);
    hid_parse(pad_desc, sizeof pad_desc, &l.hid);
    l.kind = GAMEPAD;
    u8 on[] = { 0xa1, 0x01, 0xff, 0x80, 0x81, 0x7f, 0x12, 0, 0, 0xff, 0 }; /* button 1, hat right */
    report(&l, &o, on, sizeof on, 0);
    CHECK(l.pad.btn == (B_A | D_RIGHT) && l.pad.lx == 65535 && l.pad.ly == 32896 && !l.pad.rx &&
              l.pad.ry == 65535 && l.pad.lt == 1023 && !l.pad.rt,
          "gamepad: btn %x L %u,%u R %u,%u T %u,%u", l.pad.btn, l.pad.lx, l.pad.ly, l.pad.rx,
          l.pad.ry, l.pad.lt, l.pad.rt);
    u8 other[] = { 0xa1, 0x02, 0x01 };
    report(&l, &o, other, sizeof other, 0);
    CHECK(l.pad.btn == (B_A | D_RIGHT), "report 2 let go: btn %x", l.pad.btn);
    u8 off[] = { 0xa1, 0x01, 0x80, 0x80, 0, 0, 0x08, 0, 0, 0, 0 };
    report(&l, &o, off, sizeof off, 0);
    key_log(s);
    CHECK(!strcmp(s, "+116 +163 -116 -163 "), "gamepad keys: %s", s);
    /* its line, by the Name= in its info: button 1 B, 2 none, 3 A, the rest as before (8 Menu,
     * 12 none) */
    if (system("mkdir -p " DIR "/.q2/apps/devices")) exit(1);
    setenv("Q2_APP_DIR", DIR "/.q2/apps/devices", 1);
    put(DIR "/.q2/apps/devices/buttons", "Other Pad=Xbox\r\nTest Pad=B - A\r\n");
    u8 mac[6] = { 0x66, 0x55, 0x44, 0x33, 0x22, 0x11 };
    record_hex(pad_desc, sizeof pad_desc, hex);
    snprintf(file, sizeof file, "[ServiceRecords]\n0x00010001=%s\n", hex);
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/cache/11:22:33:44:55:66", file);
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/11:22:33:44:55:66/info",
        "[General]\nName=Test Pad\n\n[DeviceID]\nVendor=1356\n");
    memcpy(l.mac, mac, 6);
    link_kind(&l);
    u8 three[] = { 0xa1, 0x01, 0x80, 0x80, 0, 0, 0x78, 0x88, 0, 0, 0 }; /* buttons 1-3, 8, 12 */
    report(&l, &o, three, sizeof three, 0);
    CHECK(l.kind == GAMEPAD && l.pad.btn == (B_A | B_B | B_MENU), "bound: kind %d btn %x", l.kind,
          l.pad.btn);
    report(&l, &o, off, sizeof off, 0);
    key_log(s);
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/11:22:33:44:55:66/info",
        "[General]\nName=Test Pad\n\n[DeviceID]\nVendor=1118\n");
    link_kind(&l);
    CHECK(l.kind == PAD, "Microsoft's whole layout: %d", l.kind);
    /* Brake and Accelerator are LT and RT by their usages, in either order */
    static const u8 sim[] = { 0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0x05, 0x02,
                              0x09, 0xc4, 0x09, 0xc5, 0x15, 0x00, 0x26, 0xff,
                              0x03, 0x75, 0x0a, 0x95, 0x02, 0x81, 0x02, 0xc0 };
    hid_parse(sim, sizeof sim, &l.hid);
    pad_read(&l.hid, (const u8 *)"\xff\x03\x00", 3, &l.pad);
    CHECK(!l.pad.lt && l.pad.rt == 1023, "brake, accelerator: %u, %u", l.pad.lt, l.pad.rt);
}

static int edit_open(void) {
    struct sockaddr_un a = { AF_UNIX, TYPING_SOCKET };
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    unlink(TYPING_SOCKET);
    CHECK(fd >= 0 && !bind(fd, (void *)&a, sizeof a), "open edit");
    return fd;
}

static void controllers(void) {
    struct link l = { .mac = { 0x66, 0x55, 0x44, 0x33, 0x22, 0x11 } };
    struct out o = { .keyfd = key_pipe[1], .wheelfd = wheel_pipe[1] };
    link_reset(&l);
    const char *info = BT_STORE "/AA:BB:CC:DD:EE:FF/11:22:33:44:55:66/info";
    static const int products[] = { 0x05c4, 0x09cc, 0x0ce6, 0x0df2 };
    char s[256];
    u8 r[] = { 0xa1, 1, 128, 128, 0, 0, 0x28, 0, 0, 0, 0 };
    for (int i = 0; i < 4; ++i) {
        snprintf(s, sizeof s, "[General]\nName=Pad\n[DeviceID]\nVendor=1356\nProduct=%d\n",
                 products[i]);
        put(info, s);
        link_kind(&l); /* the same basic report layout as pad_desc */
        r[6] = 0x28, r[7] = r[8] = 0;
        report(&l, &o, r, sizeof r, 0);
        CHECK(l.kind == GAMEPAD && l.pad.btn == B_A && o.keys == K_CENTRE, "Cross %04x: %x",
              products[i], l.pad.btn);
        r[6] = 0x58, r[7] = 0x30, r[8] = 1;
        report(&l, &o, r, sizeof r, 0);
        CHECK(l.pad.btn == (B_X | B_B | B_VIEW | B_MENU | B_GUIDE), "Sony buttons %04x: %x",
              products[i], l.pad.btn);
    }
    put(BUTTONS_FILE, "Pad=- B\n");
    link_kind(&l);
    r[6] = 0x38, r[7] = r[8] = 0;
    report(&l, &o, r, sizeof r, 0);
    CHECK(l.pad.btn == B_B, "override Sony defaults: %x", l.pad.btn);
    release_input(&o, &o.bt, 0);
    key_log(s);
    unlink(BUTTONS_FILE);

    /* Separate D-pad bits, a button bank on a second report and axes on both. */
    static const u8 split[] = { 5,    1,    9, 5,    0xa1, 1,    0x85, 1,    0x15, 0,    0x25,
                                255,  0x75, 8, 0x95, 1,    9,    0x30, 0x81, 2,    0xa4, 0x25,
                                1,    0x75, 1, 0x95, 4,    0x19, 0x90, 0x29, 0x93, 0x81, 2,
                                0x95, 2,    9, 0x3d, 9,    0x3e, 0x81, 2,    0x81, 3,    0xb4,
                                0x85, 2,    9, 0x31, 0x81, 2,    5,    9,    0x75, 1,    0x95,
                                8,    0x25, 1, 0x19, 1,    0x29, 8,    0x81, 2,    0xc0 };
    CHECK(le_map(&l, &o, "10:20:30:40:50:60", split, sizeof split) && l.kind == GAMEPAD,
          "LE controller");
    le_report(&l, &o, 1, (const u8 *)"\x80\x34", 2);
    le_report(&l, &o, 2, (const u8 *)"\x90\x01", 2);
    CHECK(l.pad.btn == (D_RIGHT | B_A | B_VIEW | B_MENU) && l.pad.lx == 32896 && l.pad.ly == 37008,
          "split: %x, %u %u", l.pad.btn, l.pad.lx, l.pad.ly);
    le_report(&l, &o, 1, (const u8 *)"\x80\x08", 2);
    CHECK(l.pad.btn == (D_LEFT | B_A), "D-pad left lost A: %x", l.pad.btn);
    le_lost(&l, &o);
    CHECK(!o.keys && !l.pad.btn, "controller held after LE loss");
    key_log(s);
    static const u8 four[] = { 5,    1, 9,    5, 0xa1, 1, 9,    0x39, 0x15, 1,
                               0x25, 4, 0x75, 4, 0x95, 1, 0x81, 0x42, 0xc0 };
    hid_parse(four, sizeof four, &l.hid);
    static const unsigned dirs[] = { 0, D_UP, D_RIGHT, D_DOWN, D_LEFT, 0 };
    for (u8 d = 0; d < 6; ++d)
        CHECK(pad_read(&l.hid, &d, 1, &l.pad) && l.pad.btn == dirs[d], "4-way hat %d", d);
}

static int edit_key(int fd) {
    u8 b[2];
    return recv(fd, b, sizeof b, 0) == 1 ? b[0] : -1;
}

static void keyboards(void) {
    struct link l = { 0 };
    struct out o = { .keyfd = key_pipe[1], .wheelfd = wheel_pipe[1] };
    char s[256];
    link_reset(&l);
    hid_parse(kb, sizeof kb, &l.hid);
    l.kind = REMOTE;
    u8 r[] = { 0xa1, 0, 0, 0x28, 0, 0, 0, 0, 0 }, up[] = { 0xa1, 0, 0, 0, 0, 0, 0, 0, 0 };
    long t = 1000;
    report(&l, &o, r, sizeof r, t);
    int edit = edit_open();
    report(&l, &o, r, sizeof r, t);
    report(&l, &o, up, sizeof up, t);
    key_log(s);
    CHECK(!strcmp(s, "+116 -116 ") && edit_key(edit) < 0, "opening key submitted the edit");
    static const struct {
        u8 mods, key, want;
    } cases[] = { { 0, 4, 'a' },    { 2, 4, 'A' },    { 32, 0x1e, '!' }, { 0, 0x27, '0' },
                  { 0, 0x2c, ' ' }, { 2, 0x34, '"' }, { 0, 0x38, '/' },  { 0, 0x61, '9' },
                  { 0, 0x39, 0 },   { 0, 0x1d, 'Z' }, { 2, 0x1d, 'z' },  { 1, 4, 0 },
                  { 4, 5, 0 },      { 0x80, 6, 0 },   { 0, 0x39, 0 },    { 0, 0x2a, 8 },
                  { 0, 0x50, 2 },   { 0, 0x4f, 6 },   { 0, 0x4a, 1 },    { 0, 0x4d, 5 },
                  { 0, 0x52, 1 },   { 0, 0x51, 5 },   { 0, 0x28, 13 },   { 0, 0x58, 13 },
                  { 0, 0x29, 27 },  { 0, 0x4b, 1 },   { 0, 0x4e, 5 } };
    for (unsigned i = 0; i < sizeof cases / sizeof *cases; ++i) {
        r[1] = cases[i].mods, r[3] = cases[i].key;
        report(&l, &o, r, sizeof r, t);
        report(&l, &o, r, sizeof r, t);
        if (cases[i].want == 13 || cases[i].want == 27)
            CHECK(keyboard_repeat(&l.kb, t + 500) < 0, "submit or cancel repeated");
        report(&l, &o, up, sizeof up, t);
        int got = edit_key(edit);
        CHECK(got == (cases[i].want ? cases[i].want : -1) && edit_key(edit) < 0 && !key_log(s) &&
                  !o.dir && keyboard_repeat(&l.kb, t + 500) < 0,
              "key %02x mods %x: got %d", r[3], r[1], got);
    }
    r[3] = 4;
    report(&l, &o, r, sizeof r, t);
    report(&l, &o, up, sizeof up - 1, t);
    r[3] = 1; /* rollover */
    report(&l, &o, r, sizeof r, t);
    CHECK(edit_key(edit) == 'a' && keyboard_repeat(&l.kb, t + 379) == 1 && edit_key(edit) < 0 &&
              keyboard_repeat(&l.kb, t + 380) == 55 && edit_key(edit) == 'a',
          "repeat");
    close(edit);
    edit = edit_open();
    CHECK(keyboard_repeat(&l.kb, t + 435) < 0 && edit_key(edit) < 0, "repeat followed focus");
    report(&l, &o, up, sizeof up, t);
    dry = 1;
    r[3] = 5;
    report(&l, &o, r, sizeof r, t);
    report(&l, &o, up, sizeof up, t);
    dry = 0;
    CHECK(edit_key(edit) < 0, "dry run typed");
    close(edit);
    unlink(TYPING_SOCKET);
    r[3] = 0x2c, r[4] = 0x2a, r[5] = 0x50, r[6] = 0x4f, r[7] = 0x51;
    report(&l, &o, r, sizeof r, t);
    int down = 0, x0 = -1, acc = 0;
    int ticks = run(&o, &t, 60, &down, &x0, &acc);
    report(&l, &o, up, sizeof up, t);
    ticks += run(&o, &t, 300, &down, &x0, &acc);
    key_log(s);
    CHECK(!strcmp(s, "+103 +108 +165 +163 -103 -108 -165 -163 ") && ticks == 1 && !down,
          "key navigation: %s, %d ticks", s, ticks);
}

/* A keyboard bitmap and a Consumer Control on different LE Report characteristics. */
static void le_inputs(void) {
    static const u8 map[] = { 0x05, 1,    0x09, 6,    0xa1, 1,    0x85, 1,    0x05, 7,
                              0x19, 0x28, 0x29, 0x2f, 0x15, 0,    0x25, 1,    0x75, 1,
                              0x95, 8,    0x81, 2,    0xc0, 0x05, 0x0c, 0x09, 1,    0xa1,
                              1,    0x85, 2,    0x09, 0xb5, 0x95, 1,    0x81, 2,    0xc0 };
    struct link l = { 0 };
    struct out o = { .keyfd = key_pipe[1], .wheelfd = wheel_pipe[1] };
    const char *addr = "10:20:30:40:50:60";
    char s[256];
    link_reset(&l);
    CHECK(!le_map(&l, &o, "bad", map, sizeof map) &&
              !le_map(&l, &o, "10:20:30:40:50:6x", map, sizeof map) &&
              !le_map(&l, &o, addr, map, 8) && !l.le,
          "invalid map replaced link");
    CHECK(le_map(&l, &o, addr, map, sizeof map) && l.le && l.kind == REMOTE && l.mac[0] == 0x60 &&
              l.mac[5] == 0x10,
          "composite LE keyboard");
    u8 on[] = { 1, 1 }, off[] = { 0 };
    le_report(&l, &o, 0, on, 1);
    le_report(&l, &o, 3, on, 1);
    le_report(&l, &o, 1, on, 2);
    CHECK(!key_log(s), "unexpected ID or size accepted");
    le_report(&l, &o, 1, on, 1);
    le_report(&l, &o, 2, on, 1);
    le_report(&l, &o, 1, off, 1);
    le_lost(&l, &o);
    le_report(&l, &o, 2, on, 1);
    key_log(s);
    CHECK(!l.le && !strcmp(s, "+116 +163 -116 -163 "), "split LE keys: %s", s);
    CHECK(le_map(&l, &o, addr, kb, sizeof kb), "unnumbered map");
    u8 enter[8] = { 0, 0, 0x28 };
    le_report(&l, &o, 1, enter, sizeof enter);
    le_report(&l, &o, 0, enter, sizeof enter - 1);
    CHECK(!key_log(s), "unnumbered report with ID or missing byte");
    le_report(&l, &o, 0, enter, sizeof enter);
    le_lost(&l, &o);
    key_log(s);
    CHECK(!strcmp(s, "+116 -116 "), "unnumbered LE keys: %s", s);
}

/* ---- a USB keyboard: a device with a boot keyboard, a media interface with report IDs and a
 * mouse, behind a fake usbfs */
static const u8 media_desc[] = { 5, 12,   9,    1, 0xa1, 1,  0x85, 3, 0x19, 0, 0x2a, 0x3c, 2, 0x15,
                                 0, 0x26, 0x3c, 2, 0x75, 16, 0x95, 1, 0x81, 0, 0xc0 };
static const u8 mouse_desc[] = { 5,    1, 9,    2, 0xa1, 1, 5,    9, 0x19, 1, 0x29, 3,
                                 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2, 0xc0 };
// clang-format off
static u8 config[] = {
    18, 1, 0, 2, 0, 0, 0, 8, 1, 2, 3, 4, 0, 1, 0, 0, 0, 1, /* device */
    9, 2, 84, 0, 3, 1, 0, 0xa0, 50, /* configuration */
    9, 4, 0, 0, 1, 3, 1, 1, 0, /* boot keyboard */
    9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof kb, 0,
    7, 5, 0x81, 3, 8, 0, 10,
    9, 4, 1, 0, 1, 3, 0, 0, 0, /* media keys */
    9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof media_desc, 0,
    7, 5, 0x82, 3, 8, 0, 10,
    9, 4, 2, 0, 1, 3, 1, 2, 0, /* boot mouse */
    9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof mouse_desc, 0,
    7, 5, 0x83, 3, 8, 0, 10,
};
// clang-format on
static struct usbdevfs_urb *waiting[4], *ready[4];
static int nready, usb_gone, claimed, protocol;
static int fake_usb(int fd, unsigned long req, void *arg) {
    if (usb_gone && req != USBDEVFS_DISCARDURB) return errno = ENODEV, -1;
    if (req == USBDEVFS_DISCONNECT_CLAIM)
        claimed |= 1 << ((struct usbdevfs_disconnect_claim *)arg)->interface;
    if (req == USBDEVFS_RELEASEINTERFACE) claimed &= ~(1 << *(int *)arg);
    if (req == USBDEVFS_CONTROL) {
        struct usbdevfs_ctrltransfer *c = arg;
        static const struct {
            const u8 *d;
            int n;
        } r[] = { { kb, sizeof kb },
                  { media_desc, sizeof media_desc },
                  { mouse_desc, sizeof mouse_desc } };
        if (c->bRequest == 0x0b) protocol = c->wValue;
        if (c->bRequest != 6) return 0;
        CHECK(claimed & 1 << c->wIndex, "asked before claimed");
        memcpy(c->data, r[c->wIndex].d, (size_t)r[c->wIndex].n);
        return r[c->wIndex].n;
    }
    if (req == USBDEVFS_SUBMITURB) waiting[((struct usbdevfs_urb *)arg)->endpoint & 3] = arg;
    if (req == USBDEVFS_REAPURBNDELAY) {
        if (!nready) return errno = EAGAIN, -1;
        *(void **)arg = ready[--nready];
    }
    return 0;
}
static void usb_send(int ep, int status, const void *d, int n) {
    struct usbdevfs_urb *u = waiting[ep];
    CHECK(u && u->buffer_length >= n, "no request waits on %d", ep);
    if (!u) return;
    waiting[ep] = 0, u->status = status, u->actual_length = n;
    if (n) memcpy(u->buffer, d, (size_t)n);
    ready[nready++] = u;
}
static void usb_file(const char *path, const void *d, size_t n) {
    FILE *f = fopen(path, "w");
    CHECK(f && fwrite(d, 1, n, f) == n, "%s", path);
    if (f) fclose(f);
}

/* As Q2 Pod asks for a page, including a request split between two reads. */
static const char *page(const struct link *l, const char *op) {
    static char reply[1024];
    struct sockaddr_un a = { AF_UNIX, BROWSE_SOCKET };
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0 || connect(fd, (void *)&a, sizeof a)) {
        CHECK(0, "Devices page socket");
        if (fd >= 0) close(fd);
        return "";
    }
    menu_poll(l, 100, 1, 0);
    write(fd, "Q2SPOT/1\n", 9);
    menu_poll(l, 110, 0, 1);
    CHECK(menu_due(120) == 980 && menu.used == 9, "split request");
    dprintf(fd, "123\t%s\n", op);
    shutdown(fd, SHUT_WR);
    menu_poll(l, 130, 0, 1);
    int n = (int)recv(fd, reply, sizeof reply - 1, MSG_DONTWAIT);
    close(fd);
    reply[n > 0 ? n : 0] = 0;
    CHECK(menu.client < 0 && !menu.used && !memcmp(menu.request, (char[512]){ 0 }, 512),
          "finished request still held");
    CHECK(strstr(reply, "Q2SPOT/1\n123\tok\t") == reply, "bad reply for %s", op);
    return reply;
}

static void pages(void) {
    struct link l = { 0 };
    link_reset(&l);
    menu_open();
    struct stat st;
    CHECK(menu.server >= 0 && !stat(BROWSE_SOCKET, &st) && (st.st_mode & 0777) == 0600,
          "page permissions");
    put(CAPS, "field nottyping typing2\n");
    const char *r = page(&l, "menu");
    CHECK(strstr(r, "refresh\t\n") && strstr(r, "No input device connected") &&
              strstr(r, "Requires Q2 Pod 2.0.9") && !strstr(r, "field\t"),
          "older firmware");
    CHECK(strstr(page(&l, "usb"), "USB-C OTG"), "USB help");
    CHECK(strstr(page(&l, "keys"), "Enter and Esc"), "key help");
    put(CAPS, "field typing\n");
    l.le = 1, l.kind = REMOTE, l.hid.keyboard = 1;
    r = page(&l, "test\tSample");
    CHECK(strstr(r, "LE keyboard connected") && strstr(r, "field\ttest\tTry Typing") &&
              !strstr(r, "Sample"),
          "test field");
    l.kind = GAMEPAD;
    CHECK(strstr(page(&l, "bt"), "LE controller connected"), "BT status");
    l.le = 0, l.intr = 3, l.kind = REMOTE, l.hid.keyboard = 0;
    CHECK(!strcmp(bt_status(&l), "Remote connected"), "Classic status");
    int pair[2];
    if (!socketpair(AF_UNIX, SOCK_STREAM, 0, pair)) {
        menu.client = pair[0], menu.deadline = 900;
        menu_poll(&l, 900, 0, 0);
        CHECK(menu.client < 0 && menu_due(900) < 0, "stalled request");
        close(pair[1]);
    }
    menu_close();
    CHECK(access(BROWSE_SOCKET, F_OK), "socket on shutdown");
}

static void usb_keyboards(void) {
    struct out o;
    char s[256];
    memset(&o, 0, sizeof o);
    o.keyfd = key_pipe[1], o.wheelfd = wheel_pipe[1];
    mkdir(USB_SYS, 0755), mkdir(USB_SYS "/1-1", 0755), mkdir(USB_DEV, 0755),
        mkdir(USB_DEV "/001", 0755);
    usb_file(USB_SYS "/1-1/descriptors", config, sizeof config);
    usb_file(USB_SYS "/1-1/busnum", "1\n", 2), usb_file(USB_SYS "/1-1/devnum", "5\n", 2);
    usb_file(USB_SYS "/1-1/bConfigurationValue", "1\n", 2);
    usb_file(USB_DEV "/001/005", "", 0);
    struct usb_if f[8];
    int audio;
    CHECK(usb_parse(config, sizeof config, 1, f, 8, &audio) == 2 && f[0].boot && !f[1].boot &&
              f[1].ep == 0x82 && f[1].desc == sizeof media_desc && !audio,
          "interfaces");
    CHECK(!usb_parse(config, sizeof config, 2, f, 8, &audio), "another configuration's");
    for (int n = 0; n < (int)sizeof config; ++n)
        usb_parse(config, n, 1, f, 8, &audio); /* cut anywhere */

    long t = 1000;
    usb.at = t;
    usb_due(t);
    CHECK(usb.fd >= 0 && usb.parts == 2 && claimed == 3 && protocol == 1,
          "attached: %d parts, claimed %x", usb.parts, claimed);
    struct link l = { 0 };
    link_reset(&l);
    menu_open();
    CHECK(strstr(page(&l, "menu"), "USB Keyboard\tConnected"), "attached keyboard status");
    CHECK(usb.part[0].len == 8 && usb.part[1].len == 8, "lengths %d %d", usb.part[0].len,
          usb.part[1].len);
    usb_send(1, 0, "\0\0\x28\0\0\0\0\0", 8), usb_poll(&o, t, 0, 1), key_log(s);
    CHECK(!strcmp(s, "+116 "), "Enter: %s", s);
    usb_send(2, 0, "\3\xcd\0", 3), usb_poll(&o, t, 0, 1), key_log(s);
    CHECK(!strcmp(s, "+108 "), "Play with Enter held: %s", s);
    usb_send(2, 0, "\3\0\0", 3), usb_send(1, 0, "\0\0\0\0\0\0\0\0", 8), usb_poll(&o, t, 0, 1),
        key_log(s);
    CHECK(strstr(s, "-116") && strstr(s, "-108"), "let go: %s", s);
    usb_send(2, 0, "\3\x24\2", 3), usb_poll(&o, t, 0, 1), key_log(s);
    CHECK(!strcmp(s, "+103 "), "Back: %s", s);
    usb_send(1, -EPIPE, 0, 0), usb_poll(&o, t, 0, 1);
    CHECK(usb.fd >= 0 && waiting[1], "a stall is got over");
    /* A Bluetooth key can be held through USB presses and unplug. */
    apply_keyboard(&o, &o.bt, K_NEXT, t);
    key_log(s);
    CHECK(!strcmp(s, "+163 "), "Bluetooth while USB Back held: %s", s);
    int edit = edit_open();
    usb_send(1, 0, "\2\0\4\0\0\0\0\0", 8);
    usb_poll(&o, t, 0, 1);
    CHECK(edit_key(edit) == 'A' && usb.kb.repeat && !key_log(s), "USB typing");
    usb_send(2, 0, "\3\x24\2\0\0\0\0\0", 8);
    usb_send(1, 0, "\0\0\0", 3); /* an incomplete packet is not a release */
    usb_poll(&o, t, 0, 1);
    CHECK(keyboard_repeat(&usb.kb, t + 380) > 0 && edit_key(edit) == 'A' && !key_log(s),
          "receiver media interface or short key report cancelled repeat");
    usb_gone = 1, usb_poll(&o, t, 0, 1), key_log(s);
    CHECK(usb.fd < 0 && !strcmp(s, "-103 "), "unplugged: %s", s);
    CHECK(!strstr(page(&l, "menu"), "USB Keyboard\tConnected"), "stale USB status");
    menu_close();

    CHECK(!usb.kb.repeat && keyboard_repeat(&usb.kb, t + 800) < 0 && edit_key(edit) < 0,
          "repeat after unplug");
    close(edit);
    unlink(TYPING_SOCKET);
    release_input(&o, &o.bt, t);
    key_log(s);
    CHECK(!strcmp(s, "-163 "), "USB released a Bluetooth key: %s", s);
    /* a USB DAC with volume buttons isn't touched */
    usb_gone = claimed = 0;
    usb_file(USB_SYS "/1-1/devnum", "6\n", 2), usb_file(USB_DEV "/001/006", "", 0);
    config[32] = 1, config[33] = 1; /* the first interface is sound */
    usb_file(USB_SYS "/1-1/descriptors", config, sizeof config);
    usb_due(t + 5000);
    CHECK(usb.fd < 0 && !claimed && !strcmp(usb.skip[0], "1/6"), "a DAC was claimed: %x", claimed);
    /* Connect after launch. The mouse stays with the system and the receiver's two
     * interfaces arrive in one scan. A key held by both is released only once. */
    config[32] = 3;
    usb_file(USB_SYS "/1-1/descriptors", config, sizeof config);
    usb_file(USB_SYS "/1-1/devnum", "7\n", 2);
    usb_file(USB_DEV "/001/007", "", 0);
    int hot[2];
    CHECK(!socketpair(AF_UNIX, SOCK_DGRAM, 0, hot), "hotplug");
    usb.uevent = hot[0];
    static const char add[] = "add@/devices/usb1/1-1";
    send(hot[1], add, sizeof add, 0);
    usb_poll(&o, t, 1, 0);
    CHECK(usb_due(t + 250) == 50 && usb.fd < 0, "probed before the interfaces arrived");
    CHECK(usb_due(t + 300) == -1 && usb.fd >= 0 && claimed == 3, "hotplug");
    apply_keyboard(&o, &o.bt, K_CENTRE, t);
    usb_send(1, 0, "\0\0\x28\0\0\0\0\0", 8);
    usb_poll(&o, t, 0, 1);
    release_input(&o, &o.bt, t);
    key_log(s);
    CHECK(!strcmp(s, "+116 "), "Bluetooth dropped USB Enter: %s", s);
    usb_detach(&o, "shutdown", t);
    key_log(s);
    CHECK(!strcmp(s, "-116 ") && !claimed && !usb.parts, "shutdown: %s", s);
    close(hot[0]), close(hot[1]);
    usb.uevent = -1;
}

static void extra(void) {
    /* ERTM: off while the app runs, the old value back at its end, kept over a crash */
    put(ERTM_PARAM, "N");
    ertm_off();
    CHECK(file_char(ERTM_PARAM) == '1' && file_char(ERTM_SAVE) == 'N', "ertm off");
    ertm_off(); /* a restart after a crash: still N to put back */
    CHECK(file_char(ERTM_SAVE) == 'N', "ertm save kept");
    ertm_restore();
    CHECK(file_char(ERTM_PARAM) == '0' && access(ERTM_SAVE, 0), "ertm restore");
    put(ERTM_PARAM, "Y");
    ertm_off();
    ertm_restore();
    CHECK(file_char(ERTM_PARAM) == 'Y', "ertm left as found");

    /* bluetoothd's cache: the descriptor of the HID record; none for a device without one */
    u8 mac[6] = { 0x66, 0x55, 0x44, 0x33, 0x22, 0x11 }, other[6] = { 1, 2, 3, 4, 5, 6 }, d[64];
    static const u8 desc[] = { 0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0xc0 };
    char hex[1100], file[1400];
    record_hex(desc, sizeof desc, hex);
    snprintf(file, sizeof file,
             "[ServiceRecords]\n0x00010000=3509090000090001350319110A\n0x00010001=%s\n\n"
             "[Attributes]\n",
             hex);
    if (system("mkdir -p " BT_STORE "/AA:BB:CC:DD:EE:FF/cache")) ++fails;
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/cache/11:22:33:44:55:66", file);
    int n = hid_desc(mac, d, sizeof d);
    CHECK(n == (int)sizeof desc && !memcmp(d, desc, sizeof desc), "hid_desc: %d", n);
    CHECK(hid_desc(other, d, sizeof d) == -1, "no cache");
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/cache/11:22:33:44:55:66",
        "[ServiceRecords]\n0x00010000=3509090000090001350319110A\n");
    CHECK(hid_desc(mac, d, sizeof d) == -1, "no HID record");
    /* a link's kind from the cache: a remote's descriptor; none cached is the Xbox decoder's */
    static const u8 cc[] = { 0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x19, 0x00, 0x2a,
                             0xff, 0x03, 0x75, 0x10, 0x95, 0x01, 0x81, 0x00, 0xc0 };
    struct link l;
    record_hex(cc, sizeof cc, hex);
    snprintf(file, sizeof file, "[ServiceRecords]\n0x00010001=%s\n", hex);
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/cache/11:22:33:44:55:66", file);
    memcpy(l.mac, mac, 6);
    link_kind(&l);
    CHECK(l.kind == REMOTE, "kind: %d", l.kind);
    memcpy(l.mac, other, 6);
    link_kind(&l);
    CHECK(l.kind == PAD, "kind uncached: %d", l.kind);
    /* a gamepad: the Xbox decoder's when Microsoft's (Device ID vendor 0x045E), else not read */
    static const u8 gp[] = { 0x05, 0x01, 0x09, 0x05, 0xa1, 0x01, 0xc0 };
    record_hex(gp, sizeof gp, hex);
    snprintf(file, sizeof file, "[ServiceRecords]\n0x00010001=%s\n", hex);
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/cache/11:22:33:44:55:66", file);
    memcpy(l.mac, mac, 6);
    link_kind(&l);
    CHECK(l.kind == GAMEPAD, "other gamepad: %d", l.kind);
    if (system("mkdir -p " BT_STORE "/AA:BB:CC:DD:EE:FF/11:22:33:44:55:66")) ++fails;
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/11:22:33:44:55:66/info",
        "[General]\nName=Xbox Wireless Controller\n\n[DeviceID]\nSource=2\nVendor=1118\n"
        "Product=736\n");
    link_kind(&l);
    CHECK(l.kind == PAD, "xbox: %d", l.kind);
    /* bonded: a [LinkKey] in its info file */
    CHECK(!bonded(mac) && !bonded(other), "not bonded");
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/11:22:33:44:55:66/info",
        "[General]\nName=Xbox Wireless Controller\n\n[LinkKey]\nKey=00\n\n[DeviceID]\n"
        "Source=2\nVendor=1118\n");
    CHECK(bonded(mac), "bonded");
    /* nothing cached: the Xbox decoder's if Microsoft's or with no Device ID, else not read */
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/cache/11:22:33:44:55:66", "[ServiceRecords]\n");
    link_kind(&l);
    CHECK(l.kind == PAD, "uncached xbox: %d", l.kind);
    put(BT_STORE "/AA:BB:CC:DD:EE:FF/11:22:33:44:55:66/info",
        "[LinkKey]\nKey=00\n\n[DeviceID]\nSource=2\nVendor=1452\n");
    link_kind(&l);
    CHECK(l.kind == NONE && bonded(mac), "uncached other: %d", l.kind);
    /* every cut of the record, and noise: never read past it */
    for (int cut = 0; cut < (int)strlen(hex); cut += 2) {
        u8 r[600];
        int k = 0;
        for (int i = 0; i < cut; i += 2) r[k++] = (u8)(hexval(hex[i]) << 4 | hexval(hex[i + 1]));
        u8 *c = malloc((size_t)k + 1); /* exact size, so ASan sees an overread */
        memcpy(c, r, (size_t)k);
        const u8 *dd;
        sdp_hid_desc(c, c + k, &dd);
        free(c);
    }
    srand(1);
    for (int i = 0; i < 20000; ++i) {
        int k = rand() % 64;
        u8 *c = malloc((size_t)k + 1);
        for (int j = 0; j < k; ++j) c[j] = (u8)(rand() % 3 ? rand() : 0x35 + rand() % 3);
        const u8 *dd;
        sdp_hid_desc(c, c + k, &dd);
        free(c);
    }
}

int main(void) {
    if (system("rm -rf " DIR " && mkdir -p " DIR)) return 1;
    if (pipe(wheel_pipe) || pipe(key_pipe)) return 1;
    fcntl(wheel_pipe[0], F_SETFL, O_NONBLOCK);
    fcntl(key_pipe[0], F_SETFL, O_NONBLOCK);
    struct out o;
    struct link l;
    memset(&o, 0, sizeof o);
    link_reset(&l);
    l.kind = PAD; /* the Xbox decoder's */
    o.keyfd = key_pipe[1], o.wheelfd = wheel_pipe[1];
    long t = 1000;
    int down = 0, x0 = -1, acc = 0, ticks;
    char s[256];

    /* decoder */
    set_report(0, 0x01 | 0x80, 0x08, 0x8000, 0x8000);
    CHECK(xbox_decode(rep + 1, 17, &l.pad) && l.pad.btn == (B_A | B_RB | B_MENU), "btn %x",
          l.pad.btn);
    /* 16 bytes (older firmware, from a real 1708's log): packed A B X Y LB RB View Menu | LS RS */
    static const struct {
        u8 b14, b15;
        unsigned want;
    } packed[] = { { 0x01, 0, B_A },  { 0x04, 0, B_X },  { 0x08, 0, B_Y },    { 0x02, 0, B_B },
                   { 0x20, 0, B_RB }, { 0x10, 0, B_LB }, { 0x40, 0, B_VIEW }, { 0x80, 0, B_MENU },
                   { 0, 0x01, B_LS }, { 0, 0x02, B_RS } };
    for (unsigned i = 0; i < sizeof packed / sizeof packed[0]; ++i) {
        set_report(7, packed[i].b14, packed[i].b15, 0x8000, 0x8000);
        xbox_decode(rep + 1, 16, &l.pad);
        CHECK(l.pad.btn == (D_LEFT | packed[i].want), "packed %u: btn %x", i, l.pad.btn);
    }
    /* the log's own bytes: LB, RT full, left stick far left */
    u8 real[] = {
        0x01, 0x18, 0x84, 0x66, 0x7c, 0xb5, 0x7f, 0x1d, 0x82, 0, 0, 0xff, 0x03, 0, 0x10, 0
    };
    xbox_decode(real, 16, &l.pad);
    CHECK(l.pad.btn == B_LB && l.pad.rt == 1023, "real: btn %x rt %u", l.pad.btn, l.pad.rt);
    u8 g[] = { 0x02, 0x01 };
    xbox_decode(g, 2, &l.pad);
    CHECK(l.pad.btn & B_GUIDE, "guide");
    xbox_decode(real, 16, &l.pad);
    CHECK(l.pad.btn == (B_LB | B_GUIDE), "report 1 released report 2");
    g[1] = 0;
    xbox_decode(g, 2, &l.pad);
    set_report(0, 0, 0x14, 0x8000, 0x8000);
    xbox_decode(rep + 1, 17, &l.pad);
    CHECK(l.pad.btn == (B_GUIDE | B_VIEW), "newer Xbox View and Guide: %x", l.pad.btn);
    rep[16] = 0;
    xbox_decode(rep + 1, 17, &l.pad);
    CHECK(!l.pad.btn, "embedded Guide stuck");
    rep[17] = 1;
    xbox_decode(rep + 1, 17, &l.pad);
    CHECK(l.pad.btn == B_VIEW, "AC Back no longer View");
    CHECK(!xbox_decode((const u8 *)"\x05\x00", 2, &l.pad), "unknown report decoded");
    link_reset(&l);

    /* A press and release: Centre down, then up */
    set_report(0, 0x01, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    set_report(0, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    key_log(s);
    CHECK(!strcmp(s, "+116 -116 "), "A: %s", s);

    /* LB and D-pad left both Prev: one down, one up when both are let go */
    set_report(7, 0x40, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    set_report(0, 0x40, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    set_report(0, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    key_log(s);
    CHECK(!strcmp(s, "+165 -165 "), "Prev: %s", s);

    /* D-pad down tapped (60 ms): exactly one tick next, then the finger lifts */
    set_report(5, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks = run(&o, &t, 60, &down, &x0, &acc);
    set_report(0, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks += run(&o, &t, 300, &down, &x0, &acc);
    CHECK(ticks == 1 && !down && !o.touching, "tap down: %d ticks, down %d", ticks, down);

    /* D-pad up tapped: one tick back */
    set_report(1, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks = run(&o, &t, 40, &down, &x0, &acc);
    set_report(0, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks += run(&o, &t, 300, &down, &x0, &acc);
    CHECK(ticks == -1 && !down, "tap up: %d ticks", ticks);

    /* held 1 s: 1 + (1000-380)/110 repeats = 6 or 7 ticks, smooth, then lifts */
    set_report(5, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks = run(&o, &t, 1000, &down, &x0, &acc);
    set_report(0, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks += run(&o, &t, 400, &down, &x0, &acc);
    CHECK(ticks >= 6 && ticks <= 7 && !down, "hold 1 s: %d ticks", ticks);

    /* left stick pushed up past the threshold, then back to centre */
    set_report(0, 0, 0, 0x8000, 0x1000);
    report(&l, &o, rep, 18, t);
    ticks = run(&o, &t, 50, &down, &x0, &acc);
    set_report(0, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks += run(&o, &t, 300, &down, &x0, &acc);
    CHECK(ticks == -1, "stick up: %d ticks", ticks);

    /* down, then reversed to up while the finger is still on: one each way */
    set_report(5, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks = run(&o, &t, 60, &down, &x0, &acc);
    CHECK(ticks == 1, "before reversal: %d", ticks);
    set_report(1, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks = run(&o, &t, 60, &down, &x0, &acc);
    set_report(0, 0, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    ticks += run(&o, &t, 300, &down, &x0, &acc);
    CHECK(ticks == -1, "after reversal: %d", ticks);

    /* two quick taps the same way, the second during the first's settle: two ticks */
    for (int i = 0; i < 2; ++i) {
        set_report(5, 0, 0, 0x8000, 0x8000);
        report(&l, &o, rep, 18, t);
        ticks = run(&o, &t, 50, &down, &x0, &acc);
        set_report(0, 0, 0, 0x8000, 0x8000);
        report(&l, &o, rep, 18, t);
        ticks += run(&o, &t, i ? 300 : 30, &down, &x0, &acc);
        CHECK(ticks == 1, "quick tap %d: %d", i, ticks);
    }

    /* a disconnect mid-hold lets everything go */
    set_report(5, 0x01, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    run(&o, &t, 100, &down, &x0, &acc);
    key_log(s);
    link_close(&l, &o, "test");
    fw_ticks(&down, &x0, &acc);
    key_log(s);
    CHECK(!down && !o.touching && !strcmp(s, "-116 "), "disconnect: down %d keys %s", down, s);

    /* a game binds PAD_SOCK: it gets the lines, the Q2's controls are left alone but for Xbox */
    ufd = socket(AF_UNIX, SOCK_DGRAM, 0);
    unlink(PAD_SOCK);
    unlink(SEEN);
    int game = socket(AF_UNIX, SOCK_DGRAM, 0);
    struct sockaddr_un ga = { AF_UNIX, PAD_SOCK };
    CHECK(!bind(game, (void *)&ga, sizeof ga), "bind client");
    fcntl(game, F_SETFL, O_NONBLOCK);
    char line[128];
    link_reset(&l);
    set_report(5, 0x01, 0, 0x8000, 0x1000);
    report(&l, &o, rep, 18, t); /* D-pad down, A, stick up */
    run(&o, &t, 200, &down, &x0, &acc);
    int ln = (int)recv(game, line, sizeof line - 1, 0);
    line[ln > 0 ? ln : 0] = 0;
    CHECK(!strcmp(line, "p 1001 0 -28672 0 0 0 0\n"), "line: %s", line);
    key_log(s);
    CHECK(o.raw && !o.touching && !s[0], "raw: keys '%s' touching %d", s, o.touching);
    CHECK(!access(SEEN, 0), "no %s for Q2 Pod's idle timer", SEEN);
    u8 xb[] = { 0xa1, 0x02, 0x01 };
    report(&l, &o, xb, 3, t);
    recv(game, line, sizeof line, 0);
    key_log(s);
    CHECK(!strcmp(s, "+103 "), "Xbox as Return: %s", s);
    u8 xb0[] = { 0xa1, 0x02, 0x00 };
    report(&l, &o, xb0, 3, t);
    recv(game, line, sizeof line, 0);
    key_log(s);
    CHECK(!strcmp(s, "-103 "), "Xbox up: %s", s);
    link_close(&l, &o, "test");
    ln = (int)recv(game, line, sizeof line - 1, 0);
    line[ln > 0 ? ln : 0] = 0;
    CHECK(!strcmp(line, "p 0 0 0 0 0 0 0\n"), "disconnect line: %s", line);
    /* the game ends (its socket file stays): q2pad drives the Q2 again */
    close(game);
    link_reset(&l);
    set_report(0, 0x01, 0, 0x8000, 0x8000);
    report(&l, &o, rep, 18, t);
    key_log(s);
    CHECK(!o.raw && !strcmp(s, "+116 "), "after the game: raw %d keys %s", o.raw, s);
    unlink(PAD_SOCK);
    unlink(SEEN);

    /* a start lets every key go and lifts the finger, held or not */
    out_clear(&o);
    key_log(s);
    CHECK(!strcmp(s, "-116 -103 -108 -165 -163 "), "clear: %s", s);
    fw_ticks(&down, &x0, &acc);
    CHECK(!down && !o.touching && !o.keys, "clear: finger");
    extra();
    remotes();
    gamepads();
    unsetenv("Q2_APP_DIR");
    controllers();
    keyboards();
    le_inputs();
    pages();
    usb_keyboards();
    printf("%d of %d checks failed\n", fails, checks);
    return fails != 0;
}
