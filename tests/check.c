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
    /* a keyboard (the boot layout) sending its media keys */
    static const u8 kb[] = { 0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7,
                             0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01,
                             0x75, 0x08, 0x81, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x26, 0xff,
                             0x00, 0x05, 0x07, 0x19, 0x00, 0x2a, 0xff, 0x00, 0x81, 0x00, 0xc0 };
    remote_case("keyboard next", kb, sizeof kb, (const u8 *)"\x00\x00\xeb\x00\x00\x00\x00\x00",
                (const u8 *)"\0\0\0\0\0\0\0\0", 8, "+163 -163 ");
    remote_case("keyboard play", kb, sizeof kb, (const u8 *)"\x02\x00\x04\xe8\x00\x00\x00\x00",
                (const u8 *)"\0\0\0\0\0\0\0\0", 8, "+108 -108 ");
    /* twelve usages, one bit each: the ninth on is past the kept eight and reads as none */
    static const u8 b12[] = { 0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x15, 0x00, 0x25,
                              0x01, 0x75, 0x01, 0x95, 0x0c, 0x09, 0x30, 0x09, 0x40,
                              0x09, 0x41, 0x09, 0x42, 0x09, 0x43, 0x09, 0x44, 0x09,
                              0x45, 0x09, 0xb5, 0x09, 0xcd, 0x09, 0xb6, 0x09, 0xe9,
                              0x09, 0xea, 0x81, 0x02, 0x95, 0x04, 0x81, 0x01, 0xc0 };
    remote_case("12 usages, the 8th", b12, sizeof b12, (const u8 *)"\x80\x00",
                (const u8 *)"\x00\x00", 2, "+163 -163 ");
    remote_case("12 usages, the 9th", b12, sizeof b12, (const u8 *)"\x00\x01",
                (const u8 *)"\x00\x00", 2, "");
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
        remote_keys(&h, r, rn);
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
    printf("%d of %d checks failed\n", fails, checks);
    return fails != 0;
}
