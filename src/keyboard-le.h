/* Bluetooth LE keyboards, included by devices.c.
 *
 * On another Linux, BlueZ's input plugin reads an LE keyboard's HID service and hands its reports
 * to the kernel through uhid. The Q2 has neither, and as nothing claims the service its bluetoothd
 * (5.66) offers it over D-Bus. So this does the plugin's work: it finds the paired keyboard that is
 * connected, reads each HID service's Report Map and the ID of each report, asks for their
 * notifications and gives them to the decoder the other keyboards use. Also as the plugin does, it
 * has the kernel connect a paired keyboard whenever it is there (mgmt's Add Device): bluetoothd
 * does that only for a device one of its own plugins wants.
 *
 * Nothing here waits: calls are sent, and their replies come through le_message by their serial.
 * With no keyboard there it sleeps until bluetoothd says something changed. One LE keyboard at a
 * time. */
#include "dbus.h"
#ifndef LE_BUS
#define LE_BUS dbus_bus_get_private(DBUS_BUS_SYSTEM, &e)
#endif
#define LE_ITEMS 40       /* Report Maps and report characteristics */
#define LE_SETTLE_MS 200  /* after a change, before the objects are listed again */
#define LE_REPLY_MS 40000 /* a link's own timeout is 30 s */
#define LE_TRIES 3
#define UUID_TAIL "-0000-1000-8000-00805f9b34fb"

struct le_item {
    char path[160], ref[176]; /* the characteristic, its Report Reference */
    int part, map, notify;    /* a report's part, whether it is the Report Map, asked to notify */
    unsigned serial;          /* the call waited on, 0 with none */
    int id, type;
};
static struct {
    DBusConnection *bus;
    int fd, on, n, parts, tries;
    unsigned list;     /* GetManagedObjects' serial */
    long at, deadline; /* when to connect or list next (0 never), and give up on replies */
    char owner[32];    /* bluetoothd's name on the bus: the only sender heard */
    char dev[96], skip[4][96];
    char svc[KB_PARTS][128];
    struct link part[KB_PARTS];
    struct le_item item[LE_ITEMS];
} le = { .fd = -1 };
static struct out *le_out;

static int under(const char *path, const char *parent) {
    size_t n = strlen(parent);
    return n && !strncmp(path, parent, n) && path[n] == '/';
}

/* Property name in the a{sv} at props: 1 with v on its value when it has the type. */
static int le_prop(DBusMessageIter props, const char *name, int type, DBusMessageIter *v) {
    DBusMessageIter e;
    for (; dbus_message_iter_get_arg_type(&props) == 'e'; dbus_message_iter_next(&props)) {
        const char *k;
        dbus_message_iter_recurse(&props, &e);
        if (dbus_message_iter_get_arg_type(&e) != 's') return 0;
        dbus_message_iter_get_basic(&e, &k);
        if (strcmp(k, name) || !dbus_message_iter_next(&e)) continue;
        if (dbus_message_iter_get_arg_type(&e) != 'v') return 0;
        dbus_message_iter_recurse(&e, v);
        return dbus_message_iter_get_arg_type(v) == type;
    }
    return 0;
}
static const char *le_str(DBusMessageIter props, const char *name, int type) {
    DBusMessageIter v;
    const char *s = "";
    if (le_prop(props, name, type, &v)) dbus_message_iter_get_basic(&v, &s);
    return s;
}
static int le_bool(DBusMessageIter props, const char *name, int none) {
    DBusMessageIter v;
    dbus_bool_t b = (dbus_bool_t)none;
    if (le_prop(props, name, 'b', &v)) dbus_message_iter_get_basic(&v, &b);
    return (int)b;
}
/* Whether the string array name holds s. */
static int le_has(DBusMessageIter props, const char *name, const char *s) {
    DBusMessageIter v, a;
    if (!le_prop(props, name, 'a', &v)) return 0;
    for (dbus_message_iter_recurse(&v, &a); dbus_message_iter_get_arg_type(&a) == 's';
         dbus_message_iter_next(&a)) {
        const char *t;
        dbus_message_iter_get_basic(&a, &t);
        if (!strcasecmp(t, s)) return 1;
    }
    return 0;
}

static unsigned le_call(const char *path, const char *iface, const char *method, int options) {
    DBusMessage *m = dbus_message_new_method_call("org.bluez", path, iface, method);
    DBusMessageIter i, a;
    unsigned serial = 0;
    if (!m) return 0;
    if (options) { /* an empty a{sv} */
        dbus_message_iter_init_append(m, &i);
        if (!dbus_message_iter_open_container(&i, 'a', "{sv}", &a) ||
            !dbus_message_iter_close_container(&i, &a)) {
            dbus_message_unref(m);
            return 0;
        }
    }
    if (!dbus_connection_send(le.bus, m, &serial)) serial = 0;
    dbus_message_unref(m);
    return serial;
}

static void le_detach(const char *why, long now) {
    if (le.on) say("LE keyboard gone (%s)", why);
    for (int p = 0; p < KB_PARTS; ++p) keyboard_drop(le_out, KB_LE + p, now);
    memset(le.part, 0, sizeof le.part);
    memset(le.item, 0, sizeof le.item);
    le.on = le.n = le.parts = 0, le.deadline = 0, le.dev[0] = 0;
}

/* The device can't be read now: again in a while, and after LE_TRIES not until it links anew. */
static void le_fail(const char *why, long now) {
    char dev[sizeof le.dev];
    memcpy(dev, le.dev, sizeof dev);
    say("LE device not read: %s", why);
    for (int i = 0; i < le.n; ++i) /* it may be asked again: don't leave half its reports on */
        if (le.item[i].notify)
            le_call(le.item[i].path, "org.bluez.GattCharacteristic1", "StopNotify", 0);
    le_detach(why, now);
    if (++le.tries >= LE_TRIES) {
        for (int i = 3; i; --i) memcpy(le.skip[i], le.skip[i - 1], sizeof le.skip[0]);
        memcpy(le.skip[0], dev, sizeof dev);
        le.tries = 0;
    }
    le.at = now + (le.tries ? RETRY_MS : LE_SETTLE_MS);
}

/* Each object of GetManagedObjects' reply, by pass: the devices, then the chosen one's HID
 * services, their characteristics, and those' Report References (the reply is in no order). */
static void le_object(int pass, const char *path, const char *iface, DBusMessageIter props) {
    static const char *const want[] = { "org.bluez.Device1", "org.bluez.GattService1",
                                        "org.bluez.GattCharacteristic1",
                                        "org.bluez.GattDescriptor1" };
    if (strcmp(iface, want[pass])) return;
    const char *uuid = le_str(props, "UUID", 's');
    if (pass == 0) {
        if (!under(path, "/org/bluez/hci0") || !le_bool(props, "Paired", 0) ||
            !le_has(props, "UUIDs", "00001812" UUID_TAIL))
            return;
        const char *icon = le_str(props, "Icon", 's');
        if (!strcmp(icon, "input-mouse") || !strcmp(icon, "input-gaming") ||
            !strcmp(icon, "input-tablet"))
            return;
        mgmt_auto(le_str(props, "Address", 's'),
                  !strcmp(le_str(props, "AddressType", 's'), "random"));
        if (le.dev[0] || !le_bool(props, "Connected", 0) ||
            !le_bool(props, "ServicesResolved", 0) || strlen(path) >= sizeof le.dev)
            return;
        for (int i = 0; i < 4; ++i)
            if (!strcmp(le.skip[i], path)) return;
        strcpy(le.dev, path);
    } else if (pass == 1) {
        if (under(path, le.dev) && !strcasecmp(uuid, "00001812" UUID_TAIL) && le.parts < KB_PARTS &&
            strlen(path) < sizeof le.svc[0])
            strcpy(le.svc[le.parts++], path);
    } else if (pass == 2) {
        int map = !strcasecmp(uuid, "00002a4b" UUID_TAIL);
        if ((!map &&
             (strcasecmp(uuid, "00002a4d" UUID_TAIL) || !le_has(props, "Flags", "notify"))) ||
            le.n == LE_ITEMS || strlen(path) >= sizeof le.item[0].path)
            return;
        for (int p = 0; p < le.parts; ++p)
            if (under(path, le.svc[p])) {
                struct le_item *it = &le.item[le.n++];
                strcpy(it->path, path);
                it->part = p, it->map = map, it->type = 1; /* a lone report may have no reference */
                return;
            }
    } else if (!strcasecmp(uuid, "00002908" UUID_TAIL) && strlen(path) < sizeof le.item[0].ref) {
        for (int i = 0; i < le.n; ++i)
            if (!le.item[i].map && under(path, le.item[i].path)) strcpy(le.item[i].ref, path);
    }
}

static void le_listed(DBusMessage *m, long now) {
    const char *from = dbus_message_get_sender(m);
    snprintf(le.owner, sizeof le.owner, "%s", from ? from : "");
    mgmt_auto(0, 0);
    for (int pass = 0; pass < 4; ++pass) {
        DBusMessageIter top, objs, obj, ifs, ifc, props;
        if (!dbus_message_iter_init(m, &top) || dbus_message_iter_get_arg_type(&top) != 'a') return;
        for (dbus_message_iter_recurse(&top, &objs); dbus_message_iter_get_arg_type(&objs) == 'e';
             dbus_message_iter_next(&objs)) {
            const char *path, *iface;
            dbus_message_iter_recurse(&objs, &obj);
            if (dbus_message_iter_get_arg_type(&obj) != 'o') return;
            dbus_message_iter_get_basic(&obj, &path);
            if (!dbus_message_iter_next(&obj) || dbus_message_iter_get_arg_type(&obj) != 'a')
                return;
            for (dbus_message_iter_recurse(&obj, &ifs); dbus_message_iter_get_arg_type(&ifs) == 'e';
                 dbus_message_iter_next(&ifs)) {
                dbus_message_iter_recurse(&ifs, &ifc);
                if (dbus_message_iter_get_arg_type(&ifc) != 's') return;
                dbus_message_iter_get_basic(&ifc, &iface);
                if (!dbus_message_iter_next(&ifc) || dbus_message_iter_get_arg_type(&ifc) != 'a')
                    return;
                dbus_message_iter_recurse(&ifc, &props);
                le_object(pass, path, iface, props);
            }
        }
        if (!pass) mgmt_auto_end();
        if (!le.dev[0]) return;
    }
    for (int p = 0; p < le.parts; ++p) link_reset(&le.part[p]), le.part[p].kind = KEYBOARD;
    int maps = 0;
    for (int i = 0; i < le.n; ++i) {
        struct le_item *it = &le.item[i];
        maps += it->map;
        if (it->map)
            it->serial = le_call(it->path, "org.bluez.GattCharacteristic1", "ReadValue", 1);
        if (it->ref[0]) it->serial = le_call(it->ref, "org.bluez.GattDescriptor1", "ReadValue", 1);
    }
    if (!maps) return le_fail("no HID report map", now);
    say("LE device %s: reading its layout", le.dev);
    le.deadline = now + LE_REPLY_MS;
}

/* Every layout and ID is in: ask for the reports. */
static void le_subscribe(long now) {
    int keyboard = 0, asked = 0;
    for (int p = 0; p < le.parts; ++p) keyboard |= le.part[p].hid.keyboard;
    if (!keyboard) {
        le.tries = LE_TRIES; /* no use asking again */
        return le_fail("not a keyboard", now);
    }
    for (int i = 0; i < le.n; ++i) {
        struct le_item *it = &le.item[i];
        if (it->map || it->type != 1 || !le.part[it->part].hid.nf) continue;
        it->serial = le_call(it->path, "org.bluez.GattCharacteristic1", "StartNotify", 0);
        it->notify = 1, ++asked;
    }
    if (!asked) return le_fail("no input reports", now);
    le.on = 1, le.deadline = now + LE_REPLY_MS;
    say("LE keyboard: %d input reports", asked);
}

static void le_reply(DBusMessage *m, long now) {
    unsigned serial = dbus_message_get_reply_serial(m);
    int bad = dbus_message_get_type(m) == DBUS_ERROR, left = 0;
    if (serial && serial == le.list) {
        le.list = 0;
        if (!bad) return le_listed(m, now);
        le.at = now + RETRY_MS; /* bluetoothd isn't up yet */
        return;
    }
    struct le_item *it = 0;
    for (int i = 0; i < le.n; ++i)
        if (serial && le.item[i].serial == serial) it = &le.item[i];
    if (!it) return;
    it->serial = 0;
    if (bad) return le_fail(dbus_message_get_error_name(m), now);
    if (!le.on) {
        DBusMessageIter i, a;
        const u8 *d = 0;
        int n = 0;
        if (dbus_message_iter_init(m, &i) && dbus_message_iter_get_arg_type(&i) == 'a' &&
            dbus_message_iter_get_element_type(&i) == 'y')
            dbus_message_iter_recurse(&i, &a), dbus_message_iter_get_fixed_array(&a, &d, &n);
        if (it->map && n > 0) hid_parse(d, n, &le.part[it->part].hid);
        if (!it->map) {
            if (n != 2) return le_fail("a report reference", now);
            it->id = d[0], it->type = d[1];
        }
    }
    for (int i = 0; i < le.n; ++i) left += le.item[i].serial != 0;
    if (left) return;
    if (le.on)
        le.deadline = 0, le.tries = 0;
    else
        le_subscribe(now);
}

static void le_changed(DBusMessage *m, long now) { /* PropertiesChanged */
    const char *path = dbus_message_get_path(m), *iface;
    DBusMessageIter i, props, v, a;
    if (!path || !dbus_message_iter_init(m, &i) || dbus_message_iter_get_arg_type(&i) != 's')
        return;
    dbus_message_iter_get_basic(&i, &iface);
    if (!dbus_message_iter_next(&i) || dbus_message_iter_get_arg_type(&i) != 'a') return;
    dbus_message_iter_recurse(&i, &props);
    if (le.on && !strcmp(iface, "org.bluez.GattCharacteristic1") &&
        le_prop(props, "Value", 'a', &v) && dbus_message_iter_get_element_type(&v) == 'y') {
        const u8 *d = 0;
        u8 keys[32];
        unsigned media;
        int n = 0;
        dbus_message_iter_recurse(&v, &a);
        dbus_message_iter_get_fixed_array(&a, &d, &n);
        for (int k = 0; k < le.n; ++k) {
            struct le_item *it = &le.item[k];
            if (!it->notify || strcmp(it->path, path)) continue;
            if (keyboard_gatt_read(&le.part[it->part], (unsigned)it->id, 1, d, n, keys, &media))
                keyboard_output(le_out, KB_LE + it->part, keys, media, now);
        }
    }
    if (!strcmp(iface, "org.bluez.Device1")) {
        int up = le_bool(props, "Connected", -1), res = le_bool(props, "ServicesResolved", -1),
            pair = le_bool(props, "Paired", -1);
        if (up == 0 || pair == 1) /* it links anew: worth asking again */
            for (int k = 0; k < 4; ++k)
                if (!strcmp(le.skip[k], path)) le.skip[k][0] = 0;
        if (!strcmp(path, le.dev) && (!up || !res || !pair)) le_detach("disconnected", now);
        if (up >= 0 || res >= 0 || pair >= 0) le.at = now + LE_SETTLE_MS;
    }
}

static int le_message(DBusConnection *c, DBusMessage *m, void *data) {
    long now = now_ms();
    int type = dbus_message_get_type(m);
    const char *from = dbus_message_get_sender(m);
    if (type == DBUS_METHOD_RETURN || type == DBUS_ERROR) return le_reply(m, now), DBUS_HANDLED;
    if (type != DBUS_SIGNAL || !from) return DBUS_NOT_HANDLED;
    if (!strcmp(from, "org.freedesktop.DBus") &&
        dbus_message_is_signal(m, "org.freedesktop.DBus", "NameOwnerChanged")) {
        le_detach("bluetoothd restarted", now); /* the match is org.bluez's alone */
        mgmt_auto_clear();
        memset(le.skip, 0, sizeof le.skip);
        le.owner[0] = 0, le.tries = 0, le.list = 0, le.at = now + 1000;
    } else if (le.owner[0] && !strcmp(from, le.owner)) { /* any app may send this app a signal */
        if (dbus_message_is_signal(m, "org.freedesktop.DBus.Properties", "PropertiesChanged"))
            le_changed(m, now);
    }
    return DBUS_HANDLED;
}

static void le_close(long now) {
    if (!le.bus) return;
    for (int i = 0; i < le.n; ++i)
        if (le.item[i].notify)
            le_call(le.item[i].path, "org.bluez.GattCharacteristic1", "StopNotify", 0);
    if (dbus_connection_get_is_connected(le.bus)) dbus_connection_flush(le.bus);
    le_detach("stopped", now);
    dbus_connection_close(le.bus);
    dbus_connection_unref(le.bus);
    le.bus = 0, le.fd = -1, le.list = 0, le.owner[0] = 0;
}

/* What is due and what came. The ms until the next thing due, or -1. */
static int le_poll(struct out *o, long now) {
    long next = -1;
    le_out = o;
    if (!le.bus) {
        DBusError e;
        if (now < le.at) return (int)(le.at - now);
        dbus_error_init(&e);
        le.bus = LE_BUS;
        dbus_error_free(&e);
        le.at = now + RETRY_MS;
        if (!le.bus) return RETRY_MS;
        dbus_connection_set_exit_on_disconnect(le.bus, 0);
        dbus_connection_add_filter(le.bus, le_message, 0, 0);
        dbus_bus_add_match(le.bus,
                           "type='signal',sender='org.bluez',"
                           "interface='org.freedesktop.DBus.Properties',member='PropertiesChanged'",
                           0);
        dbus_bus_add_match(le.bus,
                           "type='signal',sender='org.freedesktop.DBus',"
                           "member='NameOwnerChanged',arg0='org.bluez'",
                           0);
        if (!dbus_connection_get_unix_fd(le.bus, &le.fd)) le.fd = -1;
        le.at = now;
    }
    dbus_connection_read_write(le.bus, 0);
    while (dbus_connection_dispatch(le.bus) == DBUS_DATA_REMAINS) {}
    if (!dbus_connection_get_is_connected(le.bus)) {
        le_close(now);
        le.at = now + RETRY_MS;
        return RETRY_MS;
    }
    if (le.deadline && now >= le.deadline) le_fail("no answer", now);
    if (le.at && now >= le.at && !le.dev[0] && !le.list) {
        le.at = 0;
        le.list = le_call("/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects", 0);
    } else if (le.at && now >= le.at && le.dev[0]) {
        le.at = 0; /* one is being read: listed again when it goes */
    }
    dbus_connection_flush(le.bus);
    if (le.at && !le.list) next = le.at > now ? le.at - now : 0;
    if (le.deadline && (next < 0 || le.deadline - now < next)) next = le.deadline - now;
    return (int)next;
}
