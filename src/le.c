/* HID over GATT. BlueZ owns the LE link and pairing. Read the HID service's Report Map and
 * each Report Reference (ID, type), then subscribe only to input reports. No /dev/uhid.
 * Use the Q2's GIO through libdl so a missing library leaves Classic working and the build
 * needs no copy of the Q2's GLib in the cross sysroot. */
#include "le.h"
#include <dlfcn.h>
#include <gio/gio.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BLUEZ "org.bluez"
#define MANAGER "org.freedesktop.DBus.ObjectManager"
#define PROPERTIES "org.freedesktop.DBus.Properties"
#define ADAPTER BLUEZ ".Adapter1"
#define DEVICE BLUEZ ".Device1"
#define SERVICE BLUEZ ".GattService1"
#define CHAR BLUEZ ".GattCharacteristic1"
#define DESC BLUEZ ".GattDescriptor1"
#define UUID(id) "0000" id "-0000-1000-8000-00805f9b34fb"
#define PATH 128
#define REPORTS 16
#define RETRY 3000
#define SCAN_MS 8000

#define GIO(X)                                                                                     \
    X(g_bus_get_sync)                                                                              \
    X(g_dbus_connection_set_exit_on_close)                                                         \
    X(g_dbus_connection_is_closed)                                                                 \
    X(g_dbus_connection_signal_subscribe)                                                          \
    X(g_dbus_connection_call)                                                                      \
    X(g_dbus_connection_call_finish)                                                               \
    X(g_object_unref)                                                                              \
    X(g_variant_get)                                                                               \
    X(g_variant_lookup)                                                                            \
    X(g_variant_get_child_value)                                                                   \
    X(g_variant_iter_init)                                                                         \
    X(g_variant_iter_next)                                                                         \
    X(g_variant_get_fixed_array)                                                                   \
    X(g_variant_unref)                                                                             \
    X(g_variant_new)                                                                               \
    X(g_variant_new_parsed)                                                                        \
    X(g_main_context_default)                                                                      \
    X(g_main_context_acquire)                                                                      \
    X(g_main_context_prepare)                                                                      \
    X(g_main_context_query)                                                                        \
    X(g_main_context_check)                                                                        \
    X(g_main_context_dispatch)                                                                     \
    X(g_main_context_release)

#define SLOT(f) __typeof__(f) *f;
static struct {
    GIO(SLOT)
} api;
#undef SLOT

static int load(void) {
    void *lib = dlopen("libgio-2.0.so.0", RTLD_NOW | RTLD_LOCAL);
    if (!lib) return 0;
#define RESOLVE(f)                                                                                 \
    if (!(api.f = dlsym(lib, #f))) return 0;
    GIO(RESOLVE)
#undef RESOLVE
    return 1;
}

struct channel {
    char path[PATH], ref[PATH];
    int id, notify;
};
struct service {
    char device[PATH], path[PATH], address[18], map[PATH];
    int n, at, ready, size;
    unsigned char layout[4096];
    struct channel reports[REPORTS];
};
static struct {
    GDBusConnection *bus;
    struct link *link;
    struct out *out;
    struct service hid;
    unsigned generation;
    int pending, dirty, discovery;
    long now, retry, scan_end;
} le;

static void call(const char *path, const char *iface, const char *method, GVariant *args,
                 const char *type, GAsyncReadyCallback done) {
    api.g_dbus_connection_call(le.bus, BLUEZ, path, iface, method, args, (const GVariantType *)type,
                               G_DBUS_CALL_FLAGS_NO_AUTO_START, 5000, NULL, done,
                               (void *)(uintptr_t)le.generation);
}

static void drop(void) {
    ++le.generation; /* replies to this service must not reach the next one */
    if (le.hid.ready) le_lost(le.link, le.out);
    for (int i = 0; i < le.hid.n; ++i) {
        struct channel *c = &le.hid.reports[i];
        if (c->notify && !api.g_dbus_connection_is_closed(le.bus))
            call(c->path, CHAR, "StopNotify", NULL, NULL, NULL);
    }
    memset(&le.hid, 0, sizeof le.hid);
    le.pending = 0;
}

static void retry(void) {
    drop();
    le.dirty = 1;
    le.retry = le.now + RETRY;
}

static int flag(GVariant *props, const char *key) {
    gboolean set = FALSE;
    return api.g_variant_lookup(props, key, "b", &set) && set;
}

static const char *string(GVariant *props, const char *key, const char *type) {
    const char *s = "";
    api.g_variant_lookup(props, key, type, &s);
    return s;
}

/* BlueZ exports a{oa{sa{sv}}}. Select by UUID and the Device, Service and Characteristic
 * object references, never by object order or a guessed handle. */
static GVariant *properties(GVariant *objects, const char *path, const char *iface) {
    GVariant *ifaces, *props = NULL;
    if (api.g_variant_lookup(objects, path, "@a{sa{sv}}", &ifaces)) {
        api.g_variant_lookup(ifaces, iface, "@a{sv}", &props);
        api.g_variant_unref(ifaces);
    }
    return props;
}

static int find_service(GVariant *objects, struct service *s) {
    GVariantIter iter;
    GVariant *ifaces, *props;
    const char *path;
    api.g_variant_iter_init(&iter, objects);
    while (api.g_variant_iter_next(&iter, "{&o@a{sa{sv}}}", &path, &ifaces)) {
        int found = api.g_variant_lookup(ifaces, SERVICE, "@a{sv}", &props);
        api.g_variant_unref(ifaces);
        if (!found) continue;
        const char *dev = string(props, "Device", "&o");
        if (!strcasecmp(string(props, "UUID", "&s"), UUID("1812")) && strlen(path) < PATH && *dev &&
            strlen(dev) < PATH) {
            GVariant *d = properties(objects, dev, DEVICE);
            if (d) {
                const char *addr = string(d, "Address", "&s");
                if (flag(d, "Paired") && flag(d, "Bonded") && flag(d, "Connected") &&
                    flag(d, "ServicesResolved") && !flag(d, "Blocked") && strlen(addr) == 17) {
                    strcpy(s->path, path);
                    strcpy(s->device, dev);
                    strcpy(s->address, addr);
                }
                api.g_variant_unref(d);
            }
        }
        api.g_variant_unref(props);
        if (*s->path) return 1;
    }
    return 0;
}

static void find_reports(GVariant *objects, struct service *s) {
    GVariantIter iter;
    GVariant *ifaces, *props;
    const char *path;
    for (int desc = 0; desc <= 1; ++desc) {
        api.g_variant_iter_init(&iter, objects);
        while (api.g_variant_iter_next(&iter, "{&o@a{sa{sv}}}", &path, &ifaces)) {
            int found = strlen(path) < PATH &&
                        api.g_variant_lookup(ifaces, desc ? DESC : CHAR, "@a{sv}", &props);
            api.g_variant_unref(ifaces);
            if (!found) continue;
            const char *uuid = string(props, "UUID", "&s");
            if (!desc && !strcmp(string(props, "Service", "&o"), s->path)) {
                if (!strcasecmp(uuid, UUID("2a4b"))) strcpy(s->map, path);
                if (!strcasecmp(uuid, UUID("2a4d")) && s->n < REPORTS)
                    strcpy(s->reports[s->n++].path, path);
            } else if (desc && !strcasecmp(uuid, UUID("2908"))) {
                for (int i = 0; i < s->n; ++i)
                    if (!strcmp(string(props, "Characteristic", "&o"), s->reports[i].path))
                        strcpy(s->reports[i].ref, path);
            }
            api.g_variant_unref(props);
        }
    }
}

static void read_done(GObject *source, GAsyncResult *result, void *cookie);

static void read_value(const char *path, const char *iface) {
    call(path, iface, "ReadValue", api.g_variant_new("(a{sv})", NULL), "(ay)", read_done);
}

static void next_reference(void) {
    struct service *s = &le.hid;
    while (s->at < s->n && !*s->reports[s->at].ref) ++s->at;
    if (s->at < s->n) return read_value(s->reports[s->at].ref, DESC);
    for (int i = 0; i < s->n; ++i)
        if (s->reports[i].notify) return;
    retry();
}

/* Only one ATT request outstanding at a time. On an unpair or disconnect, drop() invalidates
 * its completion, including an in-flight StartNotify. */
static void read_done(GObject *source, GAsyncResult *result, void *cookie) {
    GVariant *reply = api.g_dbus_connection_call_finish((GDBusConnection *)source, result, NULL);
    struct service *s = &le.hid;
    if ((uintptr_t)cookie != le.generation) {
        if (reply) api.g_variant_unref(reply);
        return;
    }
    if (!reply) {
        if (s->at < 0) return retry();
        /* A reference we can't read or an input that refuses notifications must not
         * disable the other keys on a composite device. */
        s->reports[s->at++].notify = 0;
        return next_reference();
    }
    if (s->at >= 0 && s->reports[s->at].notify) {
        s->reports[s->at].notify = 2; /* subscribed */
        /* Don't displace a working controller until an input channel is live. */
        if (!s->ready && !(s->ready = le_map(le.link, le.out, s->address, s->layout, s->size))) {
            call(s->reports[s->at].path, CHAR, "StopNotify", NULL, NULL, NULL);
            s->reports[s->at].notify = 0;
            api.g_variant_unref(reply);
            return;
        }
        ++s->at;
    } else {
        GVariant *value = api.g_variant_get_child_value(reply, 0);
        gsize n = 0;
        const unsigned char *data = api.g_variant_get_fixed_array(value, &n, 1);
        if (s->at < 0) {
            if (n && n <= sizeof s->layout) {
                memcpy(s->layout, data, n);
                s->size = (int)n;
            }
            s->at = 0;
        } else if (n == 2 && data[1] == 1) {
            struct channel *c = &s->reports[s->at];
            c->id = data[0], c->notify = 1;
            call(c->path, CHAR, "StartNotify", NULL, "()", read_done);
        } else
            ++s->at;
        api.g_variant_unref(value);
    }
    api.g_variant_unref(reply);
    if (s->size && (s->at == s->n || !s->reports[s->at].notify)) next_reference();
}

/* Stock asks for Classic only. Join the user's scan for a short LE HID scan. BlueZ merges
 * clients' filters. Releasing our session never stops the player's discovery session. */
#define ADAPTER_PATH "/org/bluez/hci0"
static void filter_set(GObject *source, GAsyncResult *result, void *cookie) {
    GVariant *reply = api.g_dbus_connection_call_finish((GDBusConnection *)source, result, NULL);
    if (!reply) return;
    api.g_variant_unref(reply);
    if ((GDBusConnection *)source == le.bus && le.scan_end && le.now < le.scan_end)
        call(ADAPTER_PATH, ADAPTER, "StartDiscovery", NULL, NULL, NULL);
}

static void discovery(GVariant *props) {
    gboolean on;
    if (!api.g_variant_lookup(props, "Discovering", "b", &on) || le.discovery == on) return;
    le.discovery = on;
    if (!on) {
        le.scan_end = 0;
        return;
    }
    le.scan_end = le.now + SCAN_MS;
    call(ADAPTER_PATH, ADAPTER, "SetDiscoveryFilter",
         api.g_variant_new_parsed(
             "({'Transport': <'le'>, 'UUIDs': <['" UUID("1812") "']>, 'DuplicateData': <false>},)"),
         "()", filter_set);
}

static void listed(GObject *source, GAsyncResult *result, void *cookie) {
    GVariant *reply = api.g_dbus_connection_call_finish((GDBusConnection *)source, result, NULL);
    if ((uintptr_t)cookie != le.generation) {
        if (reply) api.g_variant_unref(reply);
        return;
    }
    le.pending = 0;
    if (!reply) {
        le.retry = le.now + RETRY, le.dirty = 1;
        return;
    }
    if (le.dirty) { /* a device changed during GetManagedObjects */
        api.g_variant_unref(reply);
        return;
    }
    GVariant *objects = api.g_variant_get_child_value(reply, 0);
    GVariant *adapter = properties(objects, ADAPTER_PATH, ADAPTER);
    if (adapter) {
        discovery(adapter);
        api.g_variant_unref(adapter);
    }
    struct service s = { 0 };
    if (find_service(objects, &s)) find_reports(objects, &s);
    api.g_variant_unref(objects);
    api.g_variant_unref(reply);
    if (!strcmp(s.path, le.hid.path)) return;
    drop();
    if (!*s.path) return;
    if (!*s.map || !s.n) return retry();
    le.hid = s;
    le.hid.at = -1; /* read the map before the references */
    read_value(s.map, CHAR);
}

static void notify(const char *path, GVariant *props) {
    for (int i = 0; i < le.hid.n; ++i) {
        struct channel *c = &le.hid.reports[i];
        if (c->notify != 2 || strcmp(path, c->path)) continue;
        gboolean on;
        if (api.g_variant_lookup(props, "Notifying", "b", &on) && !on) return retry();
        GVariant *value;
        if (api.g_variant_lookup(props, "Value", "@ay", &value)) {
            gsize n = 0;
            const unsigned char *data = api.g_variant_get_fixed_array(value, &n, 1);
            if (n && n <= 512) le_report(le.link, le.out, c->id, data, (int)n);
            api.g_variant_unref(value);
        }
        return;
    }
}

static void changed(GDBusConnection *bus, const char *sender, const char *path, const char *iface,
                    const char *signal, GVariant *args, void *data) {
    if (bus != le.bus) return;
    if (!strcmp(iface, PROPERTIES)) {
        const char *what;
        GVariant *props;
        api.g_variant_get(args, "(&s@a{sv}as)", &what, &props, NULL);
        if (!strcmp(what, CHAR))
            notify(path, props);
        else if (!strcmp(what, DEVICE)) {
            static const char *const fields[] = { "Connected", "Paired", "Bonded",
                                                  "ServicesResolved", "Blocked" };
            for (int i = 0; i < 5; ++i) {
                gboolean on;
                if (!api.g_variant_lookup(props, fields[i], "b", &on)) continue;
                if (!strcmp(le.hid.device, path) && (i == 4 ? on : !on)) drop();
                le.dirty = 1;
            }
        } else if (!strcmp(what, ADAPTER) && !strcmp(path, ADAPTER_PATH))
            discovery(props);
        api.g_variant_unref(props);
    } else if (!strcmp(signal, "InterfacesRemoved")) {
        const char *gone;
        api.g_variant_get(args, "(&oas)", &gone, NULL);
        if (*le.hid.path &&
            (!strcmp(gone, le.hid.device) || !strncmp(gone, le.hid.path, strlen(le.hid.path)))) {
            drop();
            le.dirty = 1;
        }
    } else if (!strcmp(signal, "InterfacesAdded")) {
        GVariant *ifaces = api.g_variant_get_child_value(args, 1), *props;
        if (api.g_variant_lookup(ifaces, SERVICE, "@a{sv}", &props)) {
            if (!strcasecmp(string(props, "UUID", "&s"), UUID("1812"))) le.dirty = 1;
            api.g_variant_unref(props);
        }
    } else { /* org.bluez changed owners */
        drop();
        le.discovery = le.scan_end = le.retry = 0;
        le.dirty = 1;
    }
}

static void connect_bus(void) {
    le.bus = api.g_bus_get_sync(G_BUS_TYPE_SYSTEM, NULL, NULL);
    if (!le.bus) {
        le.retry = le.now + RETRY;
        return;
    }
    api.g_dbus_connection_set_exit_on_close(le.bus, FALSE);
    api.g_dbus_connection_signal_subscribe(le.bus, BLUEZ, PROPERTIES, "PropertiesChanged", NULL,
                                           NULL, 0, changed, NULL, NULL);
    api.g_dbus_connection_signal_subscribe(le.bus, BLUEZ, MANAGER, NULL, "/", NULL, 0, changed,
                                           NULL, NULL);
    api.g_dbus_connection_signal_subscribe(le.bus, "org.freedesktop.DBus", "org.freedesktop.DBus",
                                           "NameOwnerChanged", "/org/freedesktop/DBus", BLUEZ, 0,
                                           changed, NULL, NULL);
    le.dirty = 1;
}

static int due(int wait, long at) {
    long ms = at > le.now ? at - le.now : 0;
    return wait < 0 || ms < wait ? (int)ms : wait;
}

/* Share poll with the Classic channels and the finger. No extra wakeups on an idle connection.
 * GLib's default context here only has GIO's wakeup fd and sources for pending calls. */
int le_poll(struct link *l, struct out *o, struct pollfd *fds, int count, int wait, long now) {
    static int loaded;
    if (!loaded) loaded = load() ? 1 : -1;
    if (loaded < 0) return poll(fds, count, wait);
    le.now = now, le.link = l, le.out = o;
    if (le.bus && api.g_dbus_connection_is_closed(le.bus)) {
        drop();
        api.g_object_unref(le.bus);
        le.bus = NULL;
        le.discovery = le.scan_end = 0;
        le.retry = now + RETRY;
    }
    if (!le.bus && now >= le.retry) connect_bus();
    if (!le.bus) return poll(fds, count, due(wait, le.retry));
    if (le.scan_end && now >= le.scan_end) {
        call(ADAPTER_PATH, ADAPTER, "StopDiscovery", NULL, NULL, NULL);
        le.scan_end = 0;
    }
    if (le.scan_end) wait = due(wait, le.scan_end);
    if (le.dirty && !le.pending) {
        if (now >= le.retry) {
            le.dirty = 0, le.pending = 1;
            call("/", MANAGER, "GetManagedObjects", NULL, "(a{oa{sa{sv}}})", listed);
        } else
            wait = due(wait, le.retry);
    }
    GMainContext *ctx = api.g_main_context_default();
    struct pollfd p[32];
    int priority, timeout;
    if (!api.g_main_context_acquire(ctx)) return poll(fds, count, wait);
    if (api.g_main_context_prepare(ctx, &priority)) wait = 0;
    int m = api.g_main_context_query(ctx, priority, &timeout, (GPollFD *)(p + count), 32 - count);
    if (timeout >= 0 && (wait < 0 || timeout < wait)) wait = timeout;
    memcpy(p, fds, count * sizeof *fds);
    int fits = m >= 0 && m <= 32 - count;
    int result = poll(p, count + (fits ? m : 0), wait);
    le.now = now_ms();
    memcpy(fds, p, count * sizeof *fds);
    if (result >= 0 && fits && api.g_main_context_check(ctx, priority, (GPollFD *)(p + count), m))
        api.g_main_context_dispatch(ctx);
    api.g_main_context_release(ctx);
    return result;
}
