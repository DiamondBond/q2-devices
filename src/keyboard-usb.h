/* USB keyboards and 2.4 GHz receivers, included by devices.c.
 *
 * The Q2's port takes a USB device through an OTG adapter, but its kernel has no hid-generic, so a
 * keyboard gets neither an input device nor a hidraw one. This reads it through usbfs, as a driver
 * of its own: it claims the keyboard's HID interfaces, reads their report descriptors and keeps a
 * request waiting on each interrupt endpoint. The kernel's uevents say when to look, so nothing is
 * polled. A device with sound is passed over unless it has a boot keyboard: a USB DAC's own buttons
 * stay its. One USB keyboard at a time, while Bluetooth is on, as the app runs only then. */
#include <linux/netlink.h>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#ifndef USB_SYS
#define USB_SYS "/sys/bus/usb/devices"
#endif
#ifndef USB_DEV
#define USB_DEV "/dev/bus/usb"
#endif
#ifndef usb_ioctl
#define usb_ioctl ioctl
#endif
#define USB_BUF 1024
#define USB_ERRORS 10 /* bad transfers in a row before the device is let go */

struct usb_part {
    struct link link;
    struct usbdevfs_urb urb;
    u8 buf[USB_BUF];
    int iface, ep, len, busy, errors;
};
struct usb_if { /* a HID interface, from the device's descriptors */
    int num, boot, ep, desc;
};
static struct {
    int fd, uevent, parts;
    long at;          /* when to look, 0 never */
    char skip[8][28]; /* devices looked at and left: "bus/device" */
    unsigned nskip;
    struct usb_part part[KB_PARTS];
} usb = { .fd = -1, .uevent = -1 };

/* The HID interfaces of configuration cfg in the descriptors d (n bytes, as sysfs has them): how
 * many, and whether it has sound. */
static int usb_parse(const u8 *d, int n, int cfg, struct usb_if *f, int max, int *audio) {
    int k = 0, in = 0, hid = 0;
    *audio = 0;
    for (int i = 0; i + 2 <= n && d[i] >= 2 && i + d[i] <= n; i += d[i]) {
        const u8 *p = d + i;
        if (p[1] == 2 && p[0] >= 9) in = p[5] == cfg, hid = 0;
        if (!in) continue;
        if (p[1] == 4 && p[0] >= 9) { /* an interface: its first setting is the one in use */
            hid = p[5] == 3 && !p[3] && k < max;
            *audio |= p[5] == 1;
            if (hid) f[k++] = (struct usb_if){ p[2], p[6] == 1 && p[7] == 1, 0, 0 };
        }
        if (hid && p[1] == 0x21 && p[0] >= 9 && p[6] == 0x22) f[k - 1].desc = le16(p + 7);
        if (hid && p[1] == 5 && p[0] >= 7 && (p[2] & 0x80) && (p[3] & 3) == 3 && !f[k - 1].ep)
            f[k - 1].ep = p[2];
    }
    return k;
}

static int usb_attr(const char *dir, const char *name, char *buf, int size) {
    char path[256];
    if (snprintf(path, sizeof path, "%s/%s", dir, name) >= (int)sizeof path) return -1;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    int n = (int)read(fd, buf, (size_t)size - 1);
    close(fd);
    buf[n < 0 ? 0 : n] = 0;
    return n;
}

/* The device's usbfs node, or one made from its number where /dev has none. */
static int usb_node(const char *dir, int bus, int dev) {
    char path[64], s[32];
    unsigned ma, mi;
    snprintf(path, sizeof path, USB_DEV "/%03d/%03d", bus, dev);
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd >= 0 || errno != ENOENT || usb_attr(dir, "dev", s, sizeof s) < 0 ||
        sscanf(s, "%u:%u", &ma, &mi) != 2)
        return fd;
    static const char made[] = "/dev/q2-devices.usb";
    unlink(made);
    if (mknod(made, S_IFCHR | 0600, makedev(ma, mi))) return -1;
    fd = open(made, O_RDWR | O_CLOEXEC);
    unlink(made);
    return fd;
}

static int usb_control(int fd, int type, int req, int value, int iface, void *data, int len) {
    struct usbdevfs_ctrltransfer c = { (u8)type, (u8)req, (u16)value, (u16)iface,
                                       (u16)len, 1000,    data };
    return usb_ioctl(fd, USBDEVFS_CONTROL, &c);
}

static int usb_submit(struct usb_part *p) {
    memset(&p->urb, 0, sizeof p->urb);
    p->urb.type = USBDEVFS_URB_TYPE_INTERRUPT;
    p->urb.endpoint = (u8)p->ep;
    p->urb.buffer = p->buf, p->urb.buffer_length = p->len;
    p->urb.usercontext = p;
    p->busy = !usb_ioctl(usb.fd, USBDEVFS_SUBMITURB, &p->urb);
    return p->busy;
}

/* Give an interface back to the kernel's driver, if it has one. */
static void usb_release(int fd, int iface) {
    struct usbdevfs_ioctl c = { iface, USBDEVFS_CONNECT, 0 };
    usb_ioctl(fd, USBDEVFS_RELEASEINTERFACE, &iface);
    usb_ioctl(fd, USBDEVFS_IOCTL, &c);
}

static void usb_detach(struct out *o, const char *why, long now) {
    if (usb.fd < 0) return;
    say("USB keyboard gone (%s)", why);
    for (int i = 0; i < usb.parts; ++i) {
        struct usb_part *p = &usb.part[i];
        if (p->busy) usb_ioctl(usb.fd, USBDEVFS_DISCARDURB, &p->urb);
        usb_release(usb.fd, p->iface);
        keyboard_drop(o, KB_USB + i, now);
    }
    close(usb.fd); /* any request left ends with it */
    usb.fd = -1, usb.parts = 0;
    memset(usb.part, 0, sizeof usb.part);
}

/* Claim the device's keyboard at sysfs dir: 1 read, 0 not a keyboard, -1 couldn't be asked. */
static int usb_attach(const char *dir, int bus, int dev) {
    static u8 d[8192];
    char s[32];
    struct usb_if f[8];
    int audio, boot = 0, keyboard = 0, failed = 0;
    int cfg = usb_attr(dir, "bConfigurationValue", s, sizeof s) > 0 ? atoi(s) : 0;
    int len = usb_attr(dir, "descriptors", (char *)d, sizeof d);
    int n = usb_parse(d, len < 0 ? 0 : len, cfg, f, 8, &audio);
    for (int i = 0; i < n; ++i) boot |= f[i].boot;
    if (!n || (audio && !boot)) return 0;
    int fd = usb_node(dir, bus, dev);
    if (fd < 0) return say("USB %d/%d: errno %d", bus, dev, errno), -1;
    usb.fd = fd, usb.parts = 0;
    for (int i = 0; i < n && usb.parts < KB_PARTS; ++i) {
        struct usb_part *p = &usb.part[usb.parts];
        struct usbdevfs_disconnect_claim c = { (unsigned)f[i].num,
                                               USBDEVFS_DISCONNECT_CLAIM_IF_DRIVER, "usbhid" };
        if (!f[i].ep || !f[i].desc) continue;
        if (usb_ioctl(fd, USBDEVFS_DISCONNECT_CLAIM, &c)) {
            failed = 1, say("USB interface %d: errno %d", f[i].num, errno);
            continue;
        }
        int got =
            usb_control(fd, 0x81, 6, 0x2200, f[i].num, d, f[i].desc < 4096 ? f[i].desc : 4096);
        memset(p, 0, sizeof *p);
        link_reset(&p->link);
        hid_parse(d, got < 0 ? 0 : got, &p->link.hid);
        failed |= got < 0;
        int size = p->link.hid.insize;
        if (!p->link.hid.nf || p->link.hid.gamepad || size < 1 || size > USB_BUF) {
            usb_release(fd, f[i].num);
            continue;
        }
        p->link.kind = KEYBOARD, p->iface = f[i].num, p->ep = f[i].ep, p->len = size;
        keyboard |= p->link.hid.keyboard;
        ++usb.parts;
    }
    for (int i = 0; keyboard && i < usb.parts; ++i) {
        struct usb_part *p = &usb.part[i];
        if (p->link.hid.keyboard) /* its full reports, not the BIOS's, and only on a change */
            usb_control(fd, 0x21, 0x0b, 1, p->iface, 0, 0),
                usb_control(fd, 0x21, 0x0a, 0, p->iface, 0, 0);
        if (!usb_submit(p)) failed = 1, keyboard = 0;
    }
    if (keyboard) return say("USB keyboard %d/%d: %d interfaces", bus, dev, usb.parts), 1;
    for (int i = 0; i < usb.parts; ++i) {
        if (usb.part[i].busy) usb_ioctl(fd, USBDEVFS_DISCARDURB, &usb.part[i].urb);
        usb_release(fd, usb.part[i].iface);
    }
    close(fd);
    usb.fd = -1, usb.parts = 0;
    memset(usb.part, 0, sizeof usb.part);
    return failed ? -1 : 0;
}

static void usb_scan(long now) {
    glob_t g;
    usb.at = 0;
    if (glob(USB_SYS "/*/descriptors", 0, 0, &g)) return;
    for (size_t i = 0; i < g.gl_pathc && usb.fd < 0; ++i) {
        char *dir = g.gl_pathv[i], bus[8], dev[8], id[28];
        dir[strlen(dir) - sizeof "/descriptors" + 1] = 0;
        if (usb_attr(dir, "busnum", bus, sizeof bus) < 1 ||
            usb_attr(dir, "devnum", dev, sizeof dev) < 1)
            continue;
        int b = atoi(bus), v = atoi(dev), known = 0;
        snprintf(id, sizeof id, "%d/%d", b, v);
        for (int k = 0; k < 8; ++k) known |= !strcmp(usb.skip[k], id);
        if (known) continue;
        /* a new device has a new number, so one left stays left; one that failed is asked once more
         */
        int r = usb_attach(dir, b, v);
        if (r <= 0) {
            static char again[28];
            if (r < 0 && strcmp(again, id)) {
                strcpy(again, id), usb.at = now + 1000;
                continue;
            }
            strcpy(usb.skip[usb.nskip++ % 8], id);
        }
    }
    globfree(&g);
}

/* A finished request p: its report, and the next. 0 when the device is lost. */
static int usb_done(struct out *o, struct usb_part *p, long now) {
    u8 keys[32];
    unsigned media, ep = (unsigned)p->ep;
    int st = p->urb.status;
    p->busy = 0;
    if (st == -ENODEV || st == -ESHUTDOWN || st == -ENOENT || st == -ECONNRESET) return 0;
    if (st) {
        if (++p->errors >= USB_ERRORS) return 0;
        if (st == -EPIPE) usb_ioctl(usb.fd, USBDEVFS_CLEAR_HALT, &ep);
    } else {
        p->errors = 0;
        if (p->urb.actual_length > 0 &&
            keyboard_read(&p->link, p->buf, p->urb.actual_length, keys, &media))
            keyboard_output(o, KB_USB + (int)(p - usb.part), keys, media, now);
    }
    return usb_submit(p);
}

static int usb_poll(struct out *o, long now) {
    static int begun;
    if (!begun) {
        struct sockaddr_nl a = { .nl_family = AF_NETLINK, .nl_groups = 1 };
        begun = 1, usb.at = now;
        usb.uevent =
            socket(AF_NETLINK, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_KOBJECT_UEVENT);
        if (usb.uevent >= 0 && bind(usb.uevent, (void *)&a, sizeof a))
            close(usb.uevent), usb.uevent = -1;
        if (usb.uevent < 0)
            say("no uevents (errno %d): USB keyboards are looked for at the start alone", errno);
    }
    if (usb.uevent >= 0) {
        char m[4096];
        ssize_t n;
        while ((n = recv(usb.uevent, m, sizeof m - 1, MSG_DONTWAIT)) > 0 ||
               (n < 0 && errno == ENOBUFS)) {
            m[n < 0 ? 0 : n] = 0; /* "add@/devices/…/usb1/1-1", then KEY=value strings */
            if (n < 0 || (!strncmp(m, "add@", 4) && strstr(m, "/usb")) ||
                (!strncmp(m, "bind@", 5) && strstr(m, "/usb")))
                usb.at = now + 300; /* its interfaces come after it */
        }
    }
    if (usb.fd >= 0) {
        struct usbdevfs_urb *u;
        for (int i = 0; i < 64 && usb.fd >= 0; ++i) {
            if (usb_ioctl(usb.fd, USBDEVFS_REAPURBNDELAY, &u)) {
                if (errno != EAGAIN && errno != EINTR)
                    usb_detach(o, "unplugged", now), usb.at = now + 300;
                break;
            }
            if (!usb_done(o, u->usercontext, now))
                usb_detach(o, "unplugged", now), usb.at = now + 300;
        }
    }
    if (usb.fd < 0 && usb.at && now >= usb.at) usb_scan(now);
    if (usb.fd >= 0 || !usb.at) return -1;
    return (int)(usb.at > now ? usb.at - now : 0);
}
