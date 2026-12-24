/* Library > Apps > Devices. The player draws the lists and the test field. Keep its requests
 * on the input loop so showing a page never waits for a keyboard, or a key for a page. */
#ifndef BROWSE_SOCKET
#define BROWSE_SOCKET "/tmp/q2-devices.browse.sock"
#endif
#ifndef CAPS
#define CAPS "/tmp/q2-addon.caps"
#endif

static struct {
    int server, client;
    char request[512]; /* the longest op here takes a single 63-byte field, escaped */
    size_t used;
    long deadline;
} menu = { .server = -1, .client = -1 };

static int can_type(void) {
    FILE *f = fopen(CAPS, "r");
    if (!f) return 0;
    char word[64];
    while (fscanf(f, "%63s", word) == 1)
        if (!strcmp(word, "typing")) return fclose(f), 1;
    fclose(f);
    return 0;
}

static const char *bt_status(const struct link *l) {
    if (!l->le && l->intr < 0) return l->ctrl >= 0 ? "Connecting..." : "No input device connected";
    if (l->kind == NONE) return "Unsupported input device";
    if (l->kind != REMOTE) return l->le ? "LE controller connected" : "Controller connected";
    if (l->hid.keyboard) return l->le ? "LE keyboard connected" : "Keyboard connected";
    return l->le ? "LE remote connected" : "Remote connected";
}

static void menu_reply(const struct link *l, long now) {
    char id[11], op[16], end, reply[1024];
    if (strncmp(menu.request, "Q2SPOT/1\n", 9) ||
        sscanf(menu.request + 9, "%10[0-9]%*1[\t]%15[a-z]%c", id, op, &end) != 3 ||
        (end != '\n' && end != '\t'))
        return;
    const char *kbd = usb.fd < 0 ? "Connect via USB-C OTG" : "Connected";
    const char *bt = bt_status(l);
    int n;
    if (!strcmp(op, "menu") || !strcmp(op, "test")) {
        /* The test field returns here. Its text is never saved or echoed. */
        n = snprintf(reply, sizeof reply,
                     "Q2SPOT/1\n%s\tok\trefresh\t\n"
                     "list\tusb\tUSB Keyboard\t%s\t\t\n"
                     "list\tbt\tBluetooth\t%s\t\t\n"
                     "%s"
                     "list\tkeys\tKeyboard Controls\t\t\t\n",
                     id, kbd, bt,
                     can_type() ? "field\ttest\tTry Typing\tUS layout, text is not saved\t\t\n"
                                : "info\t\tTyping\tRequires Q2 Pod 2.0.9\t\t\n");
    } else if (!strcmp(op, "usb")) {
        n = snprintf(reply, sizeof reply,
                     "Q2SPOT/1\n%s\tok\trefresh\t\n"
                     "info\t\tKeyboard or receiver\t%s\t\t\n"
                     "info\t\t2.4 GHz receiver\tPair it with the keyboard first\t\t\n"
                     "info\t\tWith Bluetooth off\tOpen Devices to start USB\t\t\n",
                     id, usb.fd < 0 ? "Use a USB-C OTG adapter" : "Connected");
    } else if (!strcmp(op, "bt")) {
        n = snprintf(reply, sizeof reply,
                     "Q2SPOT/1\n%s\tok\trefresh\t\n"
                     "info\t\tInput status\t%s\t\t\n"
                     "info\t\tSystem settings\tOpen Wireless > Bluetooth\t\t\n"
                     "info\t\tPut device in pairing mode\tScan now, then select it\t\t\n",
                     id, bt);
    } else if (!strcmp(op, "keys")) {
        n = snprintf(reply, sizeof reply,
                     "Q2SPOT/1\n%s\tok\t\t\n"
                     "info\t\tUp and Down\tScroll like the wheel\t\t\n"
                     "info\t\tEnter and Esc\tSelect or go back\t\t\n"
                     "info\t\tLeft and Right\tPrevious or next track\t\t\n"
                     "info\t\tSpace plays or pauses music\t\t\t\n",
                     id);
    } else
        return;
    if (usb.fd < 0 && usb.uevent < 0 && !usb.at) usb.at = now;
    if (n > 0 && n < (int)sizeof reply)
        send(menu.client, reply, (size_t)n, MSG_NOSIGNAL | MSG_DONTWAIT);
}

static void menu_open(void) {
    struct sockaddr_un a = { AF_UNIX, BROWSE_SOCKET };
    menu.server = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (menu.server < 0) return;
    unlink(BROWSE_SOCKET);
    if (bind(menu.server, (void *)&a, sizeof a) || chmod(BROWSE_SOCKET, 0600) ||
        listen(menu.server, 2)) {
        say("Devices page: errno %d", errno);
        close(menu.server);
        menu.server = -1;
    }
}

static void menu_drop(void) {
    if (menu.client >= 0) close(menu.client);
    menu.client = -1;
    memset(menu.request, 0, menu.used);
    menu.used = 0;
}

static void menu_close(void) {
    menu_drop();
    if (menu.server >= 0) close(menu.server), unlink(BROWSE_SOCKET);
    menu.server = -1;
}

static int menu_due(long now) {
    if (menu.client < 0) return -1;
    return menu.deadline > now ? (int)(menu.deadline - now) : 0;
}

static void menu_poll(const struct link *l, long now, int incoming, int ready) {
    if (ready && menu.client >= 0) {
        ssize_t n =
            read(menu.client, menu.request + menu.used, sizeof menu.request - menu.used - 1);
        if (n > 0) {
            menu.used += (size_t)n;
            if (menu.request[menu.used - 1] == '\n' && menu.used > 9) {
                menu_reply(l, now);
                menu_drop();
            } else if (menu.used == sizeof menu.request - 1)
                menu_drop();
        } else if (!n || (errno != EAGAIN && errno != EINTR))
            menu_drop();
    }
    if (!menu_due(now)) menu_drop();
    if (incoming) {
        int fd = accept4(menu.server, NULL, NULL, SOCK_CLOEXEC | SOCK_NONBLOCK);
        if (fd < 0) return;
        menu_drop();
        menu.client = fd;
        menu.deadline = now + 1000;
    }
}
