/* Physical US keyboard. Choose typing or navigation once, at key down. An Enter that closes a
 * field must never press Centre on the page that replaces it. */
#include "keyboard.h"
#include <errno.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#ifndef TYPING_SOCKET
#define TYPING_SOCKET "/run/q2-typing"
#endif
#define TYPE_REPEAT_MS 55
#define HELD 0x80

static unsigned navigation(int key) {
    switch (key) {
    case 0x28:
    case 0x58:
        return K_CENTRE;
    case 0x29:
    case 0x2a:
        return K_RETURN;
    case 0x2c:
        return K_PLAY;
    case 0x4f:
        return K_NEXT;
    case 0x50:
        return K_PREV;
    case 0x51:
    case 0x4e: /* Page Down */
        return K_DOWN;
    case 0x52:
    case 0x4b: /* Page Up */
        return K_UP;
    default:
        return 0;
    }
}

/* The typing capability's one-byte keys. Back and forward, beginning and end are Ctrl-B/F/A/E. */
static int character(int key, int shift, int caps) {
    if (key >= 4 && key <= 29) return (shift != caps ? 'A' : 'a') + key - 4;
    if (key >= 30 && key <= 39) return (shift ? "!@#$%^&*()" : "1234567890")[key - 30];
    if (key >= 0x2c && key <= 0x38)
        return (shift ? " _+{}|~:\"~<>?" : " -=[]\\#;'\x60,./")[key - 0x2c];
    if (key >= 0x54 && key <= 0x63) return "/*-+\r1234567890."[key - 0x54];
    switch (key) {
    case 0x28:
        return 13;
    case 0x29:
        return 27;
    case 0x2a:
        return 8;
    case 0x4a:
    case 0x4b:
    case 0x52:
        return 1;
    case 0x4d:
    case 0x4e:
    case 0x51:
        return 5;
    case 0x4f:
        return 6;
    case 0x50:
        return 2;
    case 0x64:
        return shift ? '|' : '\\';
    default:
        return 0;
    }
}

void keyboard_close(struct keyboard *k) {
    if (k->repeat) close(k->fd);
    k->repeat = 0;
}

static int send_key(int fd, unsigned char c) {
    return send(fd, &c, 1, MSG_DONTWAIT | MSG_NOSIGNAL) == 1 || errno == EAGAIN;
}

/* Keep the connected socket for the repeat only. Closing the field drops the connection, so a
 * held key can't spill into a later field even if it opens between repeats. */
static int type(struct keyboard *k, int usage, int key, long now) {
    static const struct sockaddr_un a = { AF_UNIX, TYPING_SOCKET };
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return 0;
    if (connect(fd, (const void *)&a, sizeof a)) {
        close(fd);
        return 0;
    }
    keyboard_close(k);
    if (send_key(fd, (unsigned char)key) && key != 13 && key != 27) {
        k->fd = fd, k->repeat = usage, k->again = now + REPEAT_FIRST_MS;
    } else
        close(fd);
    return 1;
}

int keyboard_repeat(struct keyboard *k, long now) {
    if (!k->repeat) return -1;
    if (now >= k->again) {
        if (!send_key(k->fd, k->held[k->repeat] & 127)) {
            keyboard_close(k);
            return -1;
        }
        k->again = now + TYPE_REPEAT_MS;
    }
    return (int)(k->again - now);
}

static int pressed(const struct keyset *s, int key) {
    return !!(s->bits[key / 32] & (1u << (key % 32)));
}

unsigned keyboard_read(struct keyboard *k, const struct keyset *down, long now, int dry) {
    unsigned keys = 0;
    int shift = pressed(down, 0xe1) || pressed(down, 0xe5);
    int shortcut = down->bits[7] & 0xdd; /* Ctrl, Alt or GUI on either side */
    if (pressed(down, 0x39) && !k->held[0x39]) k->caps ^= 1;
    if (shortcut) keyboard_close(k);
    for (int i = 4; i < 256; ++i) {
        if (!pressed(down, i)) {
            if (i == k->repeat) keyboard_close(k);
            k->held[i] = 0;
        } else if (!k->held[i]) {
            int c = shortcut ? 0 : character(i, shift, k->caps);
            if (c && !dry && type(k, i, c, now))
                k->held[i] = HELD | c;
            else {
                unsigned nav = shortcut ? 0 : navigation(i);
                k->held[i] = nav ? nav : HELD;
            }
        }
        keys |= k->held[i] & HELD ? 0 : k->held[i];
    }
    return keys;
}
