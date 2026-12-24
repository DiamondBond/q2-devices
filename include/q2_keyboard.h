#ifndef Q2_KEYBOARD_H
#define Q2_KEYBOARD_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* The daemon sends a 67-byte datagram: k SPACE, 64 hex digits, LF.
 * Call reset on client startup; retain state between valid snapshots.
 * The application owns focus, key repeat and socket lifecycle. */
typedef struct {
    uint8_t keys[32];
    int caps;
    unsigned repeat_usage;
    uint64_t repeat_at, last_report;
} q2_keyboard;
typedef void (*q2_key_fn)(void *ctx, unsigned usage, int pressed, unsigned mods, int ascii);

static inline int q2_key_down(const uint8_t *keys, unsigned u) {
    return u < 256 && !!(keys[u / 8] & (1u << (u % 8)));
}
static inline int q2_key_hex(unsigned char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
static inline void q2_keyboard_reset(q2_keyboard *k) { memset(k, 0, sizeof *k); }
static inline int q2_key_ascii(unsigned u, unsigned mods, int caps) {
    int shift = !!(mods & 0x22);
    if (mods & 0xdd) return 0; /* Ctrl, Alt, GUI shortcuts are not text. */
    if (u >= 4 && u <= 29) return ((shift ^ !!caps) ? 'A' : 'a') + (int)(u - 4);
    if (u >= 30 && u <= 39) return (shift ? "!@#$%^&*()" : "1234567890")[u - 30];
    switch (u) {
    case 44:
        return ' ';
    case 45:
        return shift ? '_' : '-';
    case 46:
        return shift ? '+' : '=';
    case 47:
        return shift ? '{' : '[';
    case 48:
        return shift ? '}' : ']';
    case 49:
        return shift ? '|' : 92;
    case 51:
        return shift ? ':' : ';';
    case 52:
        return shift ? '"' : 39;
    case 53:
        return shift ? '~' : 96;
    case 54:
        return shift ? '<' : ',';
    case 55:
        return shift ? '>' : '.';
    case 56:
        return shift ? '?' : '/';
    default:
        return 0;
    }
}
static inline int q2_keyboard_feed(q2_keyboard *k, const char *msg, size_t n, q2_key_fn callback,
                                   void *ctx) {
    uint8_t next[32], old[32];
    unsigned i, u, mods;
    if (!k || !msg || n != 67 || msg[0] != 'k' || msg[1] != ' ' || msg[66] != '\n') return 0;
    for (i = 0; i < 32; ++i) {
        int a = q2_key_hex((unsigned char)msg[2 + i * 2]),
            b = q2_key_hex((unsigned char)msg[3 + i * 2]);
        if (a < 0 || b < 0) return 0;
        next[i] = (uint8_t)(a * 16 + b);
    }
    memcpy(old, k->keys, 32);
    memcpy(k->keys, next, 32);
    mods = next[28];
    if (q2_key_down(next, 57) && !q2_key_down(old, 57)) k->caps = !k->caps;
    if (callback) {
        for (u = 0; u < 256; ++u)
            if (q2_key_down(old, u) && !q2_key_down(next, u)) callback(ctx, u, 0, mods, 0);
        for (u = 0; u < 256; ++u)
            if (!q2_key_down(old, u) && q2_key_down(next, u))
                callback(ctx, u, 1, mods, q2_key_ascii(u, mods, k->caps));
    }
    return 1;
}
/* Optional timed API: repeat printable keys, Backspace, Delete and arrows.
 * The transport periodically refreshes snapshots while a key is held. */
static inline int q2_keyboard_feed_at(q2_keyboard *k, const char *msg, size_t n, uint64_t now,
                                      q2_key_fn cb, void *ctx) {
    uint8_t old[32];
    if (!k) return 0;
    memcpy(old, k->keys, 32);
    if (!q2_keyboard_feed(k, msg, n, cb, ctx)) return 0;
    k->last_report = now;
    if (!q2_key_down(k->keys, k->repeat_usage)) k->repeat_usage = 0;
    for (unsigned u = 4; u < 224; u++)
        if (q2_key_down(k->keys, u) && !q2_key_down(old, u) &&
            (q2_key_ascii(u, k->keys[28], k->caps) || u == 42 || u == 76 || (u >= 79 && u <= 82))) {
            k->repeat_usage = u;
            k->repeat_at = now + 400;
        }
    return 1;
}
static inline void q2_keyboard_tick(q2_keyboard *k, uint64_t now, q2_key_fn cb, void *ctx) {
    if (!k) return;
    if (now - k->last_report > 1500) {
        if (cb)
            for (unsigned u = 0; u < 256; u++)
                if (q2_key_down(k->keys, u)) cb(ctx, u, 0, 0, 0);
        memset(k->keys, 0, 32);
        k->repeat_usage = 0;
        return;
    }
    unsigned u = k->repeat_usage;
    if (u && now >= k->repeat_at) {
        k->repeat_at = now + 70;
        if (cb) cb(ctx, u, 2, k->keys[28], q2_key_ascii(u, k->keys[28], k->caps));
    }
}
#endif
