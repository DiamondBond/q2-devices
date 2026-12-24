#ifndef KEYBOARD_H
#define KEYBOARD_H

/* The five physical keys followed by both directions of the wheel. */
enum {
    K_CENTRE = 1 << 0,
    K_RETURN = 1 << 1,
    K_PLAY = 1 << 2,
    K_PREV = 1 << 3,
    K_NEXT = 1 << 4,
    K_UP = 1 << 5,
    K_DOWN = 1 << 6
};
#define NKEYS 5
#define REPEAT_FIRST_MS 380

struct keyset {
    unsigned bits[8]; /* keyboard usage 0..255 */
};
struct keyboard {
    unsigned char held[256]; /* navigation key or 0x80 | character chosen at key down */
    int caps, repeat, fd;
    long again;
};

unsigned keyboard_read(struct keyboard *k, const struct keyset *down, long now, int dry);
int keyboard_repeat(struct keyboard *k, long now);
void keyboard_close(struct keyboard *k);
#endif
