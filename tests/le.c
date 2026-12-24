/* Exercise the real GATT client without opening a radio or writing an input device.
 * The Python fixture owns org.bluez on a private test bus and reads the Q2 events on stdout. */
#define NO_MAIN
#define BT_STORE "/tmp/q2-devices-check/empty"
#include "../src/devices.c"

int main(void) {
    struct link l = { 0 };
    struct out o = { .keyfd = 1, .wheelfd = 1 };
    link_reset(&l);
    for (;;) {
        struct pollfd done = { 0, POLLIN, 0 };
        if (le_poll(&l, &o, &done, 1, -1, now_ms()) < 0) return 1;
        if (done.revents) return 0;
    }
}
