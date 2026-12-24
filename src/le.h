#ifndef LE_H
#define LE_H
#include <poll.h>

/* A BlueZ HID service, feeding the same decoder and outputs as a Classic link. */
struct link;
struct out;
long now_ms(void);
int le_map(struct link *l, struct out *o, const char *address, const unsigned char *map, int n);
void le_report(struct link *l, struct out *o, int id, const unsigned char *data, int n);
void le_lost(struct link *l, struct out *o);

int le_poll(struct link *l, struct out *o, struct pollfd *fds, int count, int wait, long now);
#endif
