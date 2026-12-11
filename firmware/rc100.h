#ifndef DE2_RC100_H
#define DE2_RC100_H
#include <stdint.h>
#define ZIG ((volatile const uint32_t *)0x10000020u)
enum { AVAILABLE, DATA, STAMP_MS, UART_ERRORS, INTERFACE_ID };
struct rc_parser { uint32_t header, payload, length, previous_ms; };

/* Returns 1 for a complete FF 55 packet, -1 for bad complements, else 0. */
static inline int rc100_byte(struct rc_parser *p, unsigned data, uint32_t ms, unsigned *buttons)
{
    if ((data & 0x100u) || ms - p->previous_ms > 100u) p->length = 0;
    p->previous_ms = ms;
    p->header = (p->header << 8) | (p->payload >> 24);
    p->payload = (p->payload << 8) | (data & 255u);
    if (p->length < 6) ++p->length;
    if (p->length != 6 || (p->header & 65535u) != 0xff55u) return 0;
    if (((p->payload ^ (p->payload >> 8)) & 0x00ff00ffu) != 0x00ff00ffu) return -1;
    *buttons = (p->payload >> 24) | (p->payload & 0xff00u);
    p->length = 0;
    return 1;
}
#endif
