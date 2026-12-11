#ifndef HUSKYLENS_H
#define HUSKYLENS_H

/* First-generation HuskyLens, UART 9600 8N1. */
#include <stdint.h>
#define CAMERA_IO ((volatile uint32_t *)0x10000000u)
enum { STATUS, HUSKY_DATA, HUSKY_MS };
#ifndef HUSKY_SERVICE
#define HUSKY_SERVICE() ((void)0)
#endif
#ifndef HUSKY_TX_SERVICE
#define HUSKY_TX_SERVICE() HUSKY_SERVICE()
#endif
enum { TX_READY = 1, RX_FULL = 2, RX_FAULT = 4 };
/* The FPGA has a one-byte camera register. Preserve RX while waiting for
 * wheel acknowledgements if a recovery timer expires inside a camera reply. */
static uint8_t camera_queue[32];
static unsigned camera_in, camera_out, camera_overrun;
static void buffer_camera_byte(void)
{
    if (!(CAMERA_IO[STATUS] & RX_FULL)) return;
    unsigned byte = CAMERA_IO[HUSKY_DATA];
    if (camera_in - camera_out == sizeof(camera_queue)) camera_overrun = 1;
    else camera_queue[camera_in++ % sizeof(camera_queue)] = (uint8_t)byte;
}
enum { INFO = 0x29, BLOCK = 0x2a };
enum { ALGORITHM_TAG = 0x0005 };
struct frame { unsigned cmd; uint8_t data[10]; };

enum { HUSKY_FRAME_MS = 180, HUSKY_ALGORITHM_ACK_MS = 1000 };

/* All bytes in a transaction share a deadline, including header search. */
static int receive_byte_with_timeout(uint32_t start, unsigned timeout_ms)
{
    while (CAMERA_IO[HUSKY_MS] - start < timeout_ms) {
        HUSKY_SERVICE();
        unsigned status = CAMERA_IO[STATUS];
        if (status & RX_FAULT) break;
        if (camera_overrun) break;
        if (camera_out != camera_in) return camera_queue[camera_out++ % sizeof(camera_queue)];
        if (status & RX_FULL) return CAMERA_IO[HUSKY_DATA];
    }
    return -1;
}

static inline int receive_byte(uint32_t start)
{
    return receive_byte_with_timeout(start, HUSKY_FRAME_MS);
}

static int read_frame(struct frame *f, uint32_t start)
{
    int a = 0, b;
    do {
        b = receive_byte(start);
        if (b < 0) return 0;
        if (a == 0x55 && b == 0xaa) break;
        a = b;
    } while (1);
    if (receive_byte(start) != 0x11 || receive_byte(start) != 10) return 0;
    int cmd = receive_byte(start);
    if (cmd < 0) return 0;
    f->cmd = cmd;
    unsigned sum = 0x55 + 0xaa + 0x11 + 10 + cmd;
    for (unsigned i = 0; i < sizeof(f->data); ++i) {
        b = receive_byte(start);
        if (b < 0) return 0;
        f->data[i] = b;
        sum += b;
    }
    return receive_byte(start) == (int)(sum & 255);
}

static unsigned word(const uint8_t *p) { return p[0] | (unsigned)p[1] << 8; }

struct husky_block {
    unsigned id, x, y, width, height, frame_number;
};
enum husky_result { MODEL_PENDING = -3, CAMERA_ERROR = -1,
                    NO_BLOCK = 0, FOUND_BLOCK = 1, MULTIPLE_BLOCKS = 2 };
enum { REQUEST_ALL_BLOCKS = 0x21, REQUEST_LEARN = 0x36 };
enum husky_selection { UNIQUE_TAG, SUPPORTED_CLASS, TAG_CANDIDATE };

/* Discard leftovers after an interrupted transaction and check for an idle line. */
static int husky_quiet(void)
{
    uint32_t start = CAMERA_IO[HUSKY_MS], quiet = start;
    camera_overrun = 0;
    camera_out = camera_in;
    while (CAMERA_IO[HUSKY_MS] - quiet < 25) {
        HUSKY_TX_SERVICE();
        if (camera_in != camera_out) { camera_out = camera_in; quiet = CAMERA_IO[HUSKY_MS]; }
        if (CAMERA_IO[HUSKY_MS] - start >= 180) return 0;
        if (CAMERA_IO[STATUS] & RX_FULL) {
            (void)CAMERA_IO[HUSKY_DATA];
            quiet = CAMERA_IO[HUSKY_MS];
        }
    }
    CAMERA_IO[STATUS] = 0;
    return 1;
}

static int husky_send(unsigned command, unsigned length, unsigned value)
{
    uint8_t bytes[] = {0x55, 0xaa, 0x11, length, command, value, value >> 8, 0};
    unsigned sum = 0;
    if (!husky_quiet()) return 0;
    for (unsigned i = 0; i <= length + 5; ++i) {
        unsigned byte = i == length + 5 ? (sum & 255u) : bytes[i];
        uint32_t start = CAMERA_IO[HUSKY_MS];
        while (!(CAMERA_IO[STATUS] & TX_READY)) {
            HUSKY_TX_SERVICE();
            if (CAMERA_IO[HUSKY_MS] - start >= 180) return 0;
        }
        CAMERA_IO[HUSKY_DATA] = byte;
        sum += byte;
    }
    return 1;
}

static int husky_ack(unsigned cmd, unsigned value)
{
    if (!husky_send(cmd, 2, value)) return 0;
    uint32_t start = CAMERA_IO[HUSKY_MS];
    /* Switching models on the physical lens took up to 409 ms before OK. */
    unsigned timeout = (cmd == 0x2d || cmd == 0x36) ? HUSKY_ALGORITHM_ACK_MS : HUSKY_FRAME_MS;
    static const uint8_t ok[] = {0x55,0xaa,0x11,0,0x2e,0x3e};
    for (unsigned i=0; i<sizeof(ok); ++i)
        if (receive_byte_with_timeout(start, timeout) != ok[i]) return 0;
    return 1;
}

static inline int husky_set_algorithm(unsigned algorithm) { return husky_ack(0x2d, algorithm); }

/* Always consume the complete reply, even after a candidate is selected.
 * mask selects learned IDs. For registration, ID 0 must be alone on screen. */
static inline int husky_read_tags(enum husky_selection selection, unsigned mask,
                                  unsigned preferred, struct husky_block *b)
{
    if (!husky_send(REQUEST_ALL_BLOCKS, 0, 0)) return CAMERA_ERROR;
    uint32_t start = CAMERA_IO[HUSKY_MS];
    struct frame f;
    if (!read_frame(&f, start) || f.cmd != INFO) return CAMERA_ERROR;
    unsigned count = word(f.data);
    b->frame_number = word(f.data + 4);
    if (!count && !word(f.data + 2) && !b->frame_number) return MODEL_PENDING;
    int result = NO_BLOCK;
    for (unsigned i = 0; i < count; ++i) {
        if (!read_frame(&f, start) || f.cmd != BLOCK) return CAMERA_ERROR;
        start = CAMERA_IO[HUSKY_MS];
        unsigned id = word(f.data + 8), width = word(f.data + 4);
        if (!id && selection == TAG_CANDIDATE && count == 1) {
            /* A single unlearned marker can be registered with the selected ID. */
        } else if (id < 1 || id > 3 || !(mask & (1u << id))) continue;
        if (result == FOUND_BLOCK &&
            (width < b->width || (width == b->width && (id != preferred || b->id == preferred)))) continue;
        b->id = id; b->width = width;
        b->x = word(f.data); b->y = word(f.data + 2); b->height = word(f.data + 6);
        result = FOUND_BLOCK;
    }
    return result;
}

#endif
