#ifndef DE2_AX12A_H
#define DE2_AX12A_H

#include <stdint.h>

/* All calls are serialized on the shared bus. Return 0 for an acknowledged
 * success, a positive AX error byte, -1 for a rejected argument/command, or
 * -2 if no valid status packet arrived. A silent WRITE may still have executed. */
#define AX_PORT ((volatile uint32_t *)0x10000014u)
enum { AX_DATA, AX_COMMAND, AX_PAIR };
enum { AX_INVALID = -1, AX_NO_STATUS = -2 };
enum { AX_TORQUE_ENABLE_ADDR = 24 };

/* An application may opt into repeating the same absolute write or PING
 * when the motor's reply is missing. The default is a single attempt. */
#ifndef AX_TRANSFER_ATTEMPTS
#define AX_TRANSFER_ATTEMPTS 1
#endif
#ifndef AX_WAIT_SERVICE
#define AX_WAIT_SERVICE() ((void)0)
#endif

static inline int ax_command_once(unsigned id, unsigned address, unsigned bytes, uint32_t data,
                                  unsigned flags)
{
    if (id > 253 || address > 255 || bytes > 4) return AX_INVALID;
    AX_WAIT_SERVICE();
    while (AX_PORT[AX_COMMAND] & 1u) AX_WAIT_SERVICE();
    AX_PORT[AX_DATA] = data;
    AX_PORT[AX_COMMAND] = flags | (bytes << 16) | (address << 8) | id;
    uint32_t status;
    while ((status = AX_PORT[AX_COMMAND]) & 1u) AX_WAIT_SERVICE();
    AX_WAIT_SERVICE();
    if (status & 4u) return AX_INVALID;
    return (status & 2u) ? (int)((status >> 8) & 255u) : AX_NO_STATUS;
}

static inline int ax_transfer_once(unsigned id, unsigned address, unsigned bytes, uint32_t data)
{
    return ax_command_once(id, address, bytes, data, 0);
}

#define AX_READBACK (*(volatile const uint32_t *)0x1000003cu)
static inline int ax_read_word(unsigned id, unsigned address, unsigned *word)
{
    for (unsigned attempt = 1; ; ++attempt) {
        int result = ax_command_once(id, address, 2, 0, 1u << 19);
        if (result == 0) *word = AX_READBACK & 0xffffu;
        if (result != AX_NO_STATUS || attempt >= AX_TRANSFER_ATTEMPTS) return result;
    }
}

static inline int ax_transfer(unsigned id, unsigned address, unsigned bytes, uint32_t data)
{
    for (unsigned attempt = 1; ; ++attempt) {
        int result = ax_transfer_once(id, address, bytes, data);
        if (result != AX_NO_STATUS || attempt >= AX_TRANSFER_ATTEMPTS) return result;
    }
}

static inline int ax_ping(unsigned id) { return ax_transfer(id, 0, 0, 0); }

static inline int ax_torque(unsigned id, unsigned enabled)
{
    if (enabled > 1) return AX_INVALID;
    return ax_transfer(id, AX_TORQUE_ENABLE_ADDR, 1, enabled);
}

/* One-time EEPROM configuration with torque disabled. Both limits zero select
 * Wheel Mode; e.g. (0, 1023) selects Joint Mode. Allow EEPROM settling before use. */
static inline int ax_angle_limits(unsigned id, unsigned cw, unsigned ccw)
{
    if (cw > ccw || ccw > 1023) return AX_INVALID;
    return ax_transfer(id, 6, 4, (ccw << 16) | cw);
}

/* Wheel Mode, viewed at the shaft: positive = CCW, negative = CW, zero = stop. */
static inline int ax_wheel(unsigned id, int output)
{
    if (output < -1023 || output > 1023) return AX_INVALID;
    unsigned raw = output < 0 ? 1024u + (unsigned)(-output) : (unsigned)output;
    return ax_transfer(id, 32, 2, raw);
}

/* Joint Mode. Speed 0 is the AX-12A maximum speed setting. */
static inline int ax_joint(unsigned id, unsigned position, unsigned speed)
{
    if (position > 1023 || speed > 1023) return AX_INVALID;
    return ax_transfer(id, 30, 4, (speed << 16) | position);
}

#endif
