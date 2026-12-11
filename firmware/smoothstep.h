#ifndef DE2_SMOOTHSTEP_H
#define DE2_SMOOTHSTEP_H
#include <stdint.h>

enum { SMOOTHSTEP_STEPS = 25, SMOOTHSTEP_ONE = 1024 };

/* 3u^2 - 2u^3, sampled at u = step/25. */
static inline uint16_t smoothstep_q10(unsigned step)
{
    static const uint16_t curve[] = {
        0, 5, 19, 41, 70, 106, 149, 196, 247, 303, 360, 420, 481,
        543, 604, 664, 721, 777, 828, 875, 918, 954, 983, 1005, 1019, 1024
    };
    _Static_assert(sizeof curve / sizeof curve[0] == SMOOTHSTEP_STEPS + 1, "ramp length");
    return curve[step];
}
#endif
