#ifndef JOINT_RAMP_H
#define JOINT_RAMP_H
#include "smoothstep.h"

enum { ARM_RAMP_TICKS = 6, ARM_MIN_SPEED = 4 };
struct ramp_sample {
    unsigned interval_q6; /* 64 is one cruise interval. */
    unsigned speed_q10;
};
/* The integrated 16 KiB image needs stack space for the 60-frame Teach
 * medians. These are the exact six samples of a 1024-step smoothstep integral. */
_Static_assert(ARM_RAMP_TICKS == 6 && SMOOTHSTEP_STEPS == 25 && SMOOTHSTEP_ONE == 1024,
               "Regenerate the arm ramp samples after changing the curve");
static const struct ramp_sample arm_ramp[ARM_RAMP_TICKS] = {
    {368, 149}, {111, 604}, {85, 777}, {73, 918}, {67, 983}, {64, 1019}
};


struct arm_timing { unsigned interval_ms, speed; };

/* Each caller supplies constant cruise settings for its motion class. */
static inline __attribute__((always_inline)) struct arm_timing
arm_tick_timing(unsigned edge, unsigned cruise_ms, unsigned speed_limit)
{
    if (edge >= ARM_RAMP_TICKS) return (struct arm_timing){cruise_ms, speed_limit};
    struct ramp_sample s = arm_ramp[edge];
    unsigned speed = (s.speed_q10 * speed_limit + 512u) >> 10;
    /* A zero AX speed means unlimited. Keep even the last small goal moving. */
    return (struct arm_timing){(s.interval_q6 * cruise_ms + 32u) >> 6,
                               speed < ARM_MIN_SPEED ? ARM_MIN_SPEED : speed};
}

/* Scale the current curve speed by this axis's share of the segment.
 * Rounded integer division by accumulation keeps this small calculation RV32I-only. */
static unsigned axis_speed_limit(unsigned curve_speed, unsigned travel, unsigned span)
{
    if (travel == span) return curve_speed;
    unsigned scaled = 0, remainder = span / 2u;
    for (unsigned i = 0; i < curve_speed; ++i) {
        remainder += travel;
        if (remainder >= span) {
            remainder -= span;
            ++scaled;
        }
    }
    return scaled < ARM_MIN_SPEED ? ARM_MIN_SPEED : scaled;
}
#endif
