#ifndef DE2_TRACK_RAMP_H
#define DE2_TRACK_RAMP_H
#include "smoothstep.h"

enum { TRACK_LIMIT = 461 };
enum { TRACK_STEP_MS = 40, TRACK_RAMP_STEPS = SMOOTHSTEP_STEPS };

/* One second of cubic smoothstep (3u^2 - 2u^3). The caller supplies step 0..25. */
static inline int track_ramp_output(unsigned step)
{
    return (TRACK_LIMIT * smoothstep_q10(step) + 512) >> 10;
}
#endif
