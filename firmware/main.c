/* Teach both automatic ground grasps at 190 mm. */
#include "manipulator.h"
#include "grasp_paths.h"

int main(void)
{
    enum { EXTEND_FROM = 3, CLOSE_AT = 10 };
    static const struct PickupPath paths[] = {
        {path_58, COUNT(path_58), EXTEND_FROM, CLOSE_AT, 1},
        {path_66, COUNT(path_66), EXTEND_FROM, CLOSE_AT, 1},
        {auto_ground_190, COUNT(auto_ground_190), 3, 8, 1},
        {auto_lying_can, COUNT(auto_lying_can), 5, 10, 1},
    };
    /* Recovery unwinds the interrupted motion without clearing its waypoint
     * or accumulating stack frames across operator stops. */
    (void)__builtin_setjmp(idle_context);
    run_pickup(0, paths);
}
