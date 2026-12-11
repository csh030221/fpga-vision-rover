/* RC driving between arm operations. Included by manipulator.h. */
#include "track_ramp.h"

enum { DRIVE_UP = 1, DRIVE_DOWN = 2, DRIVE_LEFT = 4, DRIVE_RIGHT = 8, DRIVE_LINK_MS = 500 };

/* CAD order is front-right, front-left, rear-right, rear-left.
 * Positive AX wheel output is CCW when looking at the output shaft. */
static void drive_output(int left, int right)
{
    check(ax_wheel(1, -right));
    check(ax_wheel(2,  left));
    check(ax_wheel(3, -right));
    check(ax_wheel(4,  left));
}

static void track_torque(unsigned on)
{
    for (unsigned id = 1; id <= 4; ++id) check(ax_torque(id, on));
}

#include "autonomy.h"
enum { JOG_BASE = 0x410, GRASP_SIDE = 0x420, GRASP_OVERHEAD, ARM_HOME };
static int jogged;
static void jog_joint(unsigned code)
{
    unsigned joint = (code - JOG_BASE) / 2;
    int position = commanded[joint];
    int goal = position + ((code & 1) ? 2 : -2);
    int minimum = joint == 4 ? 512 : joint_limits[joint][0];
    if (goal < minimum) goal = minimum;
    if (goal > joint_limits[joint][1]) goal = joint_limits[joint][1];
    if (goal == position) return;
    unsigned actual;
    check(ax_read_word(ids[joint], 36, &actual));
    if (actual > (unsigned)goal + 4 || (int)actual < goal - 4) return;
    if (joint == 4 && goal < position) {
        unsigned load;
        check(ax_read_word(ids[joint], 40, &load));
        if ((load & 1023) >= 130) return;
    }
    set_joint_goal(joint, goal, 18);
    commanded[joint] = goal;
    jogged = 1;
}

/* A nonzero return is a completed pickup click while parked. After deposit,
 * selection is disabled but motion still requires a fresh direction press. */
static unsigned drive_or_pick(unsigned allowed)
{
    unsigned click = 0, direction = 0, requested = 0, step = 0;
    int locked = last_buttons != 0, powered = 0;
    uint32_t next_step = MILLIS, next_blink = next_step + 500u;
    unsigned held_joint = 0, jog_time = MILLIS - 60;
    unsigned idle_led = READY;
    LEDS = READY;
    for (;;) {
        uint32_t now = MILLIS;
        if ((requested || click) && now - last_radio_ms >= DRIVE_LINK_MS) {
            locked = 1;
            requested = click = 0;
        }
        if (held_joint && now - last_radio_ms >= DRIVE_LINK_MS) {
            held_joint = 0;
            locked = 1;
        }
        int report = read_buttons();
        if (report == 0) held_joint = 0;
        if (held_joint && report > 0 && (unsigned)report != held_joint) locked = 1;
        if (report == 0) {
            locked = 0;
            requested = 0;
            if (click) {
                if (jogged && click != ARM_HOME) { click = 0; continue; }
                return click;
            }
        } else if (report > 0 && !locked) {
            unsigned key = (unsigned)report;
            if (allowed && key >= JOG_BASE && key < JOG_BASE + 2 * JOINTS &&
                !powered && !requested && !click) {
                held_joint = key;
                if (MILLIS - last_radio_ms < 150 && now - jog_time >= 60) {
                    jog_time = now;
                    jog_joint(key);
                }
                continue;
            }
            if (key == DRIVE_UP || key == DRIVE_DOWN || key == DRIVE_LEFT || key == DRIVE_RIGHT) {
                requested = key;
                if (click) { requested = 0; locked = 1; }
                click = 0;
            } else if ((((key & allowed) && !(key & (key - 1u)))
                        || (allowed && (auto_command(key) || (key >= GRASP_SIDE && key <= ARM_HOME)))
                       ) &&
                       !powered && (!click || click == key)) {
                click = key;
            } else {
                requested = click = 0;
                locked = 1;
            }
        }
        if (!requested) {
            if (powered) {
                drive_output(0, 0);
                track_torque(0);
                powered = 0;
                direction = step = 0;
                idle_led = READY;
                next_blink = now + 500u;
            }
            if (!allowed && (int32_t)(now - next_blink) >= 0) {
                idle_led ^= READY;
                next_blink = now + 500u;
            }
            LEDS = idle_led;
            continue;
        }
        if (!powered) {
            track_torque(1);  /* All four last acknowledged wheel targets are zero. */
            powered = 1;
            next_step = MILLIS;
            LEDS = MOVING;
            continue;        /* Recheck radio before issuing the first motion. */
        }
        if ((int32_t)(now - next_step) < 0) continue;
        next_step = now + TRACK_STEP_MS;
        if (step && direction != requested) {
            --step;
        } else {
            direction = requested;
            if (step < TRACK_RAMP_STEPS) ++step;
        }
        int output = track_ramp_output(step);
        int left  = (direction == DRIVE_DOWN || direction == DRIVE_LEFT)  ? -output : output;
        int right = (direction == DRIVE_DOWN || direction == DRIVE_RIGHT) ? -output : output;
        drive_output(left, right);
    }
}
