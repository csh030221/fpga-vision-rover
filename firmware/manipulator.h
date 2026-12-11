#ifndef MANIPULATOR_H
#define MANIPULATOR_H

/* Integrated control for the tracked base and five-axis arm.
 * Start supported at the calibrated neutral pose. SW17 holds the CPU. */
#define AX_TRANSFER_ATTEMPTS 3
static void buffer_camera_byte(void);
#define AX_WAIT_SERVICE() buffer_camera_byte()
#include "ax12a.h"
#include "rc100.h"
#include "joint_ramp.h"

#define MILLIS (*(volatile const uint32_t *)0x10000008u)
#define LEDS   (*(volatile uint32_t *)0x10000010u)
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

enum { JOINTS = 5, TICK_MS = 40, SPEED_LIMIT = 32 };
enum { EXTEND_TICK_MS = 42, EXTEND_SPEED = 25, CONTACT_DWELL_MS = 400 };
enum { FREE_CRUISE_MS = 17, FREE_SPEED = 75, CARRY_CRUISE_MS = 22, CARRY_SPEED = 38 };
enum { JAW_TICK_MS = 29, JAW_SPEED = 43, RELEASE_TICK_MS = 29, RELEASE_SPEED = 27 };
enum move_mode { NORMAL_MOVE, EXTEND_MOVE, CARRY_MOVE, FAST_ARM_MOVE, OVERHEAD_MOVE };
enum { SLIM = 16, WIDE = 32, PREPARE = 64, STOP = 128, CENTER_ONLY = 256, BALL = 512 };
enum { RECOVER = PREPARE | CENTER_ONLY };
enum { IDLE, READY, MOVING, FAULT };

typedef uint16_t Pose[JOINTS];

struct PickupPath {
    const Pose *poses;
    uint8_t count;
    uint8_t extend_from, close_at;  /* Zeroes disable the slow approach and pre-close dwell. */
    uint8_t smooth_motion;  /* 190 mm program uses eased motion and a slower loaded arm. */
};

static const uint8_t ids[JOINTS] = {8, 7, 6, 15, 9};
/* AX EEPROM addresses 6 and 8, read from the installed arm. Indexed like ids[]. */
static const uint16_t joint_limits[JOINTS][2] = {
    {31, 558}, {48, 983}, {0, 713}, {0, 1023}, {494, 613}
};
static Pose commanded = {512, 512, 512, 512, 512};
static struct rc_parser parser;
#include "ball_path.h"
static uint32_t last_radio_ms;
static unsigned last_buttons;
static void *idle_context[5];
static int recovered;
static int auto_active, unloaded_return;
static const struct PickupPath *return_path;
static unsigned return_leg, grip_goal;

static int radio_frame(void);
static void halt(void)
{
    auto_active = 0;
    LEDS = FAULT;
    /* Leave the last small position targets in place to support the arm. */
    unsigned pressed = 0;
    uint32_t entered = MILLIS;
    for (;;) {
        for (unsigned id = 1; id <= 4; ++id)
            (void)ax_transfer_once(id, AX_TORQUE_ENABLE_ADDR, 1, 0);
        uint32_t start = MILLIS;
        while (MILLIS - start < 250u) {
            int key = radio_frame();
            if (key < 0 || (int32_t)(last_radio_ms - entered) < 0) continue;
            if (key == 0 && pressed && last_radio_ms - pressed < 500u) {
                recovered = 1;
                __builtin_longjmp(idle_context, 1);
            }
            pressed = key == RECOVER ? last_radio_ms : 0;
        }
    }
}

static void check(int result)
{
    if (result != 0) halt();
}

static void set_joint_goal(unsigned joint, unsigned goal, unsigned speed)
{
    if (goal < joint_limits[joint][0] || goal > joint_limits[joint][1]) halt();
    check(ax_joint(ids[joint], goal, speed));
}

/* -1 means no new complete, fresh button report. */
static int radio_frame(void)
{
    while (ZIG[AVAILABLE]) {
        unsigned data = ZIG[DATA];
        unsigned stamp = ZIG[STAMP_MS], buttons;
        if (rc100_byte(&parser, data, stamp, &buttons) == 1 && MILLIS - stamp < 500u) {
            last_radio_ms = stamp;
            last_buttons = buttons;
            return (int)buttons;
        }
    }
    return -1;
}

static int read_buttons(void)
{
    int key = radio_frame();
    if (key >= 0 && (key & STOP)) halt();
    if (auto_active && (key > 0 || MILLIS - last_radio_ms >= 500u)) halt();
    return key;
}

static void dwell(unsigned ms)
{
    uint32_t start = MILLIS;
    while (MILLIS - start < ms) (void)read_buttons();
}

/* Act once on release of a single permitted button. Held repeats never start
 * another run; an intervening chord or a different key cancels the click. */
static unsigned wait_click(unsigned allowed)
{
    unsigned down = 0;
    for (;;) {
        int report = read_buttons();
        if (report < 0) continue;
        unsigned buttons = (unsigned)report;
        if (!buttons && down) return down;
        down = (buttons & allowed) && !(buttons & (buttons - 1u)) ? buttons : 0;
    }
}

#include "drive.h"

/* ID 9 closes towards decreasing counts. The minimum is shared by all pickups.
 * Pause at the first loaded step so confirmation cannot tighten the grasp. */
enum { GRIP_MIN = 512, GRIP_SPEED = 12, GRIP_STEP_MS = 40, GRIP_THRESHOLD = 100, GRIP_SAMPLES = 3 };
enum { STANDING_CAN_LOAD = 130, LYING_CAN_LOAD = 120 };

static unsigned jaw_read(unsigned reg)
{
    unsigned word = 0;
    (void)read_buttons();
    check(ax_read_word(ids[4], reg, &word));
    if ((reg == 40 && word > 2047u) || (reg == 36 && word > 1023u)) halt();
    return word;
}

static void close_until_loaded(unsigned speed, unsigned step_ms, unsigned threshold)
{
    const unsigned limit = GRIP_MIN;
    unsigned open = commanded[4], position = jaw_read(36);
    const unsigned start_position = position;
    if (position + 3 < open || position > open + 3 ||
        (jaw_read(40) & 1023u) >= GRIP_THRESHOLD) halt();
    unsigned samples = 0;
    uint32_t start = MILLIS;
    do {
        if (!samples && commanded[4] > limit) {
            unsigned next = commanded[4] - 1u;
            set_joint_goal(4, next, speed);
            commanded[4] = next;
        }
        dwell(samples ? GRIP_STEP_MS : step_ms);
        unsigned load = jaw_read(40) & 1023u;
        position = jaw_read(36);
        if (load >= threshold) {
            if (++samples == GRIP_SAMPLES) {
                if (position >= start_position || position + 3u < limit) halt();
                return;
            }
        } else {
            samples = 0;
            if (position > commanded[4] + 8u) halt();
        }
    } while (MILLIS - start < (open - limit) * 80u + 400u);
    halt();  /* Empty, or no stable contact. No lift command. */
}

static unsigned pose_span(const Pose start, const Pose target)
{
    unsigned span = 0;
    for (unsigned j = 0; j < JOINTS; ++j) {
        int delta = (int)target[j] - start[j];
        unsigned magnitude = (unsigned)(delta < 0 ? -delta : delta);
        if (magnitude > span) span = magnitude;
    }
    return span;
}

static unsigned move_ticks(unsigned span, enum move_mode mode)
{
    return mode == EXTEND_MOVE || mode == CARRY_MOVE ? span : (span + 1u) / 2u;
}

static struct arm_timing joint_timing(enum move_mode mode, int jaw_moves, unsigned edge)
{
    if (mode == EXTEND_MOVE) return arm_tick_timing(edge, EXTEND_TICK_MS, EXTEND_SPEED);
    if (mode == CARRY_MOVE && jaw_moves) return arm_tick_timing(edge, RELEASE_TICK_MS, RELEASE_SPEED);
    if (mode == CARRY_MOVE) return arm_tick_timing(edge, CARRY_CRUISE_MS, CARRY_SPEED);
    if (jaw_moves) return arm_tick_timing(edge, JAW_TICK_MS, JAW_SPEED);
    if (mode == OVERHEAD_MOVE) return arm_tick_timing(edge, 20, 64);
    return arm_tick_timing(edge, FREE_CRUISE_MS, FREE_SPEED);
}

/* The approach passes intermediate waypoints without stopping the whole arm.
 * A joint that pauses or reverses at one still needs its own speed ramp. */
struct approach_window {
    unsigned before, after;
    const uint16_t *previous, *next;  /* Waypoints outside the current segment. */
};

static int changes_direction(int delta, int adjacent)
{
    return adjacent == 0 || (delta < 0) != (adjacent < 0);
}

static void move_to(const Pose target, enum move_mode mode, int smooth,
                    const struct approach_window *window)
{
    unsigned magnitude[JOINTS], remainder[JOINTS] = {0};
    unsigned span = pose_span(commanded, target);
    int direction[JOINTS];
    int jaw_moves = commanded[4] != target[4];
    unsigned before = window ? window->before : 0, after = window ? window->after : 0;
    unsigned ease_in = 0, ease_out = 0;
    for (unsigned j = 0; j < JOINTS; ++j) {
        int delta = (int)target[j] - commanded[j];
        direction[j] = delta < 0 ? -1 : 1;
        magnitude[j] = delta < 0 ? (unsigned)-delta : (unsigned)delta;
        if (window && window->previous && changes_direction(delta, (int)commanded[j] - window->previous[j]))
            ease_in |= 1u << j;
        if (window && window->next && changes_direction(delta, (int)window->next[j] - target[j]))
            ease_out |= 1u << j;
    }
    unsigned ticks = move_ticks(span, mode);
    for (unsigned tick = 0; tick < ticks; ++tick) {
        unsigned from_start = before + tick, to_stop = after + ticks - 1u - tick;
        unsigned edge = from_start < to_stop ? from_start : to_stop;
        struct arm_timing timing = {TICK_MS, SPEED_LIMIT};
        if (smooth) timing = joint_timing(mode, jaw_moves, edge);
        for (unsigned j = 0; j < JOINTS; ++j) {
            remainder[j] += magnitude[j];
            uint16_t next = commanded[j];
            while (remainder[j] >= ticks) {
                remainder[j] -= ticks;
                next += direction[j];
            }
            if (next != commanded[j]) {
                unsigned speed = timing.speed;
                if (smooth) {
                    unsigned axis_edge = edge;
                    if ((ease_in & (1u << j)) && tick < axis_edge) axis_edge = tick;
                    unsigned remaining = ticks - 1u - tick;
                    if ((ease_out & (1u << j)) && remaining < axis_edge) axis_edge = remaining;
                    if (axis_edge < edge) speed = joint_timing(mode, jaw_moves, axis_edge).speed;
                    speed = axis_speed_limit(speed, magnitude[j], span);
                }
                (void)read_buttons();
                set_joint_goal(j, next, speed);
                commanded[j] = next;
            }
        }
        dwell(timing.interval_ms);
    }
    if (jaw_moves) dwell(800);
    else if (!window && mode != EXTEND_MOVE && span >= 20u) dwell(400);
}

/* Retrace one leg at a time. A stop keeps the unfinished leg for R + Prepare. */
static void retrace_arm(void)
{
    while (return_path && return_leg) {
        const uint16_t *prev = return_path->poses[return_leg - 1];
        Pose retreat;
        for (unsigned j = 0; j < JOINTS; ++j) retreat[j] = prev[j];
        if (prev[4] == return_path->poses[return_path->close_at][4]) {
            if (unloaded_return) retreat[4] = return_path->poses[return_path->count - 1][4];
            else
            if (return_leg > return_path->close_at) retreat[4] = grip_goal;
        }
        move_to(retreat, CARRY_MOVE, 1, 0);
        --return_leg;
    }
    return_path = 0;
    unloaded_return = 0;
}

static void run_pickup(const Pose prepare_via, const struct PickupPath paths[])
{
    LEDS = IDLE;
    /* Park all four tracks before arming any joint. */
    int track_fault = 0;
    for (unsigned id = 1; id <= 4; ++id) {
        if (ax_torque(id, 0) != 0) track_fault = 1;
    }
    check(track_fault);
    for (unsigned id = 1; id <= 4; ++id) check(ax_wheel(id, 0));
    if ((AX_READBACK >> 16) != 0x4158u) halt();
    if (ZIG[INTERFACE_ID] != 0x5a494701u) halt();
    for (unsigned j = 0; j < JOINTS; ++j) check(ax_ping(ids[j]));

    unsigned allowed = PREPARE | CENTER_ONLY;
    if (recovered) allowed = PREPARE;
    unsigned setup = wait_click(allowed);
    LEDS = MOVING;
    /* Operator verifies physical neutral before PREPARE. Setup commands
     * the indexed neutral pose before enabling torque on the arm. */
    for (unsigned j = 0; j < JOINTS; ++j) {
        (void)read_buttons();
        if (recovered) {
            unsigned actual = 0;
            check(ax_read_word(ids[j], 36, &actual));
            if (actual + 16u < commanded[j] || actual > commanded[j] + 16u) halt();
        }
        set_joint_goal(j, commanded[j], SPEED_LIMIT);
    }
    for (unsigned j = 0; j < JOINTS; ++j) {
        (void)read_buttons();
        check(ax_torque(ids[j], 1));
    }
    dwell(800);
    /* For horn indexing with the links removed: hold neutral until power off,
     * regardless of later pickup button presses. */
    if (setup == CENTER_ONLY) {
        LEDS = READY;
        for (;;) (void)read_buttons();
    }
    retrace_arm();
    for (unsigned id = 1; id <= 4; ++id) {
        (void)read_buttons();
        check(ax_angle_limits(id, 0, 0));
    }
    dwell(100);
    if (prepare_via) move_to(prepare_via, NORMAL_MOVE, paths[0].smooth_motion, 0);
    move_to(paths[0].poses[0], NORMAL_MOVE, paths[0].smooth_motion, 0);

    LEDS = READY;
    unsigned selection;
manual_ready:
    jogged = 0;
    do {
        selection = drive_or_pick(SLIM | WIDE | BALL);
        if (selection == ARM_HOME) {
            auto_active = 1;
            LEDS = MOVING;
            move_to(paths[0].poses[0], NORMAL_MOVE, 1, 0);
            auto_active = 0;
            jogged = 0;
            selection = 0;
        }
        if (auto_command(selection)) selection = run_auto(selection);
    } while (!selection);
    const struct PickupPath *path = selection == BALL ? &ball_pickup : &paths[selection == WIDE];
    unsigned grip_speed = GRIP_SPEED, grip_step_ms = GRIP_STEP_MS;
    unsigned grip_threshold = GRIP_THRESHOLD;
    for (;;) {
    int overhead_pick = 0;
    int preset = selection == GRASP_SIDE || selection == GRASP_OVERHEAD;
    if (selection == AUTO_PICK || preset) {
        if (preset) { auto_active = 1; auto_log.state = A_PICK; }
        overhead_pick = preset ? selection == GRASP_OVERHEAD : auto_log.pickup_median_y > FRAME_CENTER_Y;
        path = &paths[2 + overhead_pick];
        grip_threshold = overhead_pick ? LYING_CAN_LOAD : STANDING_CAN_LOAD;
        grip_speed = overhead_pick ? 23 : 20;
        grip_step_ms = overhead_pick ? 22 : 25;
    }
    return_path = path;
    grip_goal = path->poses[path->close_at][4];
    enum move_mode extend_mode = EXTEND_MOVE, carry_mode = CARRY_MOVE;
    if (selection == AUTO_PICK || preset) extend_mode = carry_mode = FAST_ARM_MOVE;
    if (selection == BALL) {
        extend_mode = carry_mode = OVERHEAD_MOVE;
        grip_step_ms = 28;
        grip_speed = 18;
    }
    unsigned approach_ticks = 0, passed = 0;
    for (unsigned p = path->extend_from; p < path->close_at; ++p)
        approach_ticks += move_ticks(pose_span(path->poses[p-1], path->poses[p]), extend_mode);
    LEDS = MOVING;
    for (unsigned p = 1; p < path->count; ++p) {
        return_leg = p;
        const uint16_t *target = path->poses[p];
        enum move_mode mode = NORMAL_MOVE;
        if (path->smooth_motion && p > path->close_at) mode = CARRY_MOVE;
        if (p == path->close_at) dwell(CONTACT_DWELL_MS);
        Pose carry_target;
        if (p == path->close_at) {
            close_until_loaded(grip_speed, grip_step_ms, grip_threshold);
            grip_goal = commanded[4];
            continue;
        }
        if (p > path->close_at && target[4] == path->poses[path->close_at][4]) {
            /* The shared CAD table marks the carry span with its nominal jaw
             * angle. Active grip holds the confirmed target throughout it. */
            for (unsigned j = 0; j < 4; ++j) carry_target[j] = target[j];
            carry_target[4] = commanded[4];
            target = carry_target;
        }
        if (p >= path->extend_from && p < path->close_at) {
            unsigned steps = move_ticks(pose_span(commanded, target), extend_mode);
            struct approach_window window = {
                passed, approach_ticks - passed - steps,
                p > path->extend_from ? path->poses[p-2] : 0,
                p+1 < path->close_at ? path->poses[p+1] : 0
            };
            move_to(target, extend_mode, path->smooth_motion, &window);
            passed += steps;
        } else {
            if (mode == CARRY_MOVE && commanded[4] == target[4]) mode = carry_mode;
            if (mode == NORMAL_MOVE && extend_mode == OVERHEAD_MOVE) mode = OVERHEAD_MOVE;
            move_to(target, mode, path->smooth_motion, 0);
        }
        if ((selection == AUTO_PICK || preset) && p == 2) {
            pickup_drive(A_GRIP_CREEP, overhead_pick ? TOP_CREEP_MS : SIDE_CREEP_MS);
            auto_log.state = A_PICK;
        }
        if ((selection == AUTO_PICK || preset) && p == path->close_at + 3u) {
            pickup_drive(A_DROP_RIGHT, DROP_PIVOT_MS);
            pickup_drive(A_DROP_ADVANCE, DROP_TRAVEL_MS);
            auto_log.state = A_PICK;
        }
    }

    if (selection != AUTO_PICK && !preset) break;
    /* The object is on the ground. Retract along the open-jaw approach. */
    /* Skip the lower contact point once the object has been released. */
    return_leg = path->close_at - 1;
    unloaded_return=1;
    retrace_arm();
    pickup_drive(A_DROP_BACK, DROP_TRAVEL_MS);
    pickup_drive(A_REJOIN, DROP_PIVOT_MS);
    if (preset) { auto_active = 0; auto_log.state = A_IDLE; goto manual_ready; }
    run_auto(AUTO_PICK);
    }
    /* Manual single-shot: no verified path back from the deposit pose with the can on the deck. */
    auto_active = 0;
    (void)drive_or_pick(0);
}

#endif
