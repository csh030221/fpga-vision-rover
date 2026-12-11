/* Used by the combined image after RC Prepare has parked the arm in its Z pose. */
static void service_auto_camera(void);
static void service_camera_idle(void);
#define HUSKY_SERVICE() service_auto_camera()
#define HUSKY_TX_SERVICE() service_camera_idle()
#include "huskylens.h"

enum { AUTO_PICK = PREPARE | BALL, AUTO_PREVIEW = PREPARE | SLIM,
       AUTO_TEACH = PREPARE | WIDE, AUTO_TEACH_2 = AUTO_TEACH + 1, AUTO_TEACH_3 = AUTO_TEACH + 2 };
enum { FOLLOW_WINDOW = 20, MIN_FOLLOW_VOTES = 5, FRAME_STALE_MS = 300, VISION_ATTEMPTS = 5 };
enum { MIN_DRIVE = 115, MIN_TURN = 110, FULL_DRIVE_ERROR = 48, FULL_TURN_ERROR = 80,
       REVERSE_LIMIT = 280, RECOVERY_PERCENT = 30, SCAN_POWER = 240, SCAN_HALF_MS = 200 };
enum { TURN_LIMIT = 180, GOAL_CONFIRM = 2, OPPOSITE_SETS = 2,
       STEP_FORWARD_MS = 500, STEP_RAMP_MS = 160 };
_Static_assert((int)SCAN_POWER <= (int)TRACK_LIMIT && (int)REVERSE_LIMIT <= (int)TRACK_LIMIT, "wheel output limits");
enum { CAMERA_CENTER_X = 160, CAMERA_FX_PX = 240, ANGLE_BAND_CDEG = 300, SETTLE_MS = 180 };
enum { X_BAND = 10, WIDTH_BAND = 3 };
enum { FRAME_CENTER_Y = 120, TOP_CENTER_BAND = 8 };
enum { FAR_X_EXTRA = 15, FAR_ANGLE_EXTRA = 400, WIDE_UNTIL_PERCENT = 70,
       PICK_VOTES = 15, PICK_WINDOWS = 2, OVERSIZED_BOX = 3 };
enum { BLEND_STEPS = 6, BLEND_STEP_MS = TRACK_STEP_MS };
struct pickup_box { unsigned x, y, width; };
/* Initialized RAM preserves the reference across a CPU reset. Zero width means uncalibrated. */
static struct pickup_box pickup_reference[3] = {{160, 0, 0}};
static unsigned tag_mask;
enum { A_IDLE, A_SEARCH, A_CLASSIFY, A_FOLLOW, A_PREVIEW, A_TEACH, A_PICK, A_PATROL,
       A_REGISTERED, A_RETURN, A_DROP_RIGHT, A_REJOIN, A_GRIP_CREEP, A_DROP_ADVANCE, A_DROP_BACK };
/* Keep the diagnostic numbers readable by existing RAM status tools. */
enum { F_CAMERA=1, F_CLASS=3, F_LOST=4, F_HEIGHT=6, F_TEACH_VOTES=11, F_ROUTE_LIMIT=12, F_CALIBRATION=13 };
enum { TEACH_WINDOW = 60, TEACH_MIN_VALID = 20 };
_Static_assert(TEACH_MIN_VALID >= 1 && TEACH_MIN_VALID <= TEACH_WINDOW, "Invalid Teach vote threshold");
enum bearing { LEFT_OF_TARGET, ON_TARGET, RIGHT_OF_TARGET, NO_BEARING };
static volatile struct {
    uint32_t magic, state, fault, class_id, x, y, width, height, frame, reference_x, reference_y, reference_width;
    uint32_t batch_magic, window_size, samples, directions[3];
    uint32_t turn_magic;
    int32_t last_turn_dx;
    uint32_t last_turn_ms;
    uint32_t teach_magic, teach_window, teach_samples, teach_valid, teach_min_valid;
    uint32_t control_magic, teach_attempt, class_attempt;
    int32_t last_turn_cdeg;
    uint32_t reverse_starts;
    uint32_t history_magic, replay, seen_ms, seen_frame, seen_x, seen_width, nudges, attempts_limit, last_nudge;
    uint32_t stream_magic, mean_x, mean_width, valid, moving_frames, turn_power, recovery_ms, recovery_power;
    uint32_t search_magic, loss_stage, opposite_sets, goal_stops;
    uint32_t grasp_magic, pickup_median_y;
} auto_log = { .magic=0x41555431u, .batch_magic=0x564f5445u, .turn_magic=0x5455524eu,
               .teach_magic=0x54434831u, .teach_min_valid=TEACH_MIN_VALID, .control_magic=0x43545232u,
               .history_magic=0x4E444731u, .attempts_limit=VISION_ATTEMPTS, .stream_magic=0x41564731u,
               .search_magic=0x53434832u, .grasp_magic=0x59504b31u };
enum travel { PARKED, FORWARD, BACKWARD, TURN_LEFT, TURN_RIGHT, SCAN_LEFT, SCAN_RIGHT, SCAN_FORWARD };
enum loss_stage { SEARCH_NEW, AGAINST_TURN, STEP_PENDING, STEP_ISSUED, WITH_TURN };
static enum travel travel, last_normal, last_turn;
static uint32_t last_fresh_ms, motion_started, turn_elapsed;
static uint64_t turn_effort;
static unsigned wheel_power, blend_step;
static unsigned pulse_ramp_ms;
static uint32_t blend_started, output_since;
static int left_out, right_out, start_left, start_right, goal_left, goal_right;
static int sweep_side;

static int turning(enum travel m) { return m == TURN_LEFT || m == TURN_RIGHT; }
static int scanning(enum travel m) { return m >= SCAN_LEFT; }

static int auto_command(unsigned key)
{
    return key == AUTO_PICK || key == AUTO_PREVIEW || (key >= AUTO_TEACH && key <= AUTO_TEACH_3);
}

static void auto_fault(unsigned reason)
{
    auto_log.fault = reason;
    halt();
}

/* Accumulate only regular rotation. Recovery pulses never overwrite the reference
 * turn. At its average commanded power, 30% of its duration is 30% of its effort. */
static void record_turn_output(void)
{
    if (!turning(travel)) return;
    uint32_t now = MILLIS;
    unsigned ms = now - output_since;
    output_since = now;
    int yaw = travel == TURN_LEFT ? right_out - left_out : left_out - right_out;
    if (yaw <= 0) return;
    turn_elapsed += ms;
    turn_effort += (uint64_t)ms * ((unsigned)yaw / 2);
}

static void finish_turn_interval(void)
{
    if (!turning(travel)) return;
    record_turn_output();
    if (turn_elapsed) {
        last_turn = travel;
        auto_log.last_turn_ms = turn_elapsed;
        uint64_t sum = turn_effort + turn_elapsed/2;
        uint32_t weight = turn_elapsed;
        /* The RV32I core has a small 32-bit divider in libgcc. Normalize the
         * operands for long uninterrupted turns before the final division. */
        while (sum > UINT32_MAX) { sum >>= 1; weight >>= 1; }
        auto_log.turn_power = (uint32_t)sum / weight;
    }
}

static void park_approach(void)
{
    if (travel == PARKED) return;
    finish_turn_interval();
    drive_output(0, 0);
    track_torque(0);
    travel = PARKED;
    wheel_power = 0;
    left_out = right_out = 0;
}

/* After ambiguous, invalid or stale camera data require a fresh loss window
 * before another correction. A partially issued forward step is never repeated. */
static void interrupt_approach(void)
{
    /* A retried packet supplies no frame. Keep previously completed windows;
     * an actual ambiguous or unique detection breaks the consecutive count. */
    if (auto_log.loss_stage==STEP_PENDING) auto_log.loss_stage=AGAINST_TURN;
    if (auto_log.loss_stage==STEP_ISSUED) auto_log.loss_stage=WITH_TURN;
    park_approach();
}

/* Blend both signed track outputs while torque stays enabled. */
static void update_drive_blend(uint32_t now)
{
    if (blend_step == BLEND_STEPS || now - blend_started < (blend_step+1u)*BLEND_STEP_MS) return;
    unsigned step = (now - blend_started) / BLEND_STEP_MS;
    blend_step = step < BLEND_STEPS ? step : BLEND_STEPS;
    if (!wheel_power && blend_step == BLEND_STEPS) { park_approach(); return; }
    int gain = (int)smoothstep_q10((blend_step*SMOOTHSTEP_STEPS + BLEND_STEPS/2)/BLEND_STEPS);
    int left = start_left + (goal_left-start_left)*gain/SMOOTHSTEP_ONE;
    int right = start_right + (goal_right-start_right)*gain/SMOOTHSTEP_ONE;
    if (left == left_out && right == right_out) return;
    record_turn_output();
    drive_output(left,right);
    left_out = left; right_out = right;
}

static void set_motion(enum travel motion, unsigned power)
{
    if (motion == travel && power == wheel_power) return;
    if (power > TRACK_LIMIT) power = TRACK_LIMIT;
    if (travel != motion) {
        finish_turn_interval();
        if (travel == PARKED) track_torque(1);
        if (turning(motion)) { turn_elapsed = 0; turn_effort = 0; }
        if (motion == BACKWARD) ++auto_log.reverse_starts;
    }
    int p = (int)power;
    int left = motion == BACKWARD || motion == TURN_LEFT || motion == SCAN_LEFT ? -p : p;
    int right = motion == BACKWARD || motion == TURN_RIGHT || motion == SCAN_RIGHT ? -p : p;
    if (!scanning(motion)) {
        start_left = left_out; start_right = right_out;
        goal_left = left; goal_right = right;
        blend_step = 0;
        blend_started = MILLIS;
        last_normal = motion; sweep_side = 0;
    }
    if (travel != motion) output_since = MILLIS;
    travel = motion;
    wheel_power = power;
    motion_started = MILLIS;
}

static void service_auto_camera(void)
{
    (void)read_buttons();
    if (travel == PARKED) return;
    unsigned now = MILLIS;
    if (now - last_fresh_ms >= FRAME_STALE_MS) interrupt_approach();
    else if (scanning(travel) && now - motion_started >= auto_log.recovery_ms) park_approach();
}

/* Send ordinary wheel updates before the next camera request. While receiving
 * a block, keep the CPU available for UART RX and urgent stop checks. */
static void service_camera_idle(void)
{
    service_auto_camera();
    if (travel == PARKED) return;
    if (!scanning(travel)) { update_drive_blend(MILLIS); return; }
    unsigned elapsed = MILLIS - motion_started;
    if (elapsed >= auto_log.recovery_ms) { park_approach(); return; }
    unsigned remaining = auto_log.recovery_ms - elapsed;
    unsigned edge = elapsed < remaining ? elapsed : remaining;
    unsigned step = edge >= pulse_ramp_ms ? SMOOTHSTEP_STEPS : edge*SMOOTHSTEP_STEPS/pulse_ramp_ms;
    if (step == blend_step) return;
    blend_step = step;
    int p = (wheel_power*smoothstep_q10(step) + SMOOTHSTEP_ONE/2) / SMOOTHSTEP_ONE;
    drive_output(travel==SCAN_LEFT ? -p : p, travel==SCAN_RIGHT ? -p : p);
}

static unsigned difference(unsigned a, unsigned b) { return a>b ? a-b : b-a; }

static void select_algorithm(unsigned algorithm)
{
    for (unsigned attempt=0; attempt<VISION_ATTEMPTS; ++attempt)
        if (husky_set_algorithm(algorithm)) return;
    auto_fault(F_CAMERA);
}

static int auto_observe(enum husky_selection selection, struct husky_block *box)
{
    unsigned errors = 0;
    for (;;) {
        int n = husky_read_tags(selection, tag_mask, auto_log.class_id, box);
        if (n == MODEL_PENDING) {
            interrupt_approach();
            errors = 0;
            continue;
        }
        if (n == FOUND_BLOCK && selection != SUPPORTED_CLASS) {
            if (box->x >= 320 || box->y >= 240 || !box->width || box->width > 320 || !box->height) {
                n = CAMERA_ERROR;
            } else if (box->height > 240) {
                /* A decoded oversized box cannot confirm pickup or justify a blind search. */
                interrupt_approach();
                return OVERSIZED_BOX;
            }
        }
        if (n >= 0) return n;
        interrupt_approach();
        if (++errors >= VISION_ATTEMPTS) auto_fault(F_CAMERA);
    }
}

static void show_reference(const struct pickup_box *ref)
{
    auto_log.reference_x=ref->x; auto_log.reference_y=ref->y;
    auto_log.reference_width=ref->width;
}

/* A repeated camera poll may report the same 16-bit frame number. Keep the
 * cursor across windows and turns, including when the current frame has no vote. */
static int next_tag_frame(struct husky_block *box, unsigned *last)
{
    for (;;) {
        int found = auto_observe(UNIQUE_TAG, box);
        if (box->frame_number != *last) {
            auto_log.frame = *last = box->frame_number;
            if (found == FOUND_BLOCK) {
                auto_log.x = box->x; auto_log.y = box->y;
                auto_log.width = box->width; auto_log.height = box->height;
            }
            last_fresh_ms = MILLIS;
            return found;
        }
    }
}

/* Sort the valid samples in place. Round half-pixel medians up. */
static unsigned median_px(uint16_t values[], unsigned count)
{
    for (unsigned i=1; i<count; ++i) {
        uint16_t value = values[i];
        unsigned j = i;
        while (j && values[j-1] > value) {
            values[j] = values[j-1];
            --j;
        }
        values[j] = value;
    }
    return (values[(count-1)/2] + values[count/2] + 1u) / 2u;
}

static void teach_reference(struct pickup_box *ref)
{
    uint16_t xs[TEACH_WINDOW], ys[TEACH_WINDOW], widths[TEACH_WINDOW];
    unsigned last = ~0u;
    auto_log.teach_window = TEACH_WINDOW;
    for (unsigned attempt=1; attempt<=VISION_ATTEMPTS; ++attempt) {
        unsigned valid = 0;
        auto_log.teach_attempt = attempt;
        auto_log.teach_valid = auto_log.teach_samples = 0;
        for (unsigned i=0; i<TEACH_WINDOW; ++i) {
            struct husky_block b;
            if (next_tag_frame(&b, &last) == FOUND_BLOCK) {
                xs[valid] = (uint16_t)b.x;
                ys[valid] = (uint16_t)b.y;
                widths[valid] = (uint16_t)b.width;
                auto_log.teach_valid = ++valid;
            }
            auto_log.teach_samples = i+1;
        }
        if (valid < TEACH_MIN_VALID) continue;
        struct pickup_box measured = {median_px(xs, valid), median_px(ys, valid), median_px(widths, valid)};
        service_auto_camera();
        *ref = measured;
        show_reference(ref);
        return;
    }
    auto_fault(F_TEACH_VOTES);
}

/* Pinhole ray atan((x-cx)/fx). Interpolate atan(k/16), in hundredths of a degree. */
static int ray_cdeg(unsigned x)
{
    /* Camera parser bounds X to 0..319. The largest ray uses knots 10 and 11. */
    static const uint16_t angles[] = {0,358,713,1062,1404,1735,2056,2363,2657,
                                     2936,3201,3451};
    _Static_assert(CAMERA_CENTER_X == 160 && CAMERA_FX_PX * 11 > 160 * 16, "ray LUT range");
    unsigned d = difference(x, CAMERA_CENTER_X);
    unsigned ratio = d*4096/CAMERA_FX_PX;
    unsigned i = ratio >> 8;
    int angle = angles[i];
    angle += ((angles[i+1]-angles[i])*(ratio & 255u)+128u)/256u;
    return x < CAMERA_CENTER_X ? -angle : angle;
}

static enum bearing direction_of(unsigned x, const struct pickup_box *ref, int center_top,
                                 unsigned width, int aligned)
{
    if (center_top) {
        if (difference(x,CAMERA_CENTER_X) <= TOP_CENTER_BAND) return ON_TARGET;
        return x < CAMERA_CENTER_X ? LEFT_OF_TARGET : RIGHT_OF_TARGET;
    }
    int angle = ray_cdeg(x) - ray_cdeg(ref->x);
    unsigned pct = width*100u/ref->width;
    unsigned slack = !aligned || pct >= 100 ? 0 : 100-(pct<WIDE_UNTIL_PERCENT ? WIDE_UNTIL_PERCENT : pct);
    unsigned band = X_BAND + FAR_X_EXTRA*slack/(100-WIDE_UNTIL_PERCENT);
    int angle_band = ANGLE_BAND_CDEG + FAR_ANGLE_EXTRA*slack/(100-WIDE_UNTIL_PERCENT);
    if (difference(x,ref->x) <= band && angle >= -angle_band && angle <= angle_band)
        return ON_TARGET;
    return x < ref->x ? LEFT_OF_TARGET : RIGHT_OF_TARGET;
}

/* Error is the remaining pixel distance outside the tolerance band. */
static unsigned scaled_power(unsigned error, unsigned full_error, unsigned low, unsigned high)
{
    if (error >= full_error) return high;
    return low + (high-low)*error/full_error;
}

static void start_recovery(enum travel motion, unsigned power, unsigned duration, unsigned ramp)
{
    auto_log.recovery_ms = duration;
    auto_log.recovery_power = power;
    auto_log.last_nudge = motion == SCAN_FORWARD ? 3 : motion == SCAN_RIGHT ? 2 : 1;
    ++auto_log.nudges;
    pulse_ramp_ms = ramp;
    blend_step = 0;
    set_motion(motion, power);
}

static void recover_view(void)
{
    if (travel != PARKED || last_normal == PARKED) return;
    if (auto_log.loss_stage == STEP_PENDING) {
        auto_log.loss_stage = STEP_ISSUED;
        start_recovery(SCAN_FORWARD,TRACK_LIMIT,STEP_FORWARD_MS,STEP_RAMP_MS);
        return;
    }
    unsigned reference = auto_log.turn_power, equivalent;
    int right;
    if (last_turn != PARKED && reference) {
        if (auto_log.loss_stage == STEP_ISSUED) auto_log.loss_stage = WITH_TURN;
        if (auto_log.loss_stage == SEARCH_NEW) auto_log.loss_stage = AGAINST_TURN;
        right = (last_turn == TURN_RIGHT) == (auto_log.loss_stage == WITH_TURN);
        unsigned ms = auto_log.last_turn_ms;
        /* At half the reference effort, double the 30% rectangular duration.
         * The two symmetric S ramps together contribute one ramp of effort. */
        equivalent = (ms/100u)*(2*RECOVERY_PERCENT) + ((ms%100u)*(2*RECOVERY_PERCENT)+50)/100;
    } else {
        reference = SCAN_POWER;
        right = sweep_side < 0;
        equivalent = sweep_side ? 4*SCAN_HALF_MS : 2*SCAN_HALF_MS;
        sweep_side = right ? 1 : -1;
    }
    if (equivalent < TRACK_STEP_MS) equivalent = TRACK_STEP_MS;
    unsigned ramp = equivalent < TRACK_RAMP_STEPS*TRACK_STEP_MS ? equivalent : TRACK_RAMP_STEPS*TRACK_STEP_MS;
    start_recovery(right ? SCAN_RIGHT : SCAN_LEFT,(reference+1)/2,equivalent+ramp,ramp);
}

static void brake_at_goal(unsigned *last)
{
    ++auto_log.goal_stops;
    /* Down to zero on the same S curve. Never steer from pre-braking votes. */
    set_motion(travel,0);
    while (travel != PARKED) {
        struct husky_block b;
        if (next_tag_frame(&b,last) != FOUND_BLOCK) park_approach();
    }
}

static unsigned follow_batches(const struct pickup_box *ref)
{
    unsigned last = ~0u, reached = 0;
    unsigned saved_votes=0, saved_x=0, saved_width=0, arrival_sets=0;
    int aligned=0;
    enum travel checked = PARKED;
    int center_top = 0;
    for (;;) {
        unsigned valid=0, sum_x=0, sum_w=0, pickup=0;
        uint16_t pickup_y[FOLLOW_WINDOW];
        int ambiguous=0, at_pickup=0, width_side=0, stopped_at_goal=0;
        int rejected=0, last_ambiguous=0;
        enum bearing latest=NO_BEARING;
        struct husky_block b;
        auto_log.samples = auto_log.valid = auto_log.moving_frames = 0;
        auto_log.window_size = FOLLOW_WINDOW;
        for (unsigned d=0; d<3; ++d) auto_log.directions[d]=0;
        for (unsigned i=0; i<FOLLOW_WINDOW; ++i) {
            int moving = travel != PARKED;
            int result = next_tag_frame(&b,&last);
            if (moving) ++auto_log.moving_frames;
            auto_log.samples = i+1;
            if (result != FOUND_BLOCK) {
                reached=0; at_pickup=0;
                last_ambiguous = result == MULTIPLE_BLOCKS;
                if (result == OVERSIZED_BOX) {
                    saved_votes=saved_x=saved_width=arrival_sets=0;
                    rejected=1;
                    break;
                }
                if (result == MULTIPLE_BLOCKS) {
                    ambiguous=1;
                    interrupt_approach();
                    auto_log.opposite_sets=0;
                }
                if (!scanning(travel) && MILLIS-auto_log.seen_ms >= FRAME_STALE_MS &&
                    MILLIS-motion_started >= FRAME_STALE_MS) park_approach();
                if (center_top) park_approach();
                else if (!ambiguous && !valid && (auto_log.loss_stage==STEP_PENDING || auto_log.loss_stage==STEP_ISSUED))
                    recover_view();
                latest = NO_BEARING;
                continue;
            }
            if (b.id != auto_log.class_id) {
                park_approach();
                return b.id;
            }
            last_ambiguous=0;
            latest = direction_of(b.x,ref,center_top,b.width,aligned);
            ++auto_log.directions[latest];
            auto_log.valid = ++valid;
            sum_x += b.x;
            sum_w += b.width;
            auto_log.seen_frame=b.frame_number; auto_log.seen_ms=last_fresh_ms;
            auto_log.seen_x=b.x; auto_log.seen_width=b.width;
            width_side = b.width < ref->width ? -1 : b.width > ref->width + WIDTH_BAND;
            at_pickup = direction_of(b.x,ref,center_top,b.width,0) == ON_TARGET && !width_side;
            if (at_pickup) pickup_y[pickup++] = b.y;

            if (scanning(travel)) park_approach();
            auto_log.loss_stage=SEARCH_NEW;
            auto_log.opposite_sets=0;
            if (travel!=checked) { checked=travel; reached=0; }
            int crossed = (travel==TURN_LEFT && latest!=LEFT_OF_TARGET) ||
                          (travel==TURN_RIGHT && latest!=RIGHT_OF_TARGET) ||
                          (travel==FORWARD && width_side>=0) || (travel==BACKWARD && width_side<=0);
            reached = crossed ? reached+1 : 0;
            if (reached >= GOAL_CONFIRM) {
                brake_at_goal(&last);
                reached=0; stopped_at_goal=1;
                break;
            }
        }
        if (rejected || stopped_at_goal) {
            saved_votes=saved_x=saved_width=arrival_sets=0;
            continue;
        }
        if (valid) {
            valid+=saved_votes; sum_x+=saved_x; sum_w+=saved_width;
        }
        saved_votes=saved_x=saved_width=0;
        auto_log.mean_x = valid ? (sum_x+valid/2)/valid : 0;
        auto_log.mean_width = valid ? (sum_w+valid/2)/valid : 0;
        if (valid < MIN_FOLLOW_VOTES) {
            arrival_sets=0;
            if (valid) {
                saved_votes=valid; saved_x=sum_x; saved_width=sum_w;
                park_approach();
            } else if (ambiguous || center_top) park_approach();
            else {
                if (auto_log.loss_stage==AGAINST_TURN && auto_log.opposite_sets<OPPOSITE_SETS)
                    ++auto_log.opposite_sets;
                if (auto_log.loss_stage==AGAINST_TURN && auto_log.opposite_sets==OPPOSITE_SETS) {
                    auto_log.loss_stage=STEP_PENDING;
                    /* Start the down-ramp now, even after a very long reference
                     * turn. Match the current height on the symmetric S curve. */
                    if (scanning(travel)) {
                        unsigned elapsed=MILLIS-motion_started;
                        unsigned tail=elapsed<pulse_ramp_ms ? elapsed : pulse_ramp_ms;
                        if (elapsed<auto_log.recovery_ms && tail<auto_log.recovery_ms-elapsed)
                            auto_log.recovery_ms=elapsed+tail;
                    }
                }
                recover_view();
            }
            continue;
        }
        if (last_ambiguous) { park_approach(); arrival_sets=0; continue; }
        enum bearing mean = direction_of(auto_log.mean_x,ref,center_top,auto_log.mean_width,aligned);
        if (mean != ON_TARGET) {
            arrival_sets=0;
            unsigned aim = center_top ? CAMERA_CENTER_X : ref->x;
            int dx=(int)auto_log.mean_x-(int)aim;
            unsigned offset=difference(auto_log.mean_x,aim);
            unsigned error=offset>X_BAND ? offset-X_BAND : 0;
            auto_log.last_turn_dx=dx;
            auto_log.last_turn_cdeg=ray_cdeg(auto_log.mean_x)-ray_cdeg(aim);
            set_motion(mean==LEFT_OF_TARGET ? TURN_LEFT : TURN_RIGHT,
                       center_top ? MIN_TURN : scaled_power(error,FULL_TURN_ERROR,MIN_TURN,TURN_LIMIT));
            continue;
        }
        aligned=1;
        unsigned w=auto_log.mean_width;
        int far=w<ref->width, near=w>ref->width+WIDTH_BAND;
        if (far || near) {
            arrival_sets=0;
            unsigned error=difference(w,ref->width);
            set_motion(far ? FORWARD : BACKWARD,scaled_power(far ? error : error-WIDTH_BAND,FULL_DRIVE_ERROR,
                       MIN_DRIVE,far ? TRACK_LIMIT : REVERSE_LIMIT));
            continue;
        }
        park_approach();
        if (!auto_log.moving_frames && at_pickup && pickup>=PICK_VOTES && !ambiguous) {
            if (++arrival_sets>=PICK_WINDOWS) {
                auto_log.pickup_median_y = median_px(pickup_y, pickup);
                /* Reconfirm the same tag and width against the optical center
                 * only for a lying can. Keep the ID's taught X intact. */
                int lying = auto_log.pickup_median_y > FRAME_CENTER_Y;
                if (lying != center_top) {
                    center_top = lying;
                    auto_log.reference_x = lying ? CAMERA_CENTER_X : ref->x;
                    arrival_sets = 0;
                    continue;
                }
                return 0;
            }
        } else arrival_sets=0;

    }
}

enum { PATROL_POWER = 150, PATROL_WINDOW = 30, PATROL_MIN_VOTES = 10 };
_Static_assert(PATROL_MIN_VOTES > 0 && PATROL_MIN_VOTES <= PATROL_WINDOW,
               "Invalid patrol vote threshold");

/* Timed travel. Calibrate each approach on the operating floor. */
enum { DROP_PIVOT_MS = 5000, DROP_TRAVEL_MS = 5000, GRIP_CREEP_POWER = 150,
       SIDE_CREEP_MS = 2300, TOP_CREEP_MS = 4700 };
static void pickup_drive(unsigned stage, unsigned duration)
{
    int straight = stage != A_DROP_RIGHT && stage != A_REJOIN;
    auto_log.state = stage;
    track_torque(1);
    unsigned started = MILLIS;
    int last = -1;
    for (;;) {
        (void)read_buttons();
        unsigned elapsed = MILLIS - started;
        if (elapsed >= duration) break;
        unsigned edge = elapsed;
        if (straight && duration - elapsed - 1 < edge) edge = duration - elapsed - 1;
        unsigned step = 1 + edge / TRACK_STEP_MS;
        int power = track_ramp_output(step < TRACK_RAMP_STEPS ? step : TRACK_RAMP_STEPS);
        if (straight && power > GRIP_CREEP_POWER) power = GRIP_CREEP_POWER;
        if (power != last) {
            int left = stage == A_REJOIN || stage == A_DROP_BACK ? -power : power;
            drive_output(left, straight ? left : -left);
            last = power;
        }
    }
    drive_output(0, 0);
    track_torque(0);
    dwell(SETTLE_MS);
}
static unsigned run_auto(unsigned command)
{
    struct husky_block box;
    unsigned last = ~0u;
    unsigned teach_id = command >= AUTO_TEACH && command <= AUTO_TEACH_3 ? command-AUTO_TEACH+1 : 0;
    auto_active = 1;
    travel = last_normal = last_turn = PARKED;
    wheel_power = turn_elapsed = sweep_side = 0;
    left_out = right_out = 0;
    turn_effort = 0;
    auto_log.mean_x = auto_log.mean_width = auto_log.valid = auto_log.moving_frames = 0;
    auto_log.turn_power = auto_log.recovery_ms = auto_log.recovery_power = 0;
    auto_log.loss_stage=auto_log.opposite_sets=auto_log.goal_stops=0;
    auto_log.state = A_SEARCH; auto_log.fault = 0; auto_log.class_id = 0;
    auto_log.frame = 0;
    auto_log.window_size = auto_log.samples = 0;
    auto_log.last_turn_dx = 0;
    auto_log.last_turn_ms = 0;
    auto_log.last_turn_cdeg = 0;
    auto_log.teach_attempt = auto_log.class_attempt = auto_log.reverse_starts = 0;
    auto_log.replay = auto_log.seen_ms = auto_log.seen_frame = 0;
    auto_log.seen_x = auto_log.seen_width = auto_log.nudges = auto_log.last_nudge = 0;
    auto_log.teach_window = auto_log.teach_samples = auto_log.teach_valid = 0;
    for (unsigned d=0; d<3; ++d) auto_log.directions[d] = 0;
    auto_log.x = auto_log.y = auto_log.width = auto_log.height = 0;
    auto_log.reference_x = auto_log.reference_y = auto_log.reference_width = 0;
    LEDS = MOVING;
    select_algorithm(ALGORITHM_TAG);
    if (teach_id) {
        struct pickup_box *ref = &pickup_reference[teach_id-1];
        auto_log.class_id = teach_id;
        tag_mask = 1u << teach_id;
        unsigned polls = 0;
        while (auto_observe(TAG_CANDIDATE, &box) != FOUND_BLOCK) {
            if (++polls >= TEACH_WINDOW) auto_fault(F_TEACH_VOTES);
        }
        if (!box.id) {
            if (difference(box.x,160)>20 || difference(box.y,120)>20 ||
                !husky_send(REQUEST_LEARN,2,teach_id)) auto_fault(F_TEACH_VOTES);
            unsigned attempt;
            dwell(200);
            for (attempt=0; attempt<TEACH_WINDOW; ++attempt)
                if (auto_observe(TAG_CANDIDATE,&box)==FOUND_BLOCK && box.id==teach_id) break;
            if (attempt==TEACH_WINDOW) auto_fault(F_TEACH_VOTES);
            ref->width=0; /* Replacing a marker invalidates its old calibration. */
            auto_log.state=A_REGISTERED;
        } else {
            teach_reference(ref);
            auto_log.state=A_TEACH;
        }
    } else {
        tag_mask = 0x0e;
        if (!(pickup_reference[0].width || pickup_reference[1].width || pickup_reference[2].width)) auto_fault(F_CALIBRATION);
        int patrol=command==AUTO_PICK;
        unsigned id = 0;
        if (patrol) {
            auto_log.state=A_PATROL;
            auto_log.window_size=PATROL_WINDOW;
            /* One vote per new frame, even with multiple boxes. Keep the
             * widest tag from the last hit if frame 30 is empty. */
            do {
                auto_log.samples=auto_log.valid=0;
                for (unsigned i=0; i<PATROL_WINDOW; ++i) {
                    int n=next_tag_frame(&box,&last);
                    if (n==FOUND_BLOCK) {
                        id=box.id;
                        ++auto_log.valid;
                    } else if (n==NO_BLOCK) set_motion(FORWARD,PATROL_POWER);
                    else park_approach();
                    auto_log.samples=i+1;
                }
            } while (auto_log.valid < PATROL_MIN_VOTES);
        } else {
            /* P remains stationary until its first detection. */
            while (next_tag_frame(&box,&last)!=FOUND_BLOCK) {}
            id=box.id;
        }
        park_approach();
        dwell(SETTLE_MS);
        do {
            auto_log.class_id = id;
            struct pickup_box *ref = &pickup_reference[id-1];
            show_reference(ref);
            if (!ref->width) auto_fault(F_CALIBRATION);
            last_normal = last_turn = PARKED;
            auto_log.loss_stage = SEARCH_NEW;
            auto_log.opposite_sets = 0;
            last_fresh_ms = MILLIS;
            auto_log.state = A_FOLLOW;
            id = follow_batches(ref);
        } while (id);
        if (patrol) {
            auto_log.state=A_PICK;
            return AUTO_PICK;
        }
        auto_log.state=A_PREVIEW;
    }
    auto_active = 0;
    LEDS = READY;
    return 0;
}
