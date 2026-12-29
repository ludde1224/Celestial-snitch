#include "head.h"
#include "params.h"
#include "planner.h"
#include "store.h"
#include "tmc2209.h"
#include <math.h>
#include <string.h>

#define SENS_MS 20
#define SENS_LOST_MS 200
#define TMC_ON_MS 100
#define TMC_OFF_MS 1000
#define SETTLE_MS 200     // coils on before moving, and after a move
#define SETTLE_DEG 0.3f   // smaller errors are left alone
#define RANGE_SLACK 5.0f  // how far outside the limits a reading may be
#define SLIP_CLEAR_DEG 2.0f
#define MAGNET_FOUND 0x20 // AS5600 STATUS bit MD
#define DRV_FATAL 0x3e    // overtemperature and short circuit bits
#define GSTAT_RESET 7

axis_t head_axis[AXES];
static bool flipped, log_moving;
static trend_t trend;
static uint32_t t_sens, t_tmc[AXES];

static float spd(int i) { return 200.0f * MICROSTEPS * PA(i, GEAR) * PA(i, DRIVE) / 360; }
static int32_t to_steps(int i, float deg) { return (int32_t)lroundf(deg * spd(i)); }
float head_pos(int i) { return motion_pos(&head_axis[i].m) / spd(i); }

static void apply_limits(int i) {
    motion_limits(&head_axis[i].m, to_steps(i, PA(i, MIN)), to_steps(i, PA(i, MAX)));
}

static void coils(int i, bool on) {
    axis_t *a = &head_axis[i];
    hal_enable(i, on);
    if (on && !a->on) a->t_on = a->t_still = a->t_agree = hal_ms();
    a->on = on;
}

static void fault(int i, uint8_t bit) {
    head_axis[i].faults |= bit;
    for (int j = 0; j < AXES; j++) head_stop(j);
    // A blocked or confused motor should not keep pushing.
    if (bit != FAULT_RANGE) {
        motion_halt(&head_axis[i].m);
        coils(i, false);
    }
}

// Sensor angle in axis degrees, using the position nearest to `near`.
static float unwrap(int i, float near) {
    float s = head_axis[i].sens;
    return s + 360 * roundf((near - s) / 360);
}

// Where the axis really is: by sensor if there is one, else by step count.
static float actual(int i) {
    axis_t *a = &head_axis[i];
    float p = head_pos(i);
    return PA(i, SENS_ON) && a->ref && a->sens_ok ? unwrap(i, p) : p;
}

static void find_position(int i) {
    axis_t *a = &head_axis[i];
    float s = wrap360(a->sens), lo = PA(i, MIN) - RANGE_SLACK, hi = PA(i, MAX) + RANGE_SLACK;
    float hit[2];
    int n = 0;
    for (int k = -2; k <= 1; k++) {
        float d = s + 360 * k;
        if (d >= lo && d <= hi && n < 2) hit[n++] = d;
    }
    if (n == 0) return;
    if (n == 2) {
        float was;
        if (!store_parked(&was)) return;
        if (fabsf(hit[1] - was) < fabsf(hit[0] - was)) hit[0] = hit[1];
        if (fabsf(hit[0] - was) > 20) return;
    }
    motion_setpos(&a->m, to_steps(i, hit[0]));
    a->goal = hit[0];
    a->ref = true;
}

static void poll_sensor(int i, uint32_t now) {
    axis_t *a = &head_axis[i];
    uint16_t raw = 0;
    uint8_t st = 0;
    bool ok = hal_as5600(i, &raw, &st) && (st & MAGNET_FOUND);
    a->sens_status = st;
    if (ok) {
        float d = raw * (360.0f / 4096);
        if (PA(i, SENS_INV)) d = -d;
        a->sens_raw = raw;
        a->sens = d - PA(i, SENS_ZERO);
        a->t_sens = now;
        a->sens_ok = true;
    } else if (now - a->t_sens > SENS_LOST_MS) {
        a->sens_ok = false;
        if (a->on) fault(i, FAULT_SENSOR);
    }
    if (a->sens_ok && !a->ref && PA(i, CAL)) find_position(i);
}

static void poll_driver(int i) {
    axis_t *a = &head_axis[i];
    uint32_t gstat, st;
    if (!a->configured) {
        a->configured = tmc_setup(i, PA(i, MA), &a->node);
        a->tmc_misses = 0;
        return;
    }
    if (!hal_tmc_read(i, a->node, TMC_GSTAT, &gstat) ||
        !hal_tmc_read(i, a->node, TMC_DRV_STATUS, &st)) {
        if (++a->tmc_misses < 3) return;
        gstat = GSTAT_RESET;
        st = 0;
    } else {
        a->tmc_misses = 0;
        a->drv_status = st;
    }
    // A driver that lost motor power has also lost its current limit.
    if ((gstat & GSTAT_RESET) || (st & DRV_FATAL)) {
        a->configured = false;
        if (a->on) fault(i, FAULT_DRIVER);
    }
}

const char *head_not_ready(int i) {
    axis_t *a = &head_axis[i];
    if (a->faults & FAULT_SENSOR) return "fault: sensor lost, use !CLEAR";
    if (a->faults & FAULT_STALL) return "fault: motor and sensor disagree, use !CLEAR";
    if (a->faults & FAULT_DRIVER) return "fault: driver, use !CLEAR";
    if (a->faults & FAULT_RANGE) return "fault: outside limits, use !CLEAR";
    if (!a->configured) return "driver not found, is motor power on?";
    if (PA(i, SENS_ON) && !a->sens_ok) return "no angle sensor or magnet";
    if (PA(i, SENS_ON) && !PA(i, CAL)) return "not calibrated, use !CAL";
    if (!a->ref) return !PA(i, SENS_ON) ? "position unknown, use !CAL"
                      : i == AZ ? "near an azimuth end, use !SIDE - or !SIDE +"
                                : "sensor reads outside the limits";
    return NULL;
}

static bool ready(void) { return !head_not_ready(AZ) && !head_not_ready(EL); }

static void send_goal(int i) {
    axis_t *a = &head_axis[i];
    float v = fminf(a->speed * spd(i), 0.9f * TICK_HZ); // one step a tick at most
    motion_go(&a->m, to_steps(i, a->goal), v, PA(i, AMAX) * spd(i));
    a->follow = true;
}

static void set_goal(int i, float deg, float speed) {
    head_axis[i].goal = fminf(fmaxf(deg, PA(i, MIN)), PA(i, MAX));
    head_axis[i].speed = speed;
    head_axis[i].want_move = true;
}

bool head_point(float heading, float elevation) {
    pose_t p;
    float sweep = trend_update(&trend, hal_ms(), heading, elevation);
    if (!ready() || !plan(head_pos(AZ), head_pos(EL), heading, elevation, sweep, &p)) return false;
    flipped = p.flipped;
    set_goal(AZ, p.az, PA(AZ, VMAX));
    set_goal(EL, p.el, PA(EL, VMAX));
    return true;
}

bool head_jog(int i, int dir, float speed) {
    if (!ready()) return false;
    set_goal(i, dir < 0 ? PA(i, MIN) : PA(i, MAX), fminf(speed, PA(i, VMAX)));
    return true;
}

bool head_park(void) {
    if (!ready()) return false;
    flipped = false;
    set_goal(AZ, 0, PA(AZ, VMAX));
    set_goal(EL, PG(PARK_EL), PA(EL, VMAX));
    return true;
}

void head_stop(int i) {
    axis_t *a = &head_axis[i];
    a->want_move = a->follow = false;
    if (motion_moving(&a->m)) motion_halt(&a->m);
}

static void release_axis(int i) {
    if (head_axis[i].on) coils(i, false);
}

// Notes in flash that the head is parked, so a later start knows the side.
static void log_parked(void) {
    if (!log_moving || !head_axis[AZ].ref) return;
    store_log(true, actual(AZ));
    log_moving = false;
}

bool head_still(void) {
    for (int i = 0; i < AXES; i++)
        if (head_axis[i].on || motion_moving(&head_axis[i].m)) return false;
    return true;
}

void head_release(void) {
    if (motion_moving(&head_axis[AZ].m) || motion_moving(&head_axis[EL].m)) return;
    for (int i = 0; i < AXES; i++) {
        head_axis[i].want_move = false;
        release_axis(i);
    }
    log_parked();
}

void head_clear(void) {
    for (int i = 0; i < AXES; i++) {
        axis_t *a = &head_axis[i];
        if (!a->faults) continue;
        a->faults = 0;
        a->configured = false; // set the driver up again
    }
}

bool head_calibrate(int i, float deg) {
    axis_t *a = &head_axis[i];
    if (!head_still() || deg < PA(i, MIN) || deg > PA(i, MAX)) return false;
    if (PA(i, SENS_ON)) {
        if (!a->sens_ok) return false;
        params[i + P_SENS_ZERO] = wrap360(a->sens + PA(i, SENS_ZERO) - deg);
        a->sens = deg;
        params[i + P_CAL] = 1;
    }
    motion_setpos(&a->m, to_steps(i, deg));
    a->goal = deg;
    a->ref = true;
    if (i == AZ) store_log(true, deg);
    return true;
}

bool head_side(int sign) {
    axis_t *a = &head_axis[AZ];
    if (a->ref || !a->sens_ok || !PA(AZ, CAL)) return false;
    float d = wrap360(a->sens);
    if (sign < 0) d -= 360;
    if (d < PA(AZ, MIN) - RANGE_SLACK || d > PA(AZ, MAX) + RANGE_SLACK) return false;
    motion_setpos(&a->m, to_steps(AZ, d));
    a->goal = d;
    a->ref = true;
    store_log(true, d);
    return true;
}

bool head_north(float heading) {
    if (!head_still() || !head_axis[AZ].ref) return false;
    params[P_NORTH] = wrap360(heading - actual(AZ) - (actual(EL) > 90 ? 180 : 0));
    flipped = actual(EL) > 90;
    return true;
}

void head_direction(float *h, float *e) {
    unplan(actual(AZ), actual(EL), flipped, h, e);
}

void head_target(float *h, float *e) {
    axis_t *a = &head_axis[AZ], *b = &head_axis[EL];
    unplan(a->follow || a->want_move ? a->goal : actual(AZ),
           b->follow || b->want_move ? b->goal : actual(EL), flipped, h, e);
}

bool head_set_param(int p, float v) {
    if (!head_still()) return false;
    float deg[AXES] = {head_pos(AZ), head_pos(EL)};
    float old = params[p];
    if (!param_set(p, v)) return false;
    for (int i = 0; i < AXES; i++) {
        axis_t *a = &head_axis[i];
        if (old != v && (p == P_SENS_INV + i || p == P_SENS_ON + i)) {
            params[P_CAL + i] = 0;
            a->ref = a->sens_ok = false;
        }
        a->configured = false; // the current limit may have changed
        t_tmc[i] = hal_ms() - TMC_OFF_MS;
        apply_limits(i);
        motion_setpos(&a->m, to_steps(i, deg[i]));
    }
    return true;
}

int head_status(void) {
    bool moving = false, on = false;
    for (int i = 0; i < AXES; i++) {
        if (head_axis[i].faults) return 8;
        moving |= head_axis[i].want_move || motion_moving(&head_axis[i].m);
        on |= head_axis[i].on;
    }
    return moving ? 2 : on ? 4 : 1;
}

int head_errors(void) {
    int e = 0;
    for (int i = 0; i < AXES; i++) {
        if (head_axis[i].faults & FAULT_SENSOR) e |= 1;
        if (head_axis[i].faults & (FAULT_STALL | FAULT_DRIVER)) e |= 2;
        if (head_axis[i].faults & FAULT_RANGE || !head_axis[i].ref) e |= 4;
    }
    return e;
}

// Compares motor and sensor. Small differences are corrected once the axis
// has settled. Large ones, or corrections that never move the sensor, mean
// that something is blocked.
static void check_axis(int i, uint32_t now) {
    axis_t *a = &head_axis[i];
    if (!a->on || !a->sens_ok || !PA(i, SENS_ON)) return;
    float pos = head_pos(i), s = unwrap(i, pos), err = s - pos;

    if (s < PA(i, MIN) - RANGE_SLACK || s > PA(i, MAX) + RANGE_SLACK) {
        fault(i, FAULT_RANGE);
        return;
    }
    if (fabsf(s - a->slip_from) > SLIP_CLEAR_DEG) {
        a->slip_from = s;
        a->slip = 0;
    }
    if (fabsf(err) < PG(FAULT)) a->t_agree = now;
    if (now - a->t_agree > SENS_LOST_MS || fabsf(a->slip) > PG(FAULT)) {
        fault(i, FAULT_STALL);
        return;
    }
    if (motion_moving(&a->m)) {
        a->t_still = now;
    } else if (now - a->t_still > SETTLE_MS && fabsf(err) > SETTLE_DEG && a->follow && !a->want_move) {
        a->slip += err;
        a->t_still = now;
        motion_setpos(&a->m, to_steps(i, s));
        send_goal(i);
    }
}

void head_init(void) {
    params_defaults();
    store_load_params();
    memset(head_axis, 0, sizeof head_axis);
    flipped = log_moving = false;
    trend = (trend_t){0};
    t_sens = hal_ms();
    for (int i = 0; i < AXES; i++) {
        hal_enable(i, false);
        motion_init(&head_axis[i].m);
        head_axis[i].t_sens = t_tmc[i] = hal_ms();
        apply_limits(i);
    }
}

void head_tick(void) {
    uint32_t now = hal_ms();
    bool sensed = now - t_sens >= SENS_MS;
    if (sensed) t_sens = now;
    for (int i = 0; i < AXES; i++) {
        axis_t *a = &head_axis[i];
        if (sensed && PA(i, SENS_ON)) {
            poll_sensor(i, now);
            check_axis(i, now);
        }
        if (now - t_tmc[i] >= (a->on ? TMC_ON_MS : TMC_OFF_MS)) {
            t_tmc[i] = now;
            poll_driver(i);
        }
        if (motion_moving(&a->m) || a->want_move) a->t_still = now;
    }

    if (head_axis[AZ].want_move || head_axis[EL].want_move) {
        if (!ready()) {
            for (int i = 0; i < AXES; i++) head_axis[i].want_move = false;
            return;
        }
        if (!log_moving && head_still()) {
            store_log(false, head_pos(AZ));
            log_moving = true;
        }
        // After a fault the step counter may still be running down.
        for (int i = 0; i < AXES; i++)
            if (!head_axis[i].on && motion_moving(&head_axis[i].m)) return;
        // The driver may have lost power, and its current limit, since the
        // last poll. Look again right before switching a motor on.
        for (int i = 0; i < AXES; i++)
            if (!head_axis[i].on) poll_driver(i);
        if (!ready()) return;
        bool settled = true;
        for (int i = 0; i < AXES; i++) {
            axis_t *a = &head_axis[i];
            if (!a->on) {
                if (PA(i, SENS_ON)) {
                    float s = unwrap(i, head_pos(i));
                    motion_setpos(&a->m, to_steps(i, s));
                    a->slip_from = s;
                    if (!a->want_move) a->goal = s;
                }
                a->slip = 0;
                apply_limits(i);
                coils(i, true);
            }
            if (now - a->t_on < SETTLE_MS) settled = false;
        }
        for (int i = 0; i < AXES; i++)
            if (settled && head_axis[i].want_move) {
                head_axis[i].want_move = false;
                send_goal(i);
            }
    } else if (PG(RELEASE) > 0) {
        bool idle = true, on = false;
        for (int i = 0; i < AXES; i++) {
            on |= head_axis[i].on;
            if (now - head_axis[i].t_still < PG(RELEASE) * 1000) idle = false;
        }
        if (on && idle) head_release();
    }
}
