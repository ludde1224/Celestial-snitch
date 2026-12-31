#include "can_frames.h"
#include "head.h"
#include "params.h"
#include "planner.h"
#include "sim.h"
#include "store.h"
#include "tmc2209.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failed;
#define CHECK(x) \
    do { if (!(x)) { failed++; printf("FAIL %s:%d  %s\n", __func__, __LINE__, #x); } } while (0)
#define NEAR(a, b, tol) \
    do { double x_ = (a), y_ = (b); if (!(fabs(x_ - y_) <= (tol))) { failed++; \
        printf("FAIL %s:%d  %s = %g, expected %g\n", __func__, __LINE__, #a, x_, y_); } } while (0)

static bool ok(const char *cmd) { return !strncmp(sim_cmd(cmd), "OK", 2); }

static void ready_at(double az, double el) {
    sim_reset();
    sim_axis[AZ].offset = 123;
    sim_axis[EL].offset = 300;
    sim_place(AZ, az);
    sim_place(EL, el);
    sim_run(1500);
    char b[32];
    snprintf(b, sizeof b, "!CAL AZ %g", az);
    CHECK(ok(b));
    snprintf(b, sizeof b, "!CAL EL %g", el);
    CHECK(ok(b));
    sim_run(1500);
    CHECK(!head_not_ready(AZ) && !head_not_ready(EL));
}

static double miss(double h, double e) { // angle between antenna and direction
    double a, b, r = M_PI / 180;
    sim_pointing(&a, &b, PG(NORTH));
    double c = sin(b * r) * sin(e * r) + cos(b * r) * cos(e * r) * cos((a - h) * r);
    return acos(fmin(1, fmax(-1, c))) / r;
}

static void test_tmc(void) {
    uint8_t b[8];
    uint32_t v;
    // Worked example with a CRC computed bit by bit: read of GCONF at node 0.
    tmc_read_request(b, 0, 0);
    CHECK(b[0] == 5 && b[3] == 0x48);
    tmc_write_request(b, 0, TMC_CHOPCONF, 0x14028053);
    CHECK(b[2] == 0xec && b[3] == 0x14 && b[6] == 0x53);
    uint8_t in[8] = {5, 0xff, 6, 0x21, 0, 0, 0x40, 0};
    in[7] = tmc_crc(in, 7);
    CHECK(tmc_parse_reply(in, 6, &v) && v == 0x21000040);
    in[4] ^= 1;
    CHECK(!tmc_parse_reply(in, 6, &v));
    for (int ma = 50; ma <= 400; ma += 10) CHECK(tmc_current_ma(tmc_current_scale(ma)) <= ma);
    NEAR(tmc_current_ma(31), 979, 1);
}

static void test_store(void) {
    float az;
    sim_reset();
    CHECK(!store_load_params() && !store_parked(&az));
    for (int k = 0; k < 7; k++) {
        params[P_NORTH] = 10 * k;
        store_save_params();
        params[P_NORTH] = -1;
        CHECK(store_load_params() && params[P_NORTH] == 10 * k);
    }
    for (int k = 0; k < 200; k++) {
        store_log(true, k);
        CHECK(store_parked(&az) && az == k);
        store_log(false, k);
        CHECK(!store_parked(&az));
    }
    CHECK(store_load_params()); // the log never touches the settings
}

static void test_plan(void) {
    params_defaults(); // cable centre faces south, so headings -20 to 380
    pose_t p;
    CHECK(plan(0, 0, 180, 30, 0, &p) && p.az == 0 && p.el == 30 && !p.flipped);
    CHECK(plan(150, 20, 5, 20, 0, &p) && p.az == 185 && !p.flipped); // past north
    CHECK(plan(-150, 20, 355, 20, 0, &p) && p.az == -185 && !p.flipped);
    CHECK(plan(0, 88, 0, 88, 0, &p) && p.flipped && p.az == 0 && p.el == 92);
    params[P_FLIP] = 0;
    CHECK(plan(0, 88, 0, 88, 0, &p) && !p.flipped);
    params_defaults();
    // A pass turning right from here would hit the stop, so go over the top.
    CHECK(plan(120, 5, 300, 5, 180, &p) && p.flipped && p.az == -60 && p.el == 175);
    CHECK(plan(120, 5, 300, 5, -180, &p) && !p.flipped && p.az == 120);
    // Every direction is reachable from everywhere and reads back the same.
    for (int a = -200; a <= 200; a += 25)
        for (int h = 0; h < 360; h += 7)
            for (int e = 0; e <= 180; e += 9) {
                float hh, ee;
                CHECK(plan(a, 90, h, e, 0, &p));
                CHECK(p.az >= -200 && p.az <= 200 && p.el >= 0 && p.el <= 180);
                unplan(p.az, p.el, p.flipped, &hh, &ee);
                NEAR(remainder(hh - h, 360), 0, 0.01);
                NEAR(ee, e, 0.01);
            }
}

static void test_motion(void) {
    motion_t m;
    motion_init(&m);
    motion_limits(&m, -100000, 100000);
    motion_go(&m, 50000, 17700, 17700);
    double peak = 0, last_v = 0, jerk = 0;
    int32_t far = 0;
    int ms = 0;
    for (; ms < 20000 && motion_moving(&m); ms++) {
        motion_update(&m);
        jerk = fmax(jerk, fabs(m.v - last_v));
        last_v = m.v;
        peak = fmax(peak, fabs(m.v));
        for (int k = 0; k < 40; k++) motion_step(&m);
        if (m.pos > far) far = m.pos;
    }
    CHECK(m.pos == 50000 && far == 50000);          // arrives, no overshoot
    NEAR(peak, 17700, 20);
    CHECK(ms > 3700 && ms < 4200);                  // about 50000/17700 + 1 s
    CHECK(jerk < 400);
    // Reversing half way, then a halt, then a wall.
    motion_go(&m, -90000, 17700, 17700);
    for (int t = 0; t < 1500; t++) { motion_update(&m); for (int k = 0; k < 40; k++) motion_step(&m); }
    motion_halt(&m);
    for (int t = 0; t < 1500; t++) { motion_update(&m); for (int k = 0; k < 40; k++) motion_step(&m); }
    CHECK(!motion_moving(&m) && m.pos > -90000 && m.pos < 50000);
    motion_go(&m, 999999, 17700, 17700);
    for (int t = 0; t < 20000; t++) { motion_update(&m); for (int k = 0; k < 40; k++) motion_step(&m); }
    CHECK(m.pos == 100000 && !motion_moving(&m));
}

static void test_commands(void) {
    ready_at(0, 0);
    CHECK(!strcmp(sim_cmd("AZ"), "AZ180.0\n"));
    CHECK(!strcmp(sim_cmd("AZ EL "), "AZ180.0 EL0.0\n"));
    CHECK(!strncmp(sim_cmd("VE"), "VEGungnir", 9));
    CHECK(!strcmp(sim_cmd("GS"), "GS1\n"));
    CHECK(!*sim_cmd("AZ200.0 EL30.0"));
    sim_run(1000);
    CHECK(!strcmp(sim_cmd("GS"), "GS2\n"));
    sim_run(6000);
    CHECK(miss(200, 30) < 0.3 && !strcmp(sim_cmd("GS"), "GS4\n"));
    sim_cmd("AZ210");      // one axis at a time keeps the other
    sim_cmd("EL40");
    sim_run(5000);
    CHECK(miss(210, 40) < 0.3);
    sim_run(12000);        // motors off when idle
    CHECK(!strcmp(sim_cmd("GS"), "GS1\n") && !sim_axis[AZ].on && !sim_axis[EL].on);
    PG(FLIP) = 0;          // keep this one the long way round
    sim_cmd("AZ300 EL60");
    sim_run(3000);
    PG(FLIP) = 1;
    sim_cmd("SA SE ");     // what Hamlib sends for stop
    sim_run(1500);
    double a = sim_axis[AZ].axis;
    sim_run(3000);
    NEAR(sim_axis[AZ].axis, a, 0);
    CHECK(a > 30 && a < 100);
    sim_cmd("ML");
    sim_run(3000);
    CHECK(sim_axis[AZ].axis < a - 3 && sim_axis[AZ].axis > a - 7);
    sim_cmd("VR5000");
    sim_run(60000);
    CHECK(ok("!RELEASE"));
    NEAR(sim_axis[AZ].axis, 200, 0.3); // jogging ends at the limit
    sim_cmd("PARK");
    sim_run(30000);
    NEAR(sim_axis[AZ].axis, 0, 0.3);
    NEAR(sim_axis[EL].axis, 90, 0.3);
    const char *junk[] = {"", " ", "A", "V", "AZnan ELinf", "AZ1e99", "AZ12x", "!", "!SET", "!SET x 1",
                          "!CAL", "!CAL AZ", "!SET az.ma 900", "DN145800000 UMFM", "\x80\xff"};
    for (size_t i = 0; i < sizeof junk / sizeof *junk; i++) {
        sim_cmd(junk[i]);
        sim_run(300);
    }
    CHECK(PA(AZ, MA) == 200);
    NEAR(sim_axis[AZ].axis, 0, 0.3);
    CHECK(strlen(sim_cmd("!PARAMS")) < 4000 && strstr(sim_cmd("!PARAMS"), "park_el"));
    CHECK(strstr(sim_cmd("!STAT"), "ready"));
}

static void test_not_ready(void) {
    sim_reset();
    sim_run(1500);
    sim_cmd("AZ200 EL30"); // not calibrated: must not move
    sim_run(3000);
    CHECK(sim_axis[AZ].motor == 0 && !sim_axis[AZ].on);
    CHECK(strstr(sim_cmd("!STAT"), "not calibrated"));
    sim_axis[EL].no_driver = true; // cannot confirm the current limit
    sim_boot();
    sim_run(1500);
    ok("!CAL AZ 0"), ok("!CAL EL 0");
    sim_cmd("AZ200 EL30");
    sim_run(3000);
    CHECK(sim_axis[AZ].motor == 0 && sim_axis[EL].motor == 0);
    // Bench test with bare motors: no sensors at all.
    sim_reset();
    sim_axis[AZ].no_sensor = sim_axis[EL].no_sensor = true;
    sim_axis[EL].node = 3;
    sim_run(500);
    CHECK(ok("!SET az.sens_on 0") && ok("!SET el.sens_on 0") && ok("!CAL AZ 0") && ok("!CAL EL 0"));
    sim_run(1500);
    sim_cmd("AZ200 EL30");
    sim_run(6000);
    NEAR(sim_axis[AZ].axis, 20, 0.05);
    NEAR(sim_axis[EL].axis, 30, 0.05);
}

static void test_faults(void) {
    // A reversed tilt motor starting level leaves the range before motor and
    // sensor disagree enough. It must stop there too.
    ready_at(0, 0);
    sim_axis[EL].wrong_way = true;
    sim_cmd("AZ300 EL90");
    sim_run(6000);
    CHECK(head_axis[EL].faults & FAULT_RANGE);
    CHECK(sim_axis[EL].axis > -8 && !motion_moving(&head_axis[EL].m));
    for (int k = 0; k < 6; k++) {
        ready_at(0, k == 5 ? 45 : 0);
        int i = k & 1 ? EL : AZ;
        if (k == 5) sim_axis[EL].wrong_way = true;
        sim_cmd("AZ300 EL90");
        sim_run(3000);
        double before = sim_axis[!i].axis;
        if (k < 2) sim_axis[i].blocked = true;
        if (k == 2) sim_axis[i].no_magnet = true;
        if (k == 3) sim_power_cycle(i);
        if (k == 4) sim_axis[i].no_driver = true;
        sim_run(3000);
        CHECK(head_axis[i].faults && !sim_axis[i].on);
        CHECK(fabs(sim_axis[!i].axis - before) < 25); // the other axis stops too
        CHECK(!strcmp(sim_cmd("GS"), "GS8\n"));
        double at = sim_axis[!i].axis;
        sim_cmd("AZ100 EL10"); // refused until cleared
        sim_run(3000);
        CHECK(sim_axis[!i].axis == at);
        sim_axis[i].blocked = sim_axis[i].no_magnet = sim_axis[i].no_driver = sim_axis[i].wrong_way = false;
        sim_cmd("RESET");
        sim_run(2000);
        sim_cmd("AZ100 EL10");
        sim_run(30000);
        CHECK(miss(100, 10) < 0.5);
        CHECK(sim_axis[AZ].moved_unlimited + sim_axis[EL].moved_unlimited < 3000);
    }
    // Motor power lost and back while idle, then a command at once.
    ready_at(0, 0);
    sim_run(5);
    sim_power_cycle(AZ);
    sim_cmd("AZ200 EL20");
    sim_run(5000);
    sim_cmd("AZ200 EL20");
    sim_run(5000);
    CHECK(miss(200, 20) < 0.3 && sim_axis[AZ].moved_unlimited == 0);
    // Blocked during slow tracking, where each step alone looks harmless.
    ready_at(0, 20);
    sim_axis[EL].blocked = true;
    for (int s = 0; s < 40; s++) {
        char b[40];
        snprintf(b, sizeof b, "AZ180.0 EL%.1f", 20 + 0.5 * s);
        sim_cmd(b);
        sim_run(1000);
    }
    CHECK(head_axis[EL].faults & FAULT_STALL);
}

static void test_restart(void) {
    // Near the ends the sensor alone fits two positions.
    for (int k = 0; k < 4; k++) {
        ready_at(0, 90);
        CHECK(ok("!SAVE"));
        sim_cmd(k & 1 ? "ML" : "MR");
        sim_cmd(k & 1 ? "VL10000" : "VR10000");
        sim_run(k < 2 ? 40000 : 19000); // parked at the end, or cut off mid-move
        double end = sim_axis[AZ].axis;
        CHECK(fabs(end) > 165);
        sim_boot();
        sim_run(1500);
        if (k < 2) {
            CHECK(!head_not_ready(AZ));
            NEAR(head_pos(AZ), end, 0.3);
        } else {
            CHECK(strstr(sim_cmd("!STAT"), "!SIDE"));
            sim_cmd("AZ180 EL90");
            sim_run(2000);
            CHECK(sim_axis[AZ].axis == end); // does not guess
            CHECK(ok(k & 1 ? "!SIDE -" : "!SIDE +"));
            NEAR(head_pos(AZ), end, 0.3);
        }
        sim_cmd("AZ180 EL60");
        sim_run(30000);
        CHECK(miss(180, 60) < 0.5);
    }
    // In the middle a power cut does no harm.
    ready_at(0, 90);
    ok("!SAVE");
    sim_cmd("AZ230 EL60");
    sim_run(3000);
    sim_boot();
    sim_run(1500);
    CHECK(!head_not_ready(AZ) && !head_not_ready(EL));
    NEAR(head_pos(AZ), sim_axis[AZ].axis, 0.1);
}

static void test_calibration(void) {
    ready_at(0, 45);
    CHECK(ok("!NORTH 75") && PG(NORTH) == 75);
    sim_cmd("AZ100 EL45");
    sim_run(6000);
    CHECK(miss(100, 45) < 0.3);
    CHECK(!ok("!SET az.vmax 5")); // motors are on
    CHECK(ok("!RELEASE") && ok("!SET az.vmax 5"));
    sim_run(100);
    NEAR(head_pos(AZ), 25, 0.3);
    // Changing the ratio keeps the angle.
    CHECK(ok("!SET az.gear 100"));
    sim_run(100);
    NEAR(head_pos(AZ), 25, 0.3);
    // More steps than the step loop can make: slower, but still on target.
    CHECK(ok("!SET el.vmax 15"));
    sim_run(1500);
    sim_cmd("AZ100 EL80");
    sim_run(9000);
    CHECK(miss(100, 80) < 0.4 && ok("!RELEASE"));
    CHECK(ok("!SET az.sens_inv 1") && !PA(AZ, CAL));
    sim_run(200);
    CHECK(ok("!CAL AZ 25") && ok("!SAVE"));
    sim_run(1500);
    sim_cmd("AZ120 EL45");
    sim_run(9000);
    CHECK(miss(120, 45) < 0.4);
}

static void test_can(void) {
    ready_at(0, 0);
    can_frame_t f = {CAN_ID_POINT, 4, {20000 & 255, 20000 >> 8, 3000 & 255, 3000 >> 8}};
    CHECK(can_handle(&f));
    sim_run(6000);
    CHECK(miss(200, 30) < 0.3);
    can_status(&f);
    NEAR(f.data[0] | f.data[1] << 8, 20000, 30);
    CHECK(f.data[4] == 4 && f.data[5] == 0);
    f = (can_frame_t){CAN_ID_POINT, 4, {255, 255, 0, 0}};
    CHECK(!can_handle(&f));
    f.id = 0x123;
    CHECK(!can_handle(&f));
}

// Circular orbit over a round, still Earth: enough to get the fast overhead
// swing right. The satellite passes `side` degrees from straight above.
static void sat(double t, double side, double track, double *h, double *e) {
    const double re = 6371, r = re + 820, w = sqrt(398600.4 / (r * r * r)), q = M_PI / 180;
    double u = r * sin(w * t), s = sin(side * q) * r, up = r * cos(w * t) * cos(side * q) - re;
    double x = s * cos(w * t);
    *h = fmod(atan2(x, u) / q + track + 720, 360);
    *e = atan2(up, hypot(u, x)) / q;
}

static double fly(double side, double track, double *lost) {
    double h, e, worst = 0;
    int started = 0;
    *lost = 0;
    for (int t = -460; t <= 460; t++) {
        sat(t, side, track, &h, &e);
        if (e < 0) continue;
        char b[40];
        snprintf(b, sizeof b, "AZ%.1f EL%.1f", h, e);
        sim_cmd(b);
        if (!started) sim_run(45000), started = 1; // in place before the pass
        for (int k = 1; k <= 5; k++) {
            sim_run(200);
            sat(t + k / 5.0, side, track, &h, &e);
            double m = miss(h, e);
            if (e > 10) worst = fmax(worst, m);
            else if (e > 0 && m > 10) *lost += 0.2;
        }
    }
    return worst;
}

static void test_passes(void) {
    double all = 0, lost, most = 0;
    for (int track = 0; track < 360; track += 60)
        for (int s = 0; s < 4; s++) {
            const double sides[] = {0.05, 0.5, 2, 12};
            ready_at(0, 90);
            // Worse than new: play, a slightly wrong ratio, an uneven sensor.
            for (int i = 0; i < AXES; i++) {
                sim_axis[i].lash = i == AZ ? 1.5 : 3;
                sim_axis[i].true_gear = 1.005;
                sim_axis[i].sens_wave = 0.5;
            }
            double w = fly(sides[s], track, &lost);
            CHECK(!head_axis[AZ].faults && !head_axis[EL].faults);
            if (w > 5) printf("  pass side %g track %d: worst %.1f\n", sides[s], track, w);
            all = fmax(all, w);
            most = fmax(most, lost);
        }
    printf("24 passes: worst error %.1f degrees above 10 degrees elevation, "
           "at most %.0f s spent changing ways below it\n", all, most);
    CHECK(all < 5);
    CHECK(most < 35); // half a turn of tilt at 6 degrees/s takes 30 s
}

int main(int argc, char **argv) {
    static const struct { const char *name; void (*run)(void); } t[] = {
        {"tmc", test_tmc}, {"store", test_store}, {"plan", test_plan},
        {"motion", test_motion}, {"commands", test_commands}, {"not_ready", test_not_ready},
        {"faults", test_faults}, {"restart", test_restart}, {"calibration", test_calibration},
        {"can", test_can}, {"passes", test_passes}};
    for (size_t i = 0; i < sizeof t / sizeof *t; i++)
        if (argc < 2 || !strcmp(argv[1], t[i].name)) {
            int was = failed;
            t[i].run();
            printf("%-12s %s\n", t[i].name, failed == was ? "ok" : "FAILED");
        }
    return failed != 0;
}
