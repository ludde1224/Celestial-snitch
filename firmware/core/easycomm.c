#include "easycomm.h"
#include "head.h"
#include "params.h"
#include "store.h"
#include "tmc2209.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define JOG_SPEED 2.0f

typedef struct { char *buf; size_t size, len; } out_t;

static void say(out_t *o, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(o->buf + o->len, o->size - o->len, fmt, ap);
    va_end(ap);
    if (n > 0) o->len += (size_t)n < o->size - o->len ? (size_t)n : o->size - o->len - 1;
}

static bool number(const char *s, float *v) {
    char *end;
    if (!*s) return false;
    *v = strtof(s, &end);
    return *end == 0 && isfinite(*v);
}

static int axis_of(const char *s) {
    return !s ? -1 : !strcasecmp(s, "AZ") ? AZ : !strcasecmp(s, "EL") ? EL : -1;
}

static void status(out_t *o) {
    static const char *name[] = {"az", "el"};
    float h, e;
    head_direction(&h, &e);
    say(o, "%s heading %.1f elevation %.1f, step loop delay %lu us\n", FW_VERSION, h, e,
        (unsigned long)hal_step_delay_us());
    for (int i = 0; i < AXES; i++) {
        const axis_t *a = &head_axis[i];
        const char *why = head_not_ready(i);
        say(o, "%s: %s, motor %s, steps %.2f deg", name[i], why ? why : "ready",
            a->on ? "on" : "off", head_pos(i));
        if (PA(i, SENS_ON))
            say(o, ", sensor %.2f deg raw %u%s", a->sens, a->sens_raw,
                !a->sens_ok              ? " MISSING"
                : (a->sens_status & 0x10) ? " magnet weak"
                : (a->sens_status & 0x08) ? " magnet strong"
                                          : "");
        if (a->configured)
            say(o, ", limit %.0f mA, driver %08lx", tmc_current_ma(tmc_current_scale(PA(i, MA))),
                (unsigned long)a->drv_status);
        say(o, "\n");
    }
}

static const char *HELP =
    "!STAT  !PARAMS  !GET name  !SET name value  !SAVE  !DEFAULTS\n"
    "!CAL AZ|EL degrees   the axis is at this angle now\n"
    "!NORTH heading       the antenna points at this heading now\n"
    "!SIDE -|+            which end azimuth is near\n"
    "!CLEAR faults  !RELEASE motors\n";

static void setup(char *line, out_t *o) {
    char *save, *cmd = strtok_r(line, " \t", &save);
    char *a = strtok_r(NULL, " \t", &save), *b = strtok_r(NULL, " \t", &save);
    float v = 0;
    bool ok = true;
    const char *why = "wrong value, or the motors are on (use !RELEASE)";
    if (!strcasecmp(cmd, "!STAT")) {
        status(o);
        return;
    } else if (!strcasecmp(cmd, "!HELP")) {
        say(o, "%s", HELP);
        return;
    } else if (!strcasecmp(cmd, "!PARAMS")) {
        for (int i = 0; i < P_COUNT; i++)
            say(o, "%s %g  (%s)\n", param_info[i].name, params[i], param_info[i].help);
        return;
    } else if (!strcasecmp(cmd, "!GET") && a) {
        int i = param_find(a);
        if (i >= 0) {
            say(o, "%s %g  (%s)\n", param_info[i].name, params[i], param_info[i].help);
            return;
        }
        ok = false;
        why = "unknown name";
    } else if (!strcasecmp(cmd, "!SET") && a && b) {
        ok = param_find(a) >= 0 && number(b, &v) && head_set_param(param_find(a), v);
    } else if (!strcasecmp(cmd, "!CAL") && axis_of(a) >= 0 && b) {
        ok = number(b, &v) && head_calibrate(axis_of(a), v);
        why = "no sensor reading, outside limits, or the motors are on (use !RELEASE)";
    } else if (!strcasecmp(cmd, "!NORTH") && a) {
        ok = number(a, &v) && head_north(v);
        why = "calibrate azimuth first, and use !RELEASE";
    } else if (!strcasecmp(cmd, "!SIDE") && a) {
        ok = (*a == '-' || *a == '+') && head_side(*a == '-' ? -1 : 1);
        why = "not needed, or not possible";
    } else if (!strcasecmp(cmd, "!CLEAR")) {
        head_clear();
    } else if (!strcasecmp(cmd, "!RELEASE")) {
        head_release();
        ok = head_still();
        why = "still moving, stop first with SA SE";
    } else if (!strcasecmp(cmd, "!SAVE") || !strcasecmp(cmd, "!DEFAULTS")) {
        ok = head_still();
        if (ok && toupper((unsigned char)cmd[1]) == 'S') {
            ok = store_save_params();
            if (!ok) why = "flash could not be written";
        }
        else if (ok) {
            params_defaults();
            for (int i = 0; i < AXES; i++) head_axis[i].ref = false;
            head_set_param(0, params[0]);
        }
    } else {
        ok = false;
        why = "unknown command, try !HELP";
    }
    if (ok) say(o, "OK\n");
    else say(o, "ERR %s\n", why);
}

void easycomm_line(char *line, char *reply, size_t size) {
    out_t o = {reply, size, 0};
    reply[0] = 0;
    while (isspace((unsigned char)*line)) line++;
    if (*line == '!') {
        setup(line, &o);
        return;
    }

    float h, e, v, cur_h, cur_e;
    bool go = false;
    head_target(&h, &e);
    head_direction(&cur_h, &cur_e);
    char *save;
    for (char *t = strtok_r(line, " \t", &save); t; t = strtok_r(NULL, " \t", &save)) {
        char c[3] = {(char)toupper((unsigned char)t[0]),
                     t[0] ? (char)toupper((unsigned char)t[1]) : 0, 0};
        const char *arg = c[1] ? t + 2 : "", *gap = o.len ? " " : "";
#define IS(x) (!strcmp(c, x))
        if (!strcasecmp(t, "RESET")) head_clear();
        else if (!strcasecmp(t, "PARK")) head_park();
        else if (IS("AZ") && !*arg) say(&o, "%sAZ%.1f", gap, cur_h);
        else if (IS("EL") && !*arg) say(&o, "%sEL%.1f", gap, cur_e);
        else if (IS("AZ") && number(arg, &v)) h = v, go = true;
        else if (IS("EL") && number(arg, &v)) e = fminf(fmaxf(v, 0), 180), go = true;
        else if (IS("SA") && !*arg) head_stop(AZ), go = false;
        else if (IS("SE") && !*arg) head_stop(EL), go = false;
        else if (IS("ML") && !*arg) head_jog(AZ, -1, JOG_SPEED);
        else if (IS("MR") && !*arg) head_jog(AZ, 1, JOG_SPEED);
        else if (IS("MD") && !*arg) head_jog(EL, -1, JOG_SPEED);
        else if (IS("MU") && !*arg) head_jog(EL, 1, JOG_SPEED);
        else if (c[0] == 'V' && strchr("LRDU", c[1]) && c[1] && number(arg, &v)) {
            int axis = c[1] == 'L' || c[1] == 'R' ? AZ : EL;
            if (v > 0) head_jog(axis, c[1] == 'L' || c[1] == 'D' ? -1 : 1, v / 1000);
            else head_stop(axis);
        }
        else if (IS("VE") && !*arg) say(&o, "%sVE%s", gap, FW_VERSION);
        else if (IS("GS") && !*arg) say(&o, "%sGS%d", gap, head_status());
        else if (IS("GE") && !*arg) say(&o, "%sGE%d", gap, head_errors());
        // Anything else, such as radio frequencies, is not for a rotator.
    }
    if (go) head_point(h, e);
    if (o.len) say(&o, "\n");
}
