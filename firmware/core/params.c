#include "params.h"
#include <math.h>
#include <string.h>
#include <strings.h>

#define PAIR(n, da, de, lo, hi, h) {"az." n, da, lo, hi, h}, {"el." n, de, lo, hi, h}

float params[P_COUNT];
const param_info_t param_info[P_COUNT] = {
    // A gearbox sold as 100:1 is listed as 99.548:1. Check the real one.
    PAIR("gear", 99.548f, 99.548f, 1, 1000, "gearbox ratio"),
    // Printed gears in the CAD draft: 30:22 teeth for azimuth, 77:22 for tilt.
    // The tilt pair meshes on the outside, which reverses the motor.
    PAIR("drive", 30.0f / 22, 77.0f / 22, 0.1f, 20, "extra gears after the gearbox"),
    PAIR("motor_inv", 0, 1, 0, 1, "1 reverses the motor"),
    PAIR("sens_on", 1, 1, 0, 1, "0 runs without the angle sensor, for bench tests"),
    PAIR("sens_inv", 0, 0, 0, 1, "1 reverses the sensor"),
    PAIR("sens_zero", 0, 0, -360, 360, "set by !CAL"),
    PAIR("cal", 0, 0, 0, 1, "set by !CAL"),
    PAIR("min", -200, 0, -270, 270, "lower limit, degrees"),
    PAIR("max", 200, 180, -270, 270, "upper limit, degrees"),
    // Tilt is geared down more. Faster than about 6 would ask too many motor
    // turns for 12 V.
    PAIR("vmax", 10, 6, 0.1f, 15, "top speed, degrees/s"),
    PAIR("amax", 10, 10, 0.5f, 60, "acceleration, degrees/s2"),
    // Full current could overload the gearbox. See "Motor current" in README.md
    // before raising this maximum.
    PAIR("ma", 200, 200, 50, 300, "motor current, mA RMS"),
    {"north", 180, -360, 360, "compass heading at azimuth cable centre"},
    {"flip", 1, 0, 1, "1 lets the head tilt over the top by itself"},
    {"release_s", 10, 0, 3600, "seconds until idle motors switch off, 0 = never"},
    {"fault_deg", 9, 1, 30, "motor and sensor disagreement that stops the head"},
    {"park_el", 90, 0, 180, "tilt when parked"},
};

void params_defaults(void) {
    for (int i = 0; i < P_COUNT; i++) params[i] = param_info[i].def;
}

int param_find(const char *name) {
    for (int i = 0; i < P_COUNT; i++)
        if (!strcasecmp(name, param_info[i].name)) return i;
    return -1;
}

bool param_set(int i, float v) {
    if (i < 0 || i >= P_COUNT || !isfinite(v) || v < param_info[i].min || v > param_info[i].max)
        return false;
    params[i] = v;
    return true;
}
