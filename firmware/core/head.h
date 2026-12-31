// The tracker head: sensors, drivers, faults and where to point.
#pragma once
#include "hal.h"
#include "motion.h"
#include <stddef.h>

enum { // fault bits, one set per axis. They latch until head_clear.
    FAULT_SENSOR = 1, // angle sensor or its magnet lost while the motor was on
    FAULT_STALL = 2,  // motor and sensor disagree: blocked, slipping or miswired
    FAULT_DRIVER = 4, // driver silent, overheated, shorted, or restarted
    FAULT_RANGE = 8,  // the sensor says the axis is outside its limits
};
enum { SIDE_KNOWN, SIDE_UNKNOWN }; // azimuth near its ends after a power cut

typedef struct {
    motion_t m;
    bool sens_ok;      // fresh angle with a magnet present
    float sens;        // axis degrees, by sensor
    uint8_t sens_status;
    uint16_t sens_raw;
    bool ref;          // position known
    bool configured;   // driver found and current limit in place
    bool on;           // coils energised
    uint8_t node, tmc_misses, faults;
    uint32_t drv_status;
    float goal;
    bool want_move, follow; // goal waiting to start, goal being held
    float speed;
    // internal timers and stall bookkeeping
    uint32_t t_sens, t_on, t_still, t_agree;
    float slip, slip_from;
} axis_t;

extern axis_t head_axis[AXES];

void head_init(void);
void head_tick(void); // call about every 10 ms

bool head_point(float heading, float elevation); // false: not ready or no route
bool head_jog(int axis, int dir, float speed);   // runs until stopped or at a limit
bool head_park(void);
void head_stop(int axis);
void head_clear(void);   // forget faults
void head_release(void); // coils off now, if standing still
bool head_still(void);   // both axes stopped with coils off

bool head_calibrate(int axis, float degrees); // "this axis is at ... now"
bool head_side(int sign);  // settles SIDE_UNKNOWN
bool head_north(float heading); // "the antenna points at this heading now"

float head_pos(int axis);
void head_direction(float *heading, float *elevation);
void head_target(float *heading, float *elevation);
bool head_set_param(int p, float value); // false: moving, or out of range
const char *head_not_ready(int axis); // NULL when ready
int head_status(void); // Easycomm III: 1 idle, 2 moving, 4 pointing, 8 error
int head_errors(void); // Easycomm III: 1 sensor, 2 jam, 4 homing
