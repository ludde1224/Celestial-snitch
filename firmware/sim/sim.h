// A pretend head, so the real core code can run on a computer. Time is
// simulated: nothing happens until sim_run is called.
#pragma once
#include "hal.h"
#include <stdint.h>

typedef struct {
    double lash;      // gearbox play at the axis, degrees
    double true_gear; // real steps per degree / assumed ones
    double sens_wave; // sensor error amplitude, degrees
    double offset;    // raw sensor angle at axis zero
    bool blocked, no_sensor, no_magnet, no_driver, wrong_way;
    uint8_t node;
    // state
    double motor, axis; // degrees at the axis
    long moved_unlimited; // steps taken while the driver had its default current
    bool on;
    uint32_t reg[128];
} sim_axis_t;

extern sim_axis_t sim_axis[AXES];

void sim_reset(void);        // new head: flash erased, axes at zero
void sim_boot(void);         // restart the firmware, keeping flash and position
void sim_place(int axis, double degrees);
void sim_power_cycle(int axis); // the driver forgets its settings
void sim_run(uint32_t ms);
const char *sim_cmd(const char *line);
void sim_pointing(double *heading, double *elevation, double north);
