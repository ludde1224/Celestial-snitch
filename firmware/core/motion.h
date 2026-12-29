// Step generation with a trapezoidal speed profile, one motion_t per motor.
// motion_step runs TICK_HZ times a second and motion_update UPDATE_HZ times,
// both on the Pico's second core. The other functions are for the first core.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define TICK_HZ 40000
#define UPDATE_HZ 1000

typedef struct {
    int32_t target, min, max, setpos;
    float vmax, amax; // steps/s, steps/s^2
    bool halt, has_setpos;
} motion_cmd_t;

typedef struct {
    // written by the first core, guarded by seq (odd while writing)
    motion_cmd_t cmd;
    volatile uint32_t seq;
    // written by the second core
    volatile uint32_t ack;
    volatile int32_t pos;
    volatile float v;
    volatile uint32_t inc;
    motion_cmd_t cur;
    uint32_t phase;
} motion_t;

void motion_init(motion_t *m);
void motion_update(motion_t *m);
int motion_step(motion_t *m); // -1, 0 or +1

void motion_limits(motion_t *m, int32_t min, int32_t max);
void motion_go(motion_t *m, int32_t target, float vmax, float amax);
void motion_halt(motion_t *m);              // slow down and stay there
void motion_setpos(motion_t *m, int32_t p); // only while standing still
int32_t motion_pos(const motion_t *m);
bool motion_moving(const motion_t *m);
