// Settings. All are floats in one table, so !SET, !GET and saving are generic.
#pragma once
#include <stdbool.h>

// Per axis settings come in az/el pairs: use PA(axis, GEAR).
enum {
    P_GEAR, P_DRIVE = 2, P_MOTOR_INV = 4, P_SENS_ON = 6, P_SENS_INV = 8,
    P_SENS_ZERO = 10, P_CAL = 12, P_MIN = 14, P_MAX = 16, P_VMAX = 18,
    P_AMAX = 20, P_MA = 22,
    P_NORTH = 24, P_FLIP, P_RELEASE, P_FAULT, P_PARK_EL,
    P_COUNT
};
#define PA(axis, name) (params[P_##name + (axis)])
#define PG(name) (params[P_##name])

typedef struct { const char *name; float def, min, max; const char *help; } param_info_t;
extern const param_info_t param_info[P_COUNT];
extern float params[P_COUNT];

void params_defaults(void);
int param_find(const char *name); // -1 if unknown
bool param_set(int i, float v);   // false if out of range
