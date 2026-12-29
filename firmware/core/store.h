// Settings and the parking log in flash.
// The log remembers where the head stopped. Azimuth turns 400 degrees but its
// sensor repeats after 360, so near the ends the sensor alone is not enough.
#pragma once
#include <stdbool.h>

bool store_load_params(void); // false: nothing valid, params untouched
bool store_save_params(void);
bool store_parked(float *az); // false: no record, or power was lost mid-move
void store_log(bool parked, float az);
