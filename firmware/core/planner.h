// Turns a compass direction into axis angles.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct { float az, el; bool flipped; } pose_t;

float wrap360(float d);
// Picks the quickest reachable way to point at a heading and elevation from
// where the head is now. "Flipped" means turned half way round and tilted
// over the top, which avoids the azimuth stop and fast overhead swings.
// `sweep` is how far azimuth may still turn in this pass, signed, or 0. Ways
// without room for it are only used if there is no other.
bool plan(float now_az, float now_el, float heading, float elevation, float sweep, pose_t *out);

// Watches a stream of targets for a satellite climbing from the horizon.
// Returns the sweep to leave room for: a pass turns at most half a circle.
typedef struct { uint32_t t; float heading, low, sweep; } trend_t;
float trend_update(trend_t *t, uint32_t now_ms, float heading, float elevation);
// The compass direction of an axis position, described the same way (flipped
// or not) as the target, so software sees the numbers it asked for.
void unplan(float az, float el, bool flipped, float *heading, float *elevation);
