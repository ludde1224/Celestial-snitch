#include "planner.h"
#include "hal.h"
#include "params.h"
#include <math.h>

float wrap360(float d) {
    d = fmodf(d, 360);
    return d < 0 ? d + 360 : d;
}

bool plan(float now_az, float now_el, float heading, float elevation, float sweep, pose_t *out) {
    float best = INFINITY;
    for (int f = 0; f <= (PG(FLIP) != 0); f++) {
        float el = f ? 180 - elevation : elevation;
        if (el < PA(EL, MIN) || el > PA(EL, MAX)) continue;
        float base = wrap360(heading - PG(NORTH) + 180.0f * f);
        for (int k = -2; k <= 1; k++) {
            float az = base + 360.0f * k;
            if (az < PA(AZ, MIN) || az > PA(AZ, MAX)) continue;
            float cost = fmaxf(fabsf(az - now_az) / PA(AZ, VMAX), fabsf(el - now_el) / PA(EL, VMAX));
            if (az + sweep < PA(AZ, MIN) || az + sweep > PA(AZ, MAX)) cost += 1000;
            if (cost < best) {
                best = cost;
                *out = (pose_t){az, el, f};
            }
        }
    }
    return best < INFINITY;
}

#define SWEEP_MAX 185.0f    // half a circle and a little margin
#define SWEEP_SEEN 0.15f    // turn needed before the direction is trusted
#define LOW_ELEVATION 8.0f  // above this it is too late to change ways calmly

float trend_update(trend_t *t, uint32_t now, float h, float e) {
    if (e > 90) { // the other description of the same direction
        e = 180 - e;
        h += 180;
    }
    float d = remainderf(h - t->heading, 360);
    // Software may send only every few degrees, so allow for slow updates.
    if (now - t->t > 60000 || fabsf(d) > 12) *t = (trend_t){.low = e};
    else t->sweep += d;
    t->t = now;
    t->heading = h;
    if (e >= LOW_ELEVATION || e <= t->low || fabsf(t->sweep) < SWEEP_SEEN) return 0;
    float left = SWEEP_MAX - fabsf(t->sweep);
    return left < 0 ? 0 : copysignf(left, t->sweep);
}

void unplan(float az, float el, bool flipped, float *heading, float *elevation) {
    *heading = wrap360(az + PG(NORTH) + (flipped ? 180 : 0));
    *elevation = flipped ? 180 - el : el;
}
