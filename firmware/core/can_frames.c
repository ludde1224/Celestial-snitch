#include "can_frames.h"
#include "head.h"
#include <math.h>

bool can_handle(const can_frame_t *f) {
    if (f->id == CAN_ID_STOP) {
        head_stop(AZ);
        head_stop(EL);
        return true;
    }
    if (f->id != CAN_ID_POINT || f->len != 4) return false;
    unsigned h = f->data[0] | f->data[1] << 8, e = f->data[2] | f->data[3] << 8;
    if (h > 36000 || e > 18000) return false;
    head_point(h / 100.0f, e / 100.0f);
    return true;
}

void can_status(can_frame_t *f) {
    float h, e;
    head_direction(&h, &e);
    int hi = (int)lroundf(h * 100) % 36000, ei = (int)lroundf(e * 100);
    *f = (can_frame_t){CAN_ID_STATUS, 6,
                       {hi & 255, hi >> 8 & 255, ei & 255, ei >> 8 & 255,
                        (uint8_t)head_status(), (uint8_t)head_errors()}};
}
