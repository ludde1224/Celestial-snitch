#include "motion.h"
#include <math.h>
#include <string.h>

#ifdef PICO_ON_DEVICE
#include "pico.h"
#define HOT(f) __not_in_flash_func(f)
#else
#define HOT(f) f
#endif
#define BARRIER() __atomic_thread_fence(__ATOMIC_SEQ_CST)

void motion_init(motion_t *m) {
    memset(m, 0, sizeof *m);
    m->cur.amax = m->cmd.amax = 1;
}

void HOT(motion_update)(motion_t *m) {
    uint32_t s = m->seq;
    if (s != m->ack && !(s & 1)) {
        BARRIER();
        motion_cmd_t c = m->cmd;
        BARRIER();
        if (m->seq == s) {
            m->cur = c;
            if (c.has_setpos) m->pos = c.setpos;
            BARRIER();
            m->ack = s;
        }
    }
    const motion_cmd_t *c = &m->cur;
    const float dt = 1.0f / UPDATE_HZ;
    int32_t d = c->target - m->pos;
    float v = m->v, want = 0, dv = c->amax * dt;
    if (!c->halt && d) {
        // Brake a little early so that rounding never causes an overshoot.
        want = sqrtf(1.8f * c->amax * (float)(d < 0 ? -d : d));
        if (want > c->vmax) want = c->vmax;
        if (d < 0) want = -want;
    }
    float e = want - v;
    v += e > dv ? dv : e < -dv ? -dv : e;
    float crawl = sqrtf(8.0f * c->amax);
    if (want == 0 && v < crawl && v > -crawl) v = 0;
    if (c->halt && v == 0) m->cur.target = m->pos;
    m->inc = (uint32_t)((v < 0 ? -v : v) * (4294967296.0f / TICK_HZ));
    m->v = v;
}

int HOT(motion_step)(motion_t *m) {
    uint32_t old = m->phase;
    m->phase = old + m->inc;
    if (m->phase >= old) return 0;
    int dir = m->v < 0 ? -1 : 1;
    int32_t p = m->pos + dir;
    if ((dir > 0 && p > m->cur.max) || (dir < 0 && p < m->cur.min)) return 0;
    m->pos = p;
    return dir;
}

static void open_cmd(motion_t *m) {
    if (m->ack == m->seq) m->cmd.has_setpos = false;
    m->seq++;
    BARRIER();
}
static void close_cmd(motion_t *m) {
    BARRIER();
    m->seq++;
}

void motion_limits(motion_t *m, int32_t min, int32_t max) {
    open_cmd(m);
    m->cmd.min = min;
    m->cmd.max = max;
    close_cmd(m);
}

void motion_go(motion_t *m, int32_t target, float vmax, float amax) {
    open_cmd(m);
    motion_cmd_t *c = &m->cmd;
    c->target = target < c->min ? c->min : target > c->max ? c->max : target;
    c->vmax = vmax;
    c->amax = amax;
    c->halt = false;
    close_cmd(m);
}

void motion_halt(motion_t *m) {
    open_cmd(m);
    m->cmd.halt = true;
    close_cmd(m);
}

void motion_setpos(motion_t *m, int32_t p) {
    open_cmd(m);
    m->cmd.has_setpos = true;
    m->cmd.setpos = m->cmd.target = p;
    m->cmd.halt = false;
    close_cmd(m);
}

int32_t motion_pos(const motion_t *m) {
    return m->ack != m->seq && m->cmd.has_setpos ? m->cmd.setpos : m->pos;
}

bool motion_moving(const motion_t *m) {
    if (m->ack != m->seq) // a new position on its own is not a move
        return !m->cmd.has_setpos || m->cmd.target != m->cmd.setpos;
    return m->v != 0 || (!m->cur.halt && m->pos != m->cur.target);
}
