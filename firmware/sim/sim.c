#include "sim.h"
#include "easycomm.h"
#include "head.h"
#include "params.h"
#include "tmc2209.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

sim_axis_t sim_axis[AXES];
static uint8_t flash[FLASH_SECTORS * FLASH_SECTOR];
static uint32_t now_ms;

uint32_t hal_ms(void) { return now_ms; }
const uint8_t *hal_flash(void) { return flash; }
void hal_flash_erase(int s) { memset(flash + s * FLASH_SECTOR, 0xff, FLASH_SECTOR); }
void hal_flash_program(uint32_t off, const uint8_t p[FLASH_PAGE]) {
    for (int i = 0; i < FLASH_PAGE; i++) flash[off + i] &= p[i]; // like real flash
}

uint32_t hal_step_delay_us(void) { return 0; }

void hal_enable(int i, bool on) { sim_axis[i].on = on; }

bool hal_as5600(int i, uint16_t *raw, uint8_t *st) {
    sim_axis_t *s = &sim_axis[i];
    if (s->no_sensor) return false;
    double a = s->axis + s->offset + s->sens_wave * sin(s->axis * M_PI / 180);
    if (PA(i, SENS_INV)) a = -a;
    *raw = (uint16_t)((long)floor(a * 4096 / 360 + 0.5) & 4095);
    *st = s->no_magnet ? 0x10 : 0x20;
    return true;
}

bool hal_tmc_read(int i, uint8_t node, uint8_t reg, uint32_t *v) {
    sim_axis_t *s = &sim_axis[i];
    if (s->no_driver || node != s->node) return false;
    *v = s->reg[reg & 127];
    return true;
}

bool hal_tmc_write(int i, uint8_t node, uint8_t reg, uint32_t v) {
    sim_axis_t *s = &sim_axis[i];
    if (s->no_driver || node != s->node) return true; // nobody notices
    if (reg == TMC_GSTAT) s->reg[reg] &= ~v;
    else s->reg[reg] = v;
    s->reg[TMC_IFCNT] = (s->reg[TMC_IFCNT] + 1) & 255;
    return true;
}

void sim_power_cycle(int i) {
    memset(sim_axis[i].reg, 0, sizeof sim_axis[i].reg);
    sim_axis[i].reg[TMC_GSTAT] = 1;
    sim_axis[i].reg[TMC_IOIN] = 0x21000000;
}

void sim_place(int i, double d) { sim_axis[i].motor = sim_axis[i].axis = d; }

void sim_boot(void) {
    for (int i = 0; i < AXES; i++) sim_axis[i].on = false;
    head_init();
}

void sim_reset(void) {
    memset(flash, 0xff, sizeof flash);
    memset(sim_axis, 0, sizeof sim_axis);
    for (int i = 0; i < AXES; i++) {
        sim_axis[i].true_gear = 1;
        sim_power_cycle(i);
    }
    sim_boot();
}

static void step(int i) {
    sim_axis_t *s = &sim_axis[i];
    int dir = motion_step(&head_axis[i].m);
    if (!dir || !s->on || s->blocked) return;
    if (!s->reg[TMC_IHOLD_IRUN]) s->moved_unlimited++;
    s->motor += (s->wrong_way ? -dir : dir) * s->true_gear * 360 /
                (200.0 * MICROSTEPS * PA(i, GEAR) * PA(i, DRIVE));
    if (s->motor - s->axis > s->lash / 2) s->axis = s->motor - s->lash / 2;
    if (s->axis - s->motor > s->lash / 2) s->axis = s->motor + s->lash / 2;
}

void sim_run(uint32_t ms) {
    while (ms--) {
        now_ms++;
        for (int i = 0; i < AXES; i++) {
            motion_update(&head_axis[i].m);
            for (int k = 0; k < TICK_HZ / UPDATE_HZ; k++) step(i);
        }
        if (now_ms % 10 == 0) head_tick();
    }
}

const char *sim_cmd(const char *line) {
    static char out[4096];
    char buf[128];
    snprintf(buf, sizeof buf, "%s", line);
    easycomm_line(buf, out, sizeof out);
    return out;
}

void sim_pointing(double *h, double *e, double north) {
    *h = sim_axis[AZ].axis + north;
    *e = sim_axis[EL].axis;
}
