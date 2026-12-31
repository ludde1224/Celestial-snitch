#include "tmc2209.h"
#include "hal.h"

uint8_t tmc_crc(const uint8_t *d, int n) {
    uint8_t crc = 0;
    while (n--) {
        uint8_t b = *d++;
        for (int i = 0; i < 8; i++, b >>= 1)
            crc = ((crc >> 7) ^ (b & 1)) ? (uint8_t)(crc << 1) ^ 0x07 : (uint8_t)(crc << 1);
    }
    return crc;
}

void tmc_read_request(uint8_t o[4], uint8_t node, uint8_t reg) {
    o[0] = 0x05;
    o[1] = node;
    o[2] = reg;
    o[3] = tmc_crc(o, 3);
}

void tmc_write_request(uint8_t o[8], uint8_t node, uint8_t reg, uint32_t v) {
    o[0] = 0x05;
    o[1] = node;
    o[2] = reg | 0x80;
    for (int i = 0; i < 4; i++) o[3 + i] = (uint8_t)(v >> (24 - 8 * i));
    o[7] = tmc_crc(o, 7);
}

bool tmc_parse_reply(const uint8_t in[8], uint8_t reg, uint32_t *v) {
    if (in[0] != 0x05 || in[1] != 0xff || in[2] != reg || in[7] != tmc_crc(in, 7)) return false;
    *v = (uint32_t)in[3] << 24 | (uint32_t)in[4] << 16 | (uint32_t)in[5] << 8 | in[6];
    return true;
}

// I_rms = (CS + 1) / 32 * 0.18 V / (Rsense + 0.02 ohm) / sqrt(2), with vsense = 1
float tmc_current_ma(int cs) {
    return (float)(cs + 1) / 32 * 180.0f / (RSENSE + 0.02f) / 1.41421356f;
}

int tmc_current_scale(float ma) {
    int cs = 31;
    while (cs > 0 && tmc_current_ma(cs) > ma) cs--;
    return cs;
}

static bool put(int axis, uint8_t node, uint8_t reg, uint32_t v) {
    uint32_t before, after;
    return hal_tmc_read(axis, node, TMC_IFCNT, &before) && hal_tmc_write(axis, node, reg, v) &&
           hal_tmc_read(axis, node, TMC_IFCNT, &after) &&
           (uint8_t)after == (uint8_t)(before + 1);
}

bool tmc_setup(int axis, float ma, uint8_t *node) {
    uint32_t v;
    uint8_t n;
    for (n = 0; n < 4; n++)
        if (hal_tmc_read(axis, n, TMC_IOIN, &v) && v >> 24 == 0x21) break;
    if (n == 4) return false;
    *node = n;
    uint32_t run = (uint32_t)tmc_current_scale(ma);
    // GCONF: control over UART, microsteps from register, step filter on,
    // current from registers and not from a potentiometer.
    // CHOPCONF: 16 microsteps smoothed to 256, fine current range, 24 clock
    // blanking so that small currents can be held.
    // PWMCONF: automatic current control at the lowest chopper frequency,
    // for the same reason.
    // GSTAT last: clears the reset flag, which marks the setup as in place.
    return put(axis, n, TMC_GCONF, 0x1c0) && put(axis, n, TMC_CHOPCONF, 0x14028053) &&
           put(axis, n, TMC_PWMCONF, 0xc10c0024) &&
           put(axis, n, TMC_IHOLD_IRUN, 6u << 16 | run << 8 | run / 2) &&
           put(axis, n, TMC_TPOWERDOWN, 20) && put(axis, n, TMC_GSTAT, 7) &&
           hal_tmc_read(axis, n, TMC_CHOPCONF, &v) && v == 0x14028053 &&
           hal_tmc_read(axis, n, TMC_GCONF, &v) && v == 0x1c0;
}
