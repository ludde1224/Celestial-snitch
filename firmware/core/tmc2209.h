// TMC2209 driver: datagrams, current scaling and setup.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define MICROSTEPS 16
#define RSENSE 0.110f // EZ2209 board, ohm

enum { TMC_GCONF = 0x00, TMC_GSTAT = 0x01, TMC_IFCNT = 0x02, TMC_IOIN = 0x06,
       TMC_IHOLD_IRUN = 0x10, TMC_TPOWERDOWN = 0x11, TMC_CHOPCONF = 0x6c,
       TMC_PWMCONF = 0x70, TMC_DRV_STATUS = 0x6f };

uint8_t tmc_crc(const uint8_t *d, int n);
void tmc_read_request(uint8_t out[4], uint8_t node, uint8_t reg);
void tmc_write_request(uint8_t out[8], uint8_t node, uint8_t reg, uint32_t value);
bool tmc_parse_reply(const uint8_t in[8], uint8_t reg, uint32_t *value);

int tmc_current_scale(float ma); // 0-31, never more current than asked for
float tmc_current_ma(int scale);

// Finds the driver, writes the setup and checks that every write arrived.
bool tmc_setup(int axis, float ma, uint8_t *node);
