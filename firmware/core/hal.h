// What the core code needs from the outside world. pico/hal_pico.c implements
// it on the board, sim/sim.c implements it on a computer.
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { AZ = 0, EL = 1, AXES = 2 };

uint32_t hal_ms(void);
void hal_enable(int axis, bool on); // motor coils on or off (driver EN pin)
bool hal_as5600(int axis, uint16_t *raw, uint8_t *status);

// One single-wire UART per driver. Read returns false on no or bad reply.
bool hal_tmc_read(int axis, uint8_t node, uint8_t reg, uint32_t *value);
bool hal_tmc_write(int axis, uint8_t node, uint8_t reg, uint32_t value);

// Six 4 kB flash sectors for settings and the parking log. Only called while
// both motors stand still, because it pauses the step generator.
enum { FLASH_SECTORS = 6, FLASH_SECTOR = 4096, FLASH_PAGE = 256 };
const uint8_t *hal_flash(void);
void hal_flash_erase(int sector);
void hal_flash_program(uint32_t offset, const uint8_t page[FLASH_PAGE]);

uint32_t hal_step_delay_us(void); // worst lateness of the step loop so far
