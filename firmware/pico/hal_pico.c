#include "hal_pico.h"
#include "hal.h"
#include "head.h"
#include "params.h"
#include "pins.h"
#include "tmc2209.h"
#include "hardware/flash.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/uart.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include <string.h>

#define FLASH_BASE (PICO_FLASH_SIZE_BYTES - 65536)
#define AS5600_ADDR 0x36
#define TMC_BAUD 115200
_Static_assert(FLASH_SECTOR == FLASH_SECTOR_SIZE && FLASH_PAGE == FLASH_PAGE_SIZE, "flash sizes");

static const uint8_t pin_step[] = PINS_STEP, pin_dir[] = PINS_DIR, pin_en[] = PINS_EN;
static const uint8_t pin_tx[] = PINS_TMC_TX, pin_rx[] = PINS_TMC_RX;
static const uint8_t pin_sda[] = PINS_SDA, pin_scl[] = PINS_SCL;
static volatile bool dir_inverted[AXES];
static volatile uint32_t beat, worst_delay;

static uart_inst_t *uart_of(int i) { return i == AZ ? uart0 : uart1; }
static i2c_inst_t *i2c_of(int i) { return i == AZ ? i2c0 : i2c1; }

uint32_t hal_ms(void) { return to_ms_since_boot(get_absolute_time()); }

void hal_enable(int i, bool on) {
    dir_inverted[i] = PA(i, MOTOR_INV) != 0;
    gpio_put(pin_en[i], !on);
}

void hal_init(void) {
    for (int i = 0; i < AXES; i++) {
        gpio_init(pin_en[i]);
        gpio_put(pin_en[i], 1);
        gpio_set_dir(pin_en[i], GPIO_OUT);
        gpio_init(pin_step[i]);
        gpio_set_dir(pin_step[i], GPIO_OUT);
        gpio_init(pin_dir[i]);
        gpio_set_dir(pin_dir[i], GPIO_OUT);
        uart_init(uart_of(i), TMC_BAUD);
        gpio_set_function(pin_tx[i], GPIO_FUNC_UART);
        gpio_set_function(pin_rx[i], GPIO_FUNC_UART);
        gpio_pull_up(pin_rx[i]);
        i2c_init(i2c_of(i), 100000);
        gpio_set_function(pin_sda[i], GPIO_FUNC_I2C);
        gpio_set_function(pin_scl[i], GPIO_FUNC_I2C);
        gpio_pull_up(pin_sda[i]);
        gpio_pull_up(pin_scl[i]);
    }
}

// Second core: a plain loop in RAM, paced by the microsecond timer. Late
// ticks are caught up, so no steps are lost.
static void __not_in_flash_func(step_loop)(void) {
    flash_safe_execute_core_init();
    uint32_t next = time_us_32(), n = 0;
    for (;;) {
        while ((int32_t)(time_us_32() - next) < 0) tight_loop_contents();
        uint32_t late = time_us_32() - next;
        if (late > 2000) next += late; // paused for a flash write, start afresh
        else if (late > worst_delay) worst_delay = late;
        next += 1000000 / TICK_HZ;
        for (int i = 0; i < AXES; i++) {
            motion_t *m = &head_axis[i].m;
            // The two speed updates share the work over different ticks.
            if (n == (uint32_t)i * (TICK_HZ / UPDATE_HZ / 2)) motion_update(m);
            int d = motion_step(m);
            if (d) {
                gpio_put(pin_dir[i], (d > 0) != dir_inverted[i]);
                busy_wait_at_least_cycles(20);
                gpio_put(pin_step[i], 1);
                busy_wait_at_least_cycles(40); // the driver needs 0.1 us
                gpio_put(pin_step[i], 0);
            }
        }
        if (++n == TICK_HZ / UPDATE_HZ) {
            n = 0;
            beat++;
        }
    }
}

void hal_start_steps(void) { multicore_launch_core1(step_loop); }

uint32_t hal_step_delay_us(void) { return worst_delay; }

bool hal_steps_alive(void) {
    static uint32_t last;
    uint32_t b = beat;
    bool alive = b != last;
    last = b;
    return alive;
}

static bool as5600_read(int i, uint8_t reg, uint8_t *dst, size_t n) {
    return i2c_write_timeout_us(i2c_of(i), AS5600_ADDR, &reg, 1, true, 2000) == 1 &&
           i2c_read_timeout_us(i2c_of(i), AS5600_ADDR, dst, n, false, 3000) == (int)n;
}

bool hal_as5600(int i, uint16_t *raw, uint8_t *status) {
    uint8_t b[3]; // STATUS, RAW ANGLE high, low
    if (!as5600_read(i, 0x0b, b, 3)) return false;
    *status = b[0];
    *raw = (uint16_t)((b[1] & 15) << 8 | b[2]);
    return true;
}

// The bus is one wire, so everything sent is also received and must be
// skipped before the reply.
static bool tmc_transfer(int i, const uint8_t *out, size_t n, uint8_t *in, size_t want) {
    uart_inst_t *u = uart_of(i);
    while (uart_is_readable(u)) uart_getc(u);
    uart_write_blocking(u, out, n);
    for (size_t k = 0; k < n + want; k++) {
        if (!uart_is_readable_within_us(u, 2000)) return false;
        uint8_t c = uart_getc(u);
        if (k < n ? c != out[k] : false) return false;
        if (k >= n) in[k - n] = c;
    }
    return true;
}

bool hal_tmc_read(int i, uint8_t node, uint8_t reg, uint32_t *v) {
    uint8_t out[4], in[8];
    tmc_read_request(out, node, reg);
    bool ok = tmc_transfer(i, out, 4, in, 8) && tmc_parse_reply(in, reg, v);
    busy_wait_us(200); // let the bus go idle before the next request
    return ok;
}

bool hal_tmc_write(int i, uint8_t node, uint8_t reg, uint32_t v) {
    uint8_t out[8];
    tmc_write_request(out, node, reg, v);
    bool ok = tmc_transfer(i, out, 8, NULL, 0);
    busy_wait_us(200);
    return ok;
}

const uint8_t *hal_flash(void) { return (const uint8_t *)(XIP_BASE + FLASH_BASE); }

typedef struct { uint32_t offset; const uint8_t *page; } flash_job_t;
static void flash_job(void *p) {
    flash_job_t *j = p;
    if (j->page) flash_range_program(FLASH_BASE + j->offset, j->page, FLASH_PAGE);
    else flash_range_erase(FLASH_BASE + j->offset, FLASH_SECTOR);
}
void hal_flash_erase(int s) {
    flash_job_t j = {(uint32_t)s * FLASH_SECTOR, NULL};
    flash_safe_execute(flash_job, &j, 100);
}
void hal_flash_program(uint32_t offset, const uint8_t page[FLASH_PAGE]) {
    flash_job_t j = {offset, page};
    flash_safe_execute(flash_job, &j, 100);
}
