// CAN through the PIO with can2040 and an SN65HVD230. Built only with
// -DGUNGNIR_CAN=ON. Not tried on a real bus.
#include "can_link.h"
#include "can2040.h"
#include "can_frames.h"
#include "hal.h"
#include "pins.h"
#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "pico/stdlib.h"
#include <string.h>

#define BITRATE 500000 // PROVISIONAL, must match the case
#define STATUS_MS 100

static struct can2040 bus;
static can_frame_t queue[8];
static volatile uint32_t head, tail;

static void __not_in_flash_func(on_can)(struct can2040 *cd, uint32_t notify, struct can2040_msg *m) {
    (void)cd;
    if (notify != CAN2040_NOTIFY_RX || (m->id & (CAN2040_ID_EFF | CAN2040_ID_RTR))) return;
    if (head - tail >= 8) return;
    can_frame_t *f = &queue[head & 7];
    f->id = (uint16_t)m->id;
    f->len = m->dlc > 8 ? 8 : (uint8_t)m->dlc;
    for (int i = 0; i < 8; i++) f->data[i] = m->data[i];
    __compiler_memory_barrier();
    head = head + 1;
}

static void __not_in_flash_func(on_pio)(void) { can2040_pio_irq_handler(&bus); }

void can_link_init(void) {
    can2040_setup(&bus, 0);
    can2040_callback_config(&bus, on_can);
    irq_set_exclusive_handler(PIO0_IRQ_0, on_pio);
    irq_set_priority(PIO0_IRQ_0, 0);
    irq_set_enabled(PIO0_IRQ_0, true);
    can2040_start(&bus, clock_get_hz(clk_sys), BITRATE, PIN_CAN_RX, PIN_CAN_TX);
}

void can_link_poll(void) {
    static uint32_t t;
    while (tail != head) {
        can_handle(&queue[tail & 7]);
        tail = tail + 1;
    }
    if (hal_ms() - t < STATUS_MS || !can2040_check_transmit(&bus)) return;
    t = hal_ms();
    can_frame_t f;
    can_status(&f);
    struct can2040_msg m = {.id = f.id, .dlc = f.len};
    memcpy(m.data, f.data, 8);
    can2040_transmit(&bus, &m);
}
