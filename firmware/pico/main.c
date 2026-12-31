// Gungnir tracker head. USB serial in, two stepper motors out.
#include "easycomm.h"
#include "hal_pico.h"
#include "head.h"
#include "hardware/watchdog.h"
#include "pico/stdio.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include <stdio.h>
#ifdef GUNGNIR_CAN
#include "can_link.h"
#endif

static void poll_usb(void) {
    static char line[128], reply[4096];
    static size_t n;
    int c;
    while ((c = getchar_timeout_us(0)) >= 0) {
        if (c == '\n' || c == '\r') {
            line[n < sizeof line ? n : 0] = 0; // an overlong line is dropped
            n = 0;
            easycomm_line(line, reply, sizeof reply);
            if (*reply) {
                fputs(reply, stdout);
                fflush(stdout);
            }
            return; // let the head run between lines
        }
        if (n < sizeof line - 1) line[n++] = (char)c;
        else n = sizeof line;
    }
}

int main(void) {
    hal_init();
    stdio_init_all();
    stdio_set_translate_crlf(&stdio_usb, false);
#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif
    head_init();
    hal_start_steps();
#ifdef GUNGNIR_CAN
    can_link_init();
#endif
    // Restarts, with motors off, if either core hangs.
    watchdog_enable(1000, true);
    uint32_t t_head = 0, t_alive = 0;
    for (;;) {
        poll_usb();
        uint32_t now = hal_ms();
        if (now - t_head >= 10) {
            t_head = now;
            head_tick();
        }
#ifdef GUNGNIR_CAN
        can_link_poll();
#endif
        if (now - t_alive >= 20) {
            t_alive = now;
            if (hal_steps_alive()) watchdog_update();
        }
#ifdef PICO_DEFAULT_LED_PIN
        // Slow blink: idle. On: motors on. Fast blink: fault.
        int s = head_status();
        gpio_put(PICO_DEFAULT_LED_PIN, s == 8 ? now / 100 & 1 : s == 1 ? now % 2000 < 100 : 1);
#endif
    }
}
