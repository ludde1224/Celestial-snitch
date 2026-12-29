// Wiring. README.md has the same table with the reasons.
#pragma once
//                         az, el
#define PINS_STEP         { 2,  7}
#define PINS_DIR          { 3,  8}
#define PINS_EN           { 6,  9} // needs 10 k to 3.3 V, so motors stay off at start
#define PINS_TMC_TX       { 0,  4} // uart0, uart1, through 1 k to the driver
#define PINS_TMC_RX       { 1,  5}
#define PINS_SDA          {12, 14} // i2c0, i2c1
#define PINS_SCL          {13, 15}
#define PIN_CAN_RX 16
#define PIN_CAN_TX 17
