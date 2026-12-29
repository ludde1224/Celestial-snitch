// PROVISIONAL frames for the link to the Gjallarhorn case. The case's own
// protocol is not decided, so expect the ids and layout to change.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define CAN_ID_POINT 0x5a0  // to head: u16 heading, u16 elevation, 0.01 degree
#define CAN_ID_STOP 0x5a1   // to head: no data
#define CAN_ID_STATUS 0x5a8 // from head: u16 heading, i16 elevation, u8 status, u8 errors

typedef struct { uint16_t id; uint8_t len, data[8]; } can_frame_t;

bool can_handle(const can_frame_t *f); // true if it was for the head
void can_status(can_frame_t *f);
