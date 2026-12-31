#pragma once
#include <stdbool.h>
#include <stdint.h>
void hal_init(void);        // pins and buses, motors off
void hal_start_steps(void); // starts the step generator on the second core
bool hal_steps_alive(void); // true if it has run since the last call
