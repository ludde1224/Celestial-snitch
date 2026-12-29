// The text command language: Easycomm II, the Easycomm III jog and status
// commands, and setup commands that start with "!". See README.md.
#pragma once
#include <stddef.h>

#define FW_VERSION "Gungnir-0.1"

// Runs one line and writes the reply, or "" for none. Changes line.
void easycomm_line(char *line, char *reply, size_t size);
