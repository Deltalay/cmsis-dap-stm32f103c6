#ifndef DAP_VALIDATE_H
#define DAP_VALIDATE_H

#include <stdint.h>

uint8_t dap_validate_request(const uint8_t packet[64]);

#endif
