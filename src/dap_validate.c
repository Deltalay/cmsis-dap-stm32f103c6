#include <stdint.h>

#include "DAP_config.h"
#include "DAP.h"
#include "dap_validate.h"


#define PACKET_SIZE 64U

typedef struct {
  uint16_t consumed;
  uint16_t response;
  uint8_t valid;
} command_size_t;

static uint8_t fits(uint16_t offset, uint16_t amount) {
  return ((offset + amount) <= PACKET_SIZE) ? 1U : 0U;
}

static uint16_t info_response_size(uint8_t id) {
  switch (id) {
  case DAP_ID_VENDOR:
    return 14U;
  case DAP_ID_PRODUCT:
    return 22U;
  case DAP_ID_SER_NUM:
    return 27U;
  case DAP_ID_DAP_FW_VER:
    return 8U;
  case DAP_ID_CAPABILITIES:
    return 4U;
  case DAP_ID_TIMESTAMP_CLOCK:
    return 6U;
  case DAP_ID_PACKET_COUNT:
    return 3U;
  case DAP_ID_PACKET_SIZE:
    return 4U;
#if (DAP_UART != 0)
  case DAP_ID_UART_RX_BUFFER_SIZE:
  case DAP_ID_UART_TX_BUFFER_SIZE:
    return 6U;
#endif
  default:
    return 2U;
  }
}

static command_size_t invalid_size(void) {
  command_size_t size = {0U, 0U, 0U};
  return size;
}

static command_size_t fixed_size(uint16_t consumed, uint16_t response) {
  command_size_t size = {consumed, response, 1U};
  return size;
}

static command_size_t validate_transfer(const uint8_t *packet,
                                        uint16_t offset) {
  uint16_t position;
  uint16_t response = 3U;
  uint16_t index;
  uint8_t count;
  uint8_t request;

  if (fits(offset, 3U) == 0U) {
    return invalid_size();
  }

  count = packet[offset + 2U];
  position = offset + 3U;
  for (index = 0U; index < count; index++) {
    if (fits(position, 1U) == 0U) {
      return invalid_size();
    }
    request = packet[position++];

    if ((request & DAP_TRANSFER_RnW) != 0U) {
      if ((request & DAP_TRANSFER_MATCH_VALUE) != 0U) {
        if (((request & DAP_TRANSFER_TIMESTAMP) != 0U) ||
            (fits(position, 4U) == 0U)) {
          return invalid_size();
        }
        position += 4U;
      } else {
        response += 4U;
        if ((request & DAP_TRANSFER_TIMESTAMP) != 0U) {
          response += 4U;
        }
      }
    } else {
      if (fits(position, 4U) == 0U) {
        return invalid_size();
      }
      position += 4U;
      if ((request & DAP_TRANSFER_MATCH_MASK) != 0U) {
        if ((request & DAP_TRANSFER_TIMESTAMP) != 0U) {
          return invalid_size();
        }
      } else if ((request & DAP_TRANSFER_TIMESTAMP) != 0U) {
        response += 4U;
      }
    }

    if (response > PACKET_SIZE) {
      return invalid_size();
    }
  }

  return fixed_size(position - offset, response);
}

static command_size_t validate_transfer_block(const uint8_t *packet,
                                              uint16_t offset) {
  uint16_t count;
  uint32_t consumed;
  uint32_t response;
  uint8_t request;

  if (fits(offset, 5U) == 0U) {
    return invalid_size();
  }

  count = (uint16_t)packet[offset + 2U] | ((uint16_t)packet[offset + 3U] << 8);
  request = packet[offset + 4U];
  consumed = 5U;
  response = 4U;

  if ((request & DAP_TRANSFER_RnW) != 0U) {
    response += count * 4U;
  } else {
    consumed += count * 4U;
  }

  if ((consumed > PACKET_SIZE) || (response > PACKET_SIZE) ||
      (fits(offset, (uint16_t)consumed) == 0U)) {
    return invalid_size();
  }
  return fixed_size((uint16_t)consumed, (uint16_t)response);
}

static command_size_t validate_swd_sequence(const uint8_t *packet,
                                            uint16_t offset) {
  uint16_t position;
  uint16_t response = 2U;
  uint16_t bytes;
  uint16_t index;
  uint8_t count;
  uint8_t info;

  if (fits(offset, 2U) == 0U) {
    return invalid_size();
  }

  count = packet[offset + 1U];
  position = offset + 2U;
  for (index = 0U; index < count; index++) {
    if (fits(position, 1U) == 0U) {
      return invalid_size();
    }
    info = packet[position++];
    bytes = info & SWD_SEQUENCE_CLK;
    if (bytes == 0U) {
      bytes = 64U;
    }
    bytes = (uint16_t)((bytes + 7U) / 8U);

    if ((info & SWD_SEQUENCE_DIN) != 0U) {
      response += bytes;
    } else {
      if (fits(position, bytes) == 0U) {
        return invalid_size();
      }
      position += bytes;
    }
    if (response > PACKET_SIZE) {
      return invalid_size();
    }
  }

  return fixed_size(position - offset, response);
}

static command_size_t validate_jtag_sequence(const uint8_t *packet,
                                             uint16_t offset) {
  uint16_t position;
  uint16_t response = 2U;
  uint16_t bytes;
  uint16_t index;
  uint8_t count;
  uint8_t info;

  if (fits(offset, 2U) == 0U) {
    return invalid_size();
  }
  count = packet[offset + 1U];
  position = offset + 2U;

  for (index = 0U; index < count; index++) {
    if (fits(position, 1U) == 0U) {
      return invalid_size();
    }
    info = packet[position++];
    bytes = info & JTAG_SEQUENCE_TCK;
    if (bytes == 0U) {
      bytes = 64U;
    }
    bytes = (uint16_t)((bytes + 7U) / 8U);
    if (fits(position, bytes) == 0U) {
      return invalid_size();
    }
    position += bytes;
#if (DAP_JTAG != 0)
    if ((info & JTAG_SEQUENCE_TDO) != 0U) {
      response += bytes; /* captured TDO data is returned */
    }
#endif
    if (response > PACKET_SIZE) {
      return invalid_size();
    }
  }

  return fixed_size(position - offset, response);
}

static command_size_t validate_command(const uint8_t *packet, uint16_t offset) {
  uint16_t count;

  if (fits(offset, 1U) == 0U) {
    return invalid_size();
  }

  switch (packet[offset]) {
  case ID_DAP_Info:
    if (fits(offset, 2U) == 0U) {
      return invalid_size();
    }
    return fixed_size(2U, info_response_size(packet[offset + 1U]));

  case ID_DAP_HostStatus:
    return (fits(offset, 3U) != 0U) ? fixed_size(3U, 2U) : invalid_size();
  case ID_DAP_Connect:
    return (fits(offset, 2U) != 0U) ? fixed_size(2U, 2U) : invalid_size();
  case ID_DAP_Disconnect:
    return fixed_size(1U, 2U);
  case ID_DAP_TransferConfigure:
    return (fits(offset, 6U) != 0U) ? fixed_size(6U, 2U) : invalid_size();
  case ID_DAP_Transfer:
    return validate_transfer(packet, offset);
  case ID_DAP_TransferBlock:
    return validate_transfer_block(packet, offset);
  case ID_DAP_WriteABORT:
    return (fits(offset, 6U) != 0U) ? fixed_size(6U, 2U) : invalid_size();
  case ID_DAP_Delay:
    return (fits(offset, 3U) != 0U) ? fixed_size(3U, 2U) : invalid_size();
  case ID_DAP_ResetTarget:
    return fixed_size(1U, 3U);
  case ID_DAP_SWJ_Pins:
    return (fits(offset, 7U) != 0U) ? fixed_size(7U, 2U) : invalid_size();
  case ID_DAP_SWJ_Clock:
    return (fits(offset, 5U) != 0U) ? fixed_size(5U, 2U) : invalid_size();
  case ID_DAP_SWJ_Sequence:
    if (fits(offset, 2U) == 0U) {
      return invalid_size();
    }
    count = packet[offset + 1U];
    if (count == 0U) {
      count = 256U;
    }
    count = (uint16_t)((count + 7U) / 8U);
    return (fits(offset, 2U + count) != 0U) ? fixed_size(2U + count, 2U)
                                            : invalid_size();
  case ID_DAP_SWD_Configure:
    return (fits(offset, 2U) != 0U) ? fixed_size(2U, 2U) : invalid_size();
  case ID_DAP_SWD_Sequence:
    return validate_swd_sequence(packet, offset);
  case ID_DAP_JTAG_Sequence:
    return validate_jtag_sequence(packet, offset);
  case ID_DAP_JTAG_Configure:
    if (fits(offset, 2U) == 0U) {
      return invalid_size();
    }
    count = packet[offset + 1U];
#if (DAP_JTAG != 0)
    /* The DAP code stores one table entry per device with no bounds check. */
    if (count > DAP_JTAG_DEV_CNT) {
      return invalid_size();
    }
#endif
    return (fits(offset, 2U + count) != 0U) ? fixed_size(2U + count, 2U)
                                            : invalid_size();
  case ID_DAP_JTAG_IDCODE:
#if (DAP_JTAG != 0)
    return (fits(offset, 2U) != 0U) ? fixed_size(2U, 6U) : invalid_size();
#else
    return (fits(offset, 2U) != 0U) ? fixed_size(2U, 2U) : invalid_size();
#endif
#if (DAP_UART != 0)
  case ID_DAP_UART_Transport:
    return (fits(offset, 2U) != 0U) ? fixed_size(2U, 2U) : invalid_size();
  case ID_DAP_UART_Configure:
    return (fits(offset, 6U) != 0U) ? fixed_size(6U, 6U) : invalid_size();
  case ID_DAP_UART_Control:
    return (fits(offset, 2U) != 0U) ? fixed_size(2U, 2U) : invalid_size();
  case ID_DAP_UART_Status:
    return fixed_size(1U, 10U);
  case ID_DAP_UART_Transfer:
    if (fits(offset, 5U) == 0U) {
      return invalid_size();
    }
    count = (uint16_t)packet[offset + 1U] |
            ((uint16_t)packet[offset + 2U] << 8); /* Rx count */
    {
      uint16_t tx = (uint16_t)packet[offset + 3U] |
                    ((uint16_t)packet[offset + 4U] << 8); /* Tx count */
      if ((count > PACKET_SIZE) || (tx > PACKET_SIZE) ||
          (fits(offset, 5U + tx) == 0U) || ((6U + count) > PACKET_SIZE)) {
        return invalid_size();
      }
      return fixed_size(5U + tx, 6U + count);
    }
#endif
  default:
    return fixed_size(1U, 1U);
  }
}

uint8_t dap_validate_request(const uint8_t packet[64]) {
  command_size_t size;
  uint16_t position;
  uint16_t response;
  uint16_t index;
  uint8_t count;

  if (packet[0] != ID_DAP_ExecuteCommands) {
    size = validate_command(packet, 0U);
    return (size.valid != 0U && size.response <= PACKET_SIZE) ? 1U : 0U;
  }

  count = packet[1];
  position = 2U;
  response = 2U;
  for (index = 0U; index < count; index++) {
    size = validate_command(packet, position);
    if (size.valid == 0U) {
      return 0U;
    }
    position += size.consumed;
    response += size.response;
    if ((position > PACKET_SIZE) || (response > PACKET_SIZE)) {
      return 0U;
    }
  }

  return 1U;
}
