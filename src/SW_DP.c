/*
 * Copyright (c) 2013-2017 ARM Limited. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "DAP_config.h"
#include "DAP.h"

#define PIN_SWCLK_SET PIN_SWCLK_TCK_SET
#define PIN_SWCLK_CLR PIN_SWCLK_TCK_CLR

#define SW_CLOCK_CYCLE()                \
  PIN_SWCLK_CLR();                      \
  PIN_DELAY();                          \
  PIN_SWCLK_SET();                      \
  PIN_DELAY()

#define SW_WRITE_BIT(bit)               \
  PIN_SWDIO_OUT(bit);                   \
  PIN_SWCLK_CLR();                      \
  PIN_DELAY();                          \
  PIN_SWCLK_SET();                      \
  PIN_DELAY()

#define SW_READ_BIT(bit)                \
  PIN_SWCLK_CLR();                      \
  PIN_DELAY();                          \
  bit = PIN_SWDIO_IN();                 \
  PIN_SWCLK_SET();                      \
  PIN_DELAY()

#define PIN_DELAY() PIN_DELAY_SLOW(DAP_Data.clock_delay)

void SWJ_Sequence(uint32_t count, const uint8_t *data) {
  uint32_t value = 0U;
  uint32_t remaining = 0U;

  while (count-- != 0U) {
    if (remaining == 0U) {
      value = *data++;
      remaining = 8U;
    }
    if ((value & 1U) != 0U) {
      PIN_SWDIO_TMS_SET();
    } else {
      PIN_SWDIO_TMS_CLR();
    }
    SW_CLOCK_CYCLE();
    value >>= 1;
    remaining--;
  }
}

void SWD_Sequence(uint32_t info, const uint8_t *swdo, uint8_t *swdi) {
  uint32_t value;
  uint32_t bit;
  uint32_t count = info & SWD_SEQUENCE_CLK;
  uint32_t index;

  if (count == 0U) {
    count = 64U;
  }

  if ((info & SWD_SEQUENCE_DIN) != 0U) {
    while (count != 0U) {
      value = 0U;
      for (index = 8U; (index != 0U) && (count != 0U); index--, count--) {
        SW_READ_BIT(bit);
        value >>= 1;
        value |= bit << 7;
      }
      value >>= index;
      *swdi++ = (uint8_t)value;
    }
  } else {
    while (count != 0U) {
      value = *swdo++;
      for (index = 8U; (index != 0U) && (count != 0U); index--, count--) {
        SW_WRITE_BIT(value);
        value >>= 1;
      }
    }
  }
}

#define SWD_TRANSFER_FUNCTION(speed)                                            \
static uint8_t SWD_Transfer##speed(uint32_t request, uint32_t *data) {          \
  uint32_t ack;                                                                 \
  uint32_t bit;                                                                 \
  uint32_t value;                                                               \
  uint32_t parity;                                                              \
  uint32_t count;                                                               \
                                                                                \
  parity = 0U;                                                                  \
  SW_WRITE_BIT(1U);                                                             \
  bit = request >> 0;                                                           \
  SW_WRITE_BIT(bit);                                                            \
  parity += bit;                                                                \
  bit = request >> 1;                                                           \
  SW_WRITE_BIT(bit);                                                            \
  parity += bit;                                                                \
  bit = request >> 2;                                                           \
  SW_WRITE_BIT(bit);                                                            \
  parity += bit;                                                                \
  bit = request >> 3;                                                           \
  SW_WRITE_BIT(bit);                                                            \
  parity += bit;                                                                \
  SW_WRITE_BIT(parity);                                                         \
  SW_WRITE_BIT(0U);                                                             \
  SW_WRITE_BIT(1U);                                                             \
                                                                                \
  PIN_SWDIO_OUT_DISABLE();                                                      \
  for (count = DAP_Data.swd_conf.turnaround; count != 0U; count--) {            \
    SW_CLOCK_CYCLE();                                                           \
  }                                                                             \
                                                                                \
  SW_READ_BIT(bit);                                                             \
  ack = bit << 0;                                                               \
  SW_READ_BIT(bit);                                                             \
  ack |= bit << 1;                                                              \
  SW_READ_BIT(bit);                                                             \
  ack |= bit << 2;                                                              \
                                                                                \
  if (ack == DAP_TRANSFER_OK) {                                                 \
    if ((request & DAP_TRANSFER_RnW) != 0U) {                                   \
      value = 0U;                                                               \
      parity = 0U;                                                              \
      for (count = 32U; count != 0U; count--) {                                 \
        SW_READ_BIT(bit);                                                       \
        parity += bit;                                                          \
        value >>= 1;                                                            \
        value |= bit << 31;                                                     \
      }                                                                         \
      SW_READ_BIT(bit);                                                         \
      if (((parity ^ bit) & 1U) != 0U) {                                        \
        ack = DAP_TRANSFER_ERROR;                                               \
      }                                                                         \
      if (data != 0) {                                                          \
        *data = value;                                                          \
      }                                                                         \
      for (count = DAP_Data.swd_conf.turnaround; count != 0U; count--) {        \
        SW_CLOCK_CYCLE();                                                       \
      }                                                                         \
      PIN_SWDIO_OUT_ENABLE();                                                   \
    } else {                                                                    \
      for (count = DAP_Data.swd_conf.turnaround; count != 0U; count--) {        \
        SW_CLOCK_CYCLE();                                                       \
      }                                                                         \
      PIN_SWDIO_OUT_ENABLE();                                                   \
      value = *data;                                                            \
      parity = 0U;                                                              \
      for (count = 32U; count != 0U; count--) {                                 \
        SW_WRITE_BIT(value);                                                    \
        parity += value;                                                        \
        value >>= 1;                                                            \
      }                                                                         \
      SW_WRITE_BIT(parity);                                                     \
    }                                                                           \
    if ((request & DAP_TRANSFER_TIMESTAMP) != 0U) {                             \
      DAP_Data.timestamp = TIMESTAMP_GET();                                     \
    }                                                                           \
    count = DAP_Data.transfer.idle_cycles;                                      \
    if (count != 0U) {                                                          \
      PIN_SWDIO_OUT(0U);                                                        \
      for (; count != 0U; count--) {                                            \
        SW_CLOCK_CYCLE();                                                       \
      }                                                                         \
    }                                                                           \
    PIN_SWDIO_OUT(1U);                                                          \
    return (uint8_t)ack;                                                        \
  }                                                                             \
                                                                                \
  if ((ack == DAP_TRANSFER_WAIT) || (ack == DAP_TRANSFER_FAULT)) {              \
    if ((DAP_Data.swd_conf.data_phase != 0U) &&                                 \
        ((request & DAP_TRANSFER_RnW) != 0U)) {                                 \
      for (count = 33U; count != 0U; count--) {                                 \
        SW_CLOCK_CYCLE();                                                       \
      }                                                                         \
    }                                                                           \
    for (count = DAP_Data.swd_conf.turnaround; count != 0U; count--) {          \
      SW_CLOCK_CYCLE();                                                         \
    }                                                                           \
    PIN_SWDIO_OUT_ENABLE();                                                     \
    if ((DAP_Data.swd_conf.data_phase != 0U) &&                                 \
        ((request & DAP_TRANSFER_RnW) == 0U)) {                                 \
      PIN_SWDIO_OUT(0U);                                                        \
      for (count = 33U; count != 0U; count--) {                                 \
        SW_CLOCK_CYCLE();                                                       \
      }                                                                         \
    }                                                                           \
    PIN_SWDIO_OUT(1U);                                                          \
    return (uint8_t)ack;                                                        \
  }                                                                             \
                                                                                \
  for (count = DAP_Data.swd_conf.turnaround + 33U; count != 0U; count--) {      \
    SW_CLOCK_CYCLE();                                                           \
  }                                                                             \
  PIN_SWDIO_OUT_ENABLE();                                                       \
  PIN_SWDIO_OUT(1U);                                                            \
  return (uint8_t)ack;                                                          \
}

#undef PIN_DELAY
#define PIN_DELAY() PIN_DELAY_FAST()
SWD_TRANSFER_FUNCTION(Fast)

#undef PIN_DELAY
#define PIN_DELAY() PIN_DELAY_SLOW(DAP_Data.clock_delay)
SWD_TRANSFER_FUNCTION(Slow)

uint8_t SWD_Transfer(uint32_t request, uint32_t *data) {
  if (DAP_Data.fast_clock != 0U) {
    return SWD_TransferFast(request, data);
  }
  return SWD_TransferSlow(request, data);
}
