/*
 * Copyright (c) 2013-2021 ARM Limited. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * ----------------------------------------------------------------------
 *
 * $Date:        16. June 2021
 * $Revision:    V2.1.0
 *
 * Project:      CMSIS-DAP Configuration
 * Title:        DAP_config.h CMSIS-DAP Configuration File for STM32F103C6T6
 *
 *---------------------------------------------------------------------------*/

#ifndef __DAP_CONFIG_H__
#define __DAP_CONFIG_H__

#include "platform.h"
#include "uart.h"
#include <stdint.h>

void Delayms(uint32_t delay);

#ifdef _RTE_
#include "RTE_Components.h"
#include CMSIS_device_header
#else
#if defined(STM32F10X_MD) || defined(STM32F10X_LD)
#include "stm32f10x.h"
#endif
#endif

// =============================================================================
// STM32F103 Raw Direct-Register Fallback Definitions
// =============================================================================
#ifndef RCC_APB2ENR
#define RCC_APB2ENR (*(volatile uint32_t *)0x40021018UL)
#define GPIOA_CRL (*(volatile uint32_t *)0x40010800UL)
#define GPIOA_CRH (*(volatile uint32_t *)0x40010804UL)
#define GPIOA_IDR (*(volatile uint32_t *)0x40010808UL)
#define GPIOA_BSRR (*(volatile uint32_t *)0x40010810UL)
#define GPIOA_BRR (*(volatile uint32_t *)0x40010814UL)
// Bit-band aliases for GPIOA_IDR (0x40010808): single-instruction 0/1 reads
#define GPIOA_IDR_BIT2_BB                                                      \
  (*(volatile uint32_t *)0x42210108UL) // PA2 (SWDIO/TMS)
#define GPIOA_IDR_BIT4_BB                                                      \
  (*(volatile uint32_t *)0x42210110UL) // PA4 (SWCLK/TCK)
#define GPIOA_IDR_BIT6_BB (*(volatile uint32_t *)0x42210118UL)  // PA6 (nRESET)
#define GPIOA_IDR_BIT9_BB (*(volatile uint32_t *)0x42210124UL)  // PA9 (TDI)
#define GPIOA_IDR_BIT10_BB (*(volatile uint32_t *)0x42210128UL) // PA10 (TDO)
#define GPIOB_CRL (*(volatile uint32_t *)0x40010C00UL)
#define GPIOB_CRH (*(volatile uint32_t *)0x40010C04UL)
#define GPIOB_IDR (*(volatile uint32_t *)0x40010C08UL)
#define GPIOB_BSRR (*(volatile uint32_t *)0x40010C10UL)
#define GPIOB_BRR (*(volatile uint32_t *)0x40010C14UL)
#endif

// Compiler inline macro fallback
#ifndef __STATIC_FORCEINLINE
#define __STATIC_FORCEINLINE static inline __attribute__((always_inline))
#endif
#ifndef __WEAK
#define __WEAK __attribute__((weak))
#endif

/* Cached GPIOA_CRL values for single-store SWDIO turnaround (defined in main.c). */
extern uint32_t dap_gpioa_crl_out;
extern uint32_t dap_gpioa_crl_in;

static inline void dap_update_swdio_crl_cache(void) {
  uint32_t base = GPIOA_CRL & ~(0xFUL << (2U * 4U));
  dap_gpioa_crl_out = base | (0x3UL << (2U * 4U));
  dap_gpioa_crl_in = base | (0x4UL << (2U * 4U));
}

//**************************************************************************************************
/**
\defgroup DAP_Config_Debug_gr CMSIS-DAP Debug Unit Information
\ingroup DAP_ConfigIO_gr
@{
*/

/// Processor Clock of the Cortex-M MCU (STM32F103 default is 72 MHz)
#define CPU_CLOCK SYSTEM_CORE_CLOCK_HZ ///< Specifies the CPU Clock in Hz.

/// Number of processor cycles for I/O Port write operations.
#define IO_PORT_WRITE_CYCLES 2U ///< I/O Cycles: 2=default for Cortex-M3.

/// Indicate that Serial Wire Debug (SWD) communication mode is available.
#define DAP_SWD 1 ///< SWD Mode:  1 = available.

/// Indicate that JTAG communication mode is available.
/// JTAG shares the SWD pins (TMS = PA2, TCK = PA4) and borrows the UART pins
/// (TDI = PA9, TDO = PA10). While a JTAG session is connected the UART is off.
#define DAP_JTAG 1 ///< JTAG Mode: 1 = available.

/// Configure maximum number of JTAG devices on the scan chain.
#define DAP_JTAG_DEV_CNT 4U

/// Default communication mode on the Debug Access Port.
#define DAP_DEFAULT_PORT 1U ///< Default Port Mode: 1 = SWD.

/// Default communication speed on the Debug Access Port for SWD mode.
#define DAP_DEFAULT_SWJ_CLOCK 1000000U ///< Default SWD clock frequency in Hz.

/// Maximum Package Size for Full-Speed USB (64 bytes).
#define DAP_PACKET_SIZE 64U ///< Set to 64 for STM32F103 FS-USB.

/// Maximum Package Buffers for Command and Response data.
#define DAP_PACKET_COUNT 8U

/// Disable unused SWO Trace (saves Flash/RAM).
#define SWO_UART 0
#define SWO_MANCHESTER 0
#define SWO_STREAM 0

/// DWT cycle counter used for transfer timestamps and bounded pin waits.
#define TIMESTAMP_CLOCK CPU_CLOCK

/// Target UART on USART1: TXD = PA9, RXD = PA10 (see uart.c).
/// USB COM port (CDC ACM) is the default transport; DAP commands also work.
#define DAP_UART 1
#define DAP_UART_USB_COM_PORT 1
#define DAP_UART_RX_BUFFER_SIZE 256U ///< Must be a power of two.
#define DAP_UART_TX_BUFFER_SIZE 256U ///< Must be a power of two.

/// Target Device parameters
#define TARGET_FIXED 0

static inline uint8_t DAP_CopyString(char *destination, const char *source) {
  uint8_t length = 0U;
  do {
    destination[length] = source[length];
  } while (source[length++] != '\0');
  return length;
}

static inline uint8_t DAP_GetVendorString(char *str) {
  return DAP_CopyString(str, "Open Source");
}

static inline uint8_t DAP_GetProductString(char *str) {
  return DAP_CopyString(str, "STM32F103 CMSIS-DAP");
}

static inline uint8_t DAP_GetSerNumString(char *str) {
  static const char hex[] = "0123456789ABCDEF";
  const volatile uint32_t *uid = (const volatile uint32_t *)0x1FFFF7E8UL;
  uint32_t word;
  uint32_t index;
  uint32_t nibble;
  for (index = 0U; index < 3U; index++) {
    word = uid[index];
    for (nibble = 0U; nibble < 8U; nibble++) {
      str[index * 8U + nibble] = hex[(word >> (28U - nibble * 4U)) & 0x0FU];
    }
  }
  str[24] = '\0';
  return 25U;
}

static inline uint8_t DAP_GetTargetDeviceVendorString(char *str) {
  (void)str;
  return 0U;
}

static inline uint8_t DAP_GetTargetDeviceNameString(char *str) {
  (void)str;
  return 0U;
}

static inline uint8_t DAP_GetTargetBoardVendorString(char *str) {
  (void)str;
  return 0U;
}

static inline uint8_t DAP_GetTargetBoardNameString(char *str) {
  (void)str;
  return 0U;
}

static inline uint8_t DAP_GetProductFirmwareVersionString(char *str) {
  (void)str;
  return 0U;
}

///@}

//**************************************************************************************************
/**
\defgroup DAP_Config_PortIO_gr CMSIS-DAP Hardware I/O Pin Access
\ingroup DAP_ConfigIO_gr
@{
*/

/** Setup JTAG I/O pins: TMS (PA2), TCK (PA4), TDI (PA9), TDO (PA10), nRESET
 * (PA6). PA9/PA10 are also the UART pins, so the UART is stopped and released
 * first. */
static inline void PORT_JTAG_SETUP(void) {
  uart_hw_pins_claim();

  RCC_APB2ENR |= (1UL << 2) | (1UL << 3);

  // Preload idle levels (TMS, TCK, nRESET, TDI high; TDO pull-up) before
  // changing modes.
  GPIOA_BSRR = (1UL << 2) | (1UL << 4) | (1UL << 6) | (1UL << 9) | (1UL << 10);

  // PA2 (TMS) and PA4 (TCK): push-pull 50 MHz; PA6 (nRESET): input pull-up.
  GPIOA_CRL &= ~((0xFUL << (2 * 4)) | (0xFUL << (4 * 4)) | (0xFUL << (6 * 4)));
  GPIOA_CRL |= ((0x3UL << (2 * 4)) | (0x3UL << (4 * 4)) | (0x8UL << (6 * 4)));

  // PA9 (TDI): push-pull 50 MHz output; PA10 (TDO): input with pull-up.
  GPIOA_CRH &= ~((0xFUL << ((9 - 8) * 4)) | (0xFUL << ((10 - 8) * 4)));
  GPIOA_CRH |= ((0x3UL << ((9 - 8) * 4)) | (0x8UL << ((10 - 8) * 4)));

  dap_update_swdio_crl_cache();
}

/** Setup SWD I/O pins: SWCLK (PA4), SWDIO (PA2), and nRESET (PA6). */
static inline void PORT_SWD_SETUP(void) {
  // Give PA9/PA10 back to the UART if a JTAG session had them.
  uart_hw_pins_release();

  // 1. Enable GPIOA and GPIOB Peripheral Clocks
  RCC_APB2ENR |= (1UL << 2) | (1UL << 3);

  // Preload released/high levels before changing pin modes to avoid reset
  // glitches.
  GPIOA_BSRR = (1UL << 2) | (1UL << 4) | (1UL << 6);

  // 2. PA2 (SWDIO) and PA4 (SWCLK): Push-Pull 50 MHz (0x3); PA6 (nRESET): 0x8
  GPIOA_CRL &= ~((0xFUL << (2 * 4)) | (0xFUL << (4 * 4)) | (0xFUL << (6 * 4)));
  GPIOA_CRL |= ((0x3UL << (2 * 4)) | (0x3UL << (4 * 4)) | (0x8UL << (6 * 4)));

  dap_update_swdio_crl_cache();
}

/** Disable JTAG/SWD I/O Pins (Set all to Floating Input / High-Z). */
static inline void PORT_OFF(void) {
  // Release all lines before making PA2, PA4, and PA6 floating inputs.
  GPIOA_BSRR = (1UL << 2) | (1UL << 4) | (1UL << 6);
  GPIOA_CRL &= ~((0xFUL << (2 * 4)) | (0xFUL << (4 * 4)) | (0xFUL << (6 * 4)));
  GPIOA_CRL |= ((0x4UL << (2 * 4)) | (0x4UL << (4 * 4)) | (0x4UL << (6 * 4)));

  dap_update_swdio_crl_cache();

  // Hand PA9/PA10 back to the UART (does nothing if JTAG never had them).
  uart_hw_pins_release();
}

// SWCLK/TCK I/O pin -------------------------------------

__STATIC_FORCEINLINE uint32_t PIN_SWCLK_TCK_IN(void) {
  return GPIOA_IDR_BIT4_BB;
}

__STATIC_FORCEINLINE void PIN_SWCLK_TCK_SET(void) { GPIOA_BSRR = (1UL << 4); }

__STATIC_FORCEINLINE void PIN_SWCLK_TCK_CLR(void) { GPIOA_BRR = (1UL << 4); }

// SWDIO/TMS Pin I/O --------------------------------------

__STATIC_FORCEINLINE uint32_t PIN_SWDIO_TMS_IN(void) {
  return GPIOA_IDR_BIT2_BB;
}

__STATIC_FORCEINLINE void PIN_SWDIO_TMS_SET(void) { GPIOA_BSRR = (1UL << 2); }

__STATIC_FORCEINLINE void PIN_SWDIO_TMS_CLR(void) { GPIOA_BRR = (1UL << 2); }

__STATIC_FORCEINLINE uint32_t PIN_SWDIO_IN(void) { return GPIOA_IDR_BIT2_BB; }

__STATIC_FORCEINLINE void PIN_SWDIO_OUT(uint32_t bit) {
  /* bit=1 -> 1<<2 (SET PA2), bit=0 -> 1<<18 (RESET PA2) */
  GPIOA_BSRR = (1UL << 18) >> ((bit & 1U) << 4);
}

__STATIC_FORCEINLINE void PIN_SWDIO_OUT_ENABLE(void) {
  /* Single store: PA2 -> Output Push-Pull 50MHz (0x3) */
  GPIOA_CRL = dap_gpioa_crl_out;
}

__STATIC_FORCEINLINE void PIN_SWDIO_OUT_DISABLE(void) {
  /* Single store: PA2 -> Input Floating (0x4) */
  GPIOA_CRL = dap_gpioa_crl_in;
}

// TDI / TDO Pin I/O (JTAG only): TDI = PA9, TDO = PA10 ------------

__STATIC_FORCEINLINE uint32_t PIN_TDI_IN(void) { return GPIOA_IDR_BIT9_BB; }

__STATIC_FORCEINLINE void PIN_TDI_OUT(uint32_t bit) {
  /* bit=1 -> 1<<9 (SET PA9), bit=0 -> 1<<25 (RESET PA9) */
  GPIOA_BSRR = (1UL << 25) >> ((bit & 1U) << 4);
}

__STATIC_FORCEINLINE uint32_t PIN_TDO_IN(void) { return GPIOA_IDR_BIT10_BB; }

// nTRST is not wired: reads low, writes are ignored. JTAG resets itself with
// TMS.

__STATIC_FORCEINLINE uint32_t PIN_nTRST_IN(void) { return (0U); }

__STATIC_FORCEINLINE void PIN_nTRST_OUT(uint32_t bit) { (void)bit; }

// nRESET Pin I/O ------------------------------------------

__STATIC_FORCEINLINE uint32_t PIN_nRESET_IN(void) { return GPIOA_IDR_BIT6_BB; }

__STATIC_FORCEINLINE void PIN_nRESET_OUT(uint32_t bit) {
  if (bit & 1U) {
    GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << (6 * 4))) | (0x8UL << (6 * 4));
    GPIOA_BSRR = (1UL << 6);
  } else {
    GPIOA_BRR = (1UL << 6); // Asserted Low (Target held in reset)
    GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << (6 * 4))) |
                (0x3UL << (6 * 4)); // Asserted Low (Target held in reset)
  }
  dap_update_swdio_crl_cache();
}

///@}

//**************************************************************************************************
/**
\defgroup DAP_Config_LEDs_gr CMSIS-DAP Hardware Status LEDs
\ingroup DAP_ConfigIO_gr
@{
*/

#ifndef DAP_ACTIVITY_LED_ACTIVE_LOW
#define DAP_ACTIVITY_LED_ACTIVE_LOW 1
#endif

#ifndef DAP_POWER_LED_ACTIVE_LOW
#define DAP_POWER_LED_ACTIVE_LOW 1
#endif

/** Set the command activity LED on PB8. */
static inline void LED_ACTIVITY_OUT(uint32_t bit) {
#if (DAP_ACTIVITY_LED_ACTIVE_LOW != 0)
  if ((bit & 1U) != 0U) {
    GPIOB_BRR = 1UL << 8;
  } else {
    GPIOB_BSRR = 1UL << 8;
  }
#else
  if ((bit & 1U) != 0U) {
    GPIOB_BSRR = 1UL << 8;
  } else {
    GPIOB_BRR = 1UL << 8;
  }
#endif
}

/* PB8 is an activity LED, not a persistent connected/running indicator. */
static inline void LED_CONNECTED_OUT(uint32_t bit) { (void)bit; }

static inline void LED_RUNNING_OUT(uint32_t bit) { (void)bit; }

///@}

//**************************************************************************************************
/**
\defgroup DAP_Config_Timestamp_gr CMSIS-DAP Timestamp
\ingroup DAP_ConfigIO_gr
@{
*/

static inline uint32_t TIMESTAMP_GET(void) {
  return (*(volatile uint32_t *)0xE0001004UL); // DWT_CYCCNT
}

///@}

//**************************************************************************************************
/**
\defgroup DAP_Config_Initialization_gr CMSIS-DAP Initialization
\ingroup DAP_ConfigIO_gr
@{
*/

/** Setup of the Debug Unit I/O pins and LEDs (called at startup). */
static inline void DAP_SETUP(void) {
  // 1. Enable Clock for GPIOA and GPIOB
  RCC_APB2ENR |= (1UL << 2) | (1UL << 3);

  // 2. Configure PB8 (Activity LED): Output 2MHz Push-Pull (0x2)
  GPIOB_CRH &= ~(0xFUL << ((8 - 8) * 4));
  GPIOB_CRH |= (0x2UL << ((8 - 8) * 4));
  LED_ACTIVITY_OUT(0U);

  // 3. Configure PB12 (Power LED): Output 2MHz Push-Pull (0x2)
  GPIOB_CRH &= ~(0xFUL << ((12 - 8) * 4));
  GPIOB_CRH |= (0x2UL << ((12 - 8) * 4));
#if (DAP_POWER_LED_ACTIVE_LOW != 0)
  GPIOB_BSRR = 1UL << 12;
#else
  GPIOB_BSRR = 1UL << 12;
#endif

  // 4. Enable the Cortex-M3 cycle counter used by CMSIS-DAP timeouts.
  *(volatile uint32_t *)0xE000EDFCUL |= 1UL << 24; // DEMCR.TRCENA
  *(volatile uint32_t *)0xE0001004UL = 0U;         // DWT_CYCCNT
  *(volatile uint32_t *)0xE0001000UL |= 1UL;       // DWT_CTRL.CYCCNTENA

  // 5. Default debug lines to high-impedance until DAP_Connect is called
  PORT_OFF();
}

/** Reset Target Device hook. */
static inline uint8_t RESET_TARGET(void) {
  uint32_t previous_mode;

  RCC_APB2ENR |= 1UL << 2;
  previous_mode = (GPIOA_CRL >> (6U * 4U)) & 0x0FU;
  GPIOA_BSRR = 1UL << 6;
  GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << (6U * 4U))) | (0x7UL << (6U * 4U));

  PIN_nRESET_OUT(0U);
  Delayms(20U);
  PIN_nRESET_OUT(1U);
  Delayms(20U);

  GPIOA_CRL =
      (GPIOA_CRL & ~(0xFUL << (6U * 4U))) | (previous_mode << (6U * 4U));
  dap_update_swdio_crl_cache();
  return 1U;
}

///@}

#endif /* __DAP_CONFIG_H__ */