#ifndef UART_H
#define UART_H

#include <stdint.h>

/*
 * USART1 driver for STM32F103C6:  TXD = PA9,  RXD = PA10.
 *
 * Interrupt driven, ring buffered. The CMSIS-DAP UART commands
 * (UART_Transport/Configure/Control/Status/Transfer) in uart.c sit on top of
 * this low-level API.
 */

#define UART_PARITY_NONE 0U
#define UART_PARITY_EVEN 1U
#define UART_PARITY_ODD  2U

typedef struct {
  uint32_t baudrate;
  uint8_t data_bits;   /* 7 or 8 (5/6 are not supported by the hardware) */
  uint8_t parity;      /* UART_PARITY_xxx; 7 data bits requires parity   */
  uint8_t stop_bits;   /* 1 or 2                                         */
} uart_config_t;

/* Call once at startup. Clocks USART1, leaves PA9/PA10 as floating inputs. */
void uart_hw_init(void);

/*
 * Apply a line configuration. Returns 0 on success or a mask of
 * DAP_UART_CFG_ERROR_xxx bits. *actual_baud is the achieved baudrate, or 0
 * if the baudrate cannot be generated.
 */
uint8_t uart_hw_configure(const uart_config_t *config, uint32_t *actual_baud);

/* Enabling flushes the matching buffer. Needs a successful configure first. */
uint8_t uart_hw_rx_enable(uint8_t enable);
uint8_t uart_hw_tx_enable(uint8_t enable);
uint8_t uart_hw_rx_enabled(void);
uint8_t uart_hw_tx_enabled(void);

void uart_hw_rx_flush(void);
void uart_hw_tx_flush(void);

/* Queue bytes for transmission. Returns how many were accepted. */
uint16_t uart_hw_write(const uint8_t *data, uint16_t length);
/* Copy received bytes out. Returns how many were copied. */
uint16_t uart_hw_read(uint8_t *destination, uint16_t max_length);

uint16_t uart_hw_rx_count(void);
uint16_t uart_hw_tx_count(void);

/*
 * PA9/PA10 can be borrowed for JTAG (TDI/TDO). Claiming stops the UART and
 * keeps it from touching the pins; releasing hands the pins back and the UART
 * must be enabled again by its owner. Both are safe to call at any time.
 */
void uart_hw_pins_claim(void);
void uart_hw_pins_release(void);
uint8_t uart_hw_pins_available(void);

/* Returns and clears DAP_UART_STATUS_RX_DATA_LOST/FRAMING/PARITY flags. */
uint8_t uart_hw_take_errors(void);

#endif