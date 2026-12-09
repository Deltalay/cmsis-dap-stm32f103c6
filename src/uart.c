#include <stdint.h>

#include "DAP_config.h"   /* before DAP.h: DAP.h tests DAP_SWD / DAP_JTAG */
#include "DAP.h"
#include "platform.h"
#include "uart.h"

#if (DAP_UART != 0)

/* ------------------------------------------------------------------------- */
/* Hardware definitions (raw registers, independent of any vendor header)    */
/* ------------------------------------------------------------------------- */

#define U_REG32(address)  (*(volatile uint32_t *)(address))

#define U_RCC_APB2ENR     U_REG32(0x40021018UL)
#define U_GPIOA_CRH       U_REG32(0x40010804UL)
#define U_GPIOA_BSRR      U_REG32(0x40010810UL)

#define U_USART1_SR       U_REG32(0x40013800UL)
#define U_USART1_DR       U_REG32(0x40013804UL)
#define U_USART1_BRR      U_REG32(0x40013808UL)
#define U_USART1_CR1      U_REG32(0x4001380CUL)
#define U_USART1_CR2      U_REG32(0x40013810UL)
#define U_USART1_CR3      U_REG32(0x40013814UL)

#define U_NVIC_ISER1      U_REG32(0xE000E104UL)
#define U_NVIC_ICPR1      U_REG32(0xE000E284UL)
#define USART1_IRQ_BIT    (1UL << (37U - 32U))

#define RCC_IOPAEN        (1UL << 2)
#define RCC_USART1EN      (1UL << 14)

#define SR_PE             (1UL << 0)
#define SR_FE             (1UL << 1)
#define SR_NE             (1UL << 2)
#define SR_ORE            (1UL << 3)
#define SR_RXNE           (1UL << 5)
#define SR_TC             (1UL << 6)
#define SR_TXE            (1UL << 7)

#define CR1_RE            (1UL << 2)
#define CR1_TE            (1UL << 3)
#define CR1_RXNEIE        (1UL << 5)
#define CR1_TXEIE         (1UL << 7)
#define CR1_PS            (1UL << 9)
#define CR1_PCE           (1UL << 10)
#define CR1_M             (1UL << 12)
#define CR1_UE            (1UL << 13)

#define CR2_STOP_2        (2UL << 12)

/* PA9 = TXD, PA10 = RXD (CRH nibble = pin - 8). */
#define TXD_SHIFT         ((9U - 8U) * 4U)
#define RXD_SHIFT         ((10U - 8U) * 4U)
#define PIN_AF_PP_50MHZ   0xBUL   /* CNF=10, MODE=11 */
#define PIN_INPUT_FLOAT   0x4UL   /* CNF=01, MODE=00 */
#define PIN_INPUT_PULL    0x8UL   /* CNF=10, MODE=00 (pull-up via ODR) */

/* ------------------------------------------------------------------------- */
/* Buffers and state                                                         */
/* ------------------------------------------------------------------------- */

#define RX_MASK ((uint16_t)(DAP_UART_RX_BUFFER_SIZE - 1U))
#define TX_MASK ((uint16_t)(DAP_UART_TX_BUFFER_SIZE - 1U))

_Static_assert((DAP_UART_RX_BUFFER_SIZE & (DAP_UART_RX_BUFFER_SIZE - 1U)) == 0U,
               "DAP_UART_RX_BUFFER_SIZE must be a power of two");
_Static_assert((DAP_UART_TX_BUFFER_SIZE & (DAP_UART_TX_BUFFER_SIZE - 1U)) == 0U,
               "DAP_UART_TX_BUFFER_SIZE must be a power of two");
_Static_assert(DAP_UART_RX_BUFFER_SIZE <= 32768U, "RX buffer too large");
_Static_assert(DAP_UART_TX_BUFFER_SIZE <= 32768U, "TX buffer too large");

#define COMPILER_BARRIER() __asm volatile ("" ::: "memory")

/*
 * Single producer / single consumer rings. One slot is kept free, so the
 * usable capacity is size - 1.
 *   RX: ISR writes rx_head,  application writes rx_tail.
 *   TX: application writes tx_head, ISR writes tx_tail.
 */
static uint8_t rx_buffer[DAP_UART_RX_BUFFER_SIZE];
static uint8_t tx_buffer[DAP_UART_TX_BUFFER_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint16_t tx_head;
static volatile uint16_t tx_tail;

static volatile uint8_t rx_errors;   /* DAP_UART_STATUS_* error bits */
static volatile uint8_t rx_enabled;
static volatile uint8_t tx_enabled;
static volatile uint8_t pins_claimed;   /* JTAG owns PA9/PA10 */
static volatile uint8_t rx_data_mask = 0xFFU;
static uint8_t configured;
static uint32_t frame_cr1;           /* M / PCE / PS bits of the frame format */

/* ------------------------------------------------------------------------- */
/* Low-level driver                                                          */
/* ------------------------------------------------------------------------- */

/* Must be called with interrupts disabled. */
static void uart_apply(void) {
  uint32_t cr1 = frame_cr1;
  uint32_t crh = U_GPIOA_CRH;

  if (pins_claimed != 0U) {
    U_USART1_CR1 = 0U;             /* UART off; leave PA9/PA10 to JTAG */
    return;
  }

  if (rx_enabled != 0U) {
    cr1 |= CR1_RE | CR1_RXNEIE;
  }
  if (tx_enabled != 0U) {
    cr1 |= CR1_TE;
    if (tx_head != tx_tail) {
      cr1 |= CR1_TXEIE;
    }
  }
  if ((rx_enabled != 0U) || (tx_enabled != 0U)) {
    cr1 |= CR1_UE;
  }

  /* Pins: only drive/pull when the matching direction is enabled. */
  crh &= ~((0xFUL << TXD_SHIFT) | (0xFUL << RXD_SHIFT));
  crh |= ((tx_enabled != 0U) ? PIN_AF_PP_50MHZ : PIN_INPUT_FLOAT) << TXD_SHIFT;
  crh |= ((rx_enabled != 0U) ? PIN_INPUT_PULL : PIN_INPUT_FLOAT) << RXD_SHIFT;
  U_GPIOA_BSRR = 1UL << 10;   /* PA10 ODR = 1 -> pull-up when in pull mode */

  if (tx_enabled != 0U) {
    /* Start the USART first (its TX output idles high), then give it the
     * pin, so PA9 never shows a false start bit to the target. */
    U_USART1_CR1 = cr1;
    U_GPIOA_CRH = crh;
  } else {
    U_GPIOA_CRH = crh;
    U_USART1_CR1 = cr1;
  }
}

/* Let a byte that is already being shifted out finish before the USART is
 * reconfigured or switched off. No new byte is loaded meanwhile. The wait is
 * bounded (about 25 ms or more, longer than one character at 1.1 kbaud). */
static void uart_tx_settle(void) {
  uint32_t cr1 = U_USART1_CR1;
  uint32_t primask;
  uint32_t guard = 600000UL;

  if (((cr1 & CR1_UE) == 0U) || ((cr1 & CR1_TE) == 0U)) {
    return;
  }
  primask = platform_irq_save();
  U_USART1_CR1 &= ~CR1_TXEIE;
  platform_irq_restore(primask);
  while (((U_USART1_SR & SR_TC) == 0U) && (guard != 0U)) {
    guard--;
  }
}

void uart_hw_init(void) {
  uint32_t primask = platform_irq_save();

  U_RCC_APB2ENR |= RCC_IOPAEN | RCC_USART1EN;

  U_USART1_CR1 = 0U;
  U_USART1_CR2 = 0U;
  U_USART1_CR3 = 0U;

  rx_head = rx_tail = 0U;
  tx_head = tx_tail = 0U;
  rx_errors = 0U;
  rx_enabled = 0U;
  tx_enabled = 0U;
  pins_claimed = 0U;
  rx_data_mask = 0xFFU;
  configured = 0U;
  frame_cr1 = 0U;

  uart_apply();

  U_NVIC_ICPR1 = USART1_IRQ_BIT;
  U_NVIC_ISER1 = USART1_IRQ_BIT;

  platform_irq_restore(primask);
}

uint8_t uart_hw_configure(const uart_config_t *config, uint32_t *actual_baud) {
  uint8_t errors = 0U;
  uint32_t cr1 = 0U;
  uint32_t cr2 = 0U;
  uint32_t divider = 0U;
  uint32_t actual = 0U;
  uint32_t primask;
  uint8_t mask = 0xFFU;

  /*
   * STM32 word length includes the parity bit (M=0: 8 bits, M=1: 9 bits):
   *   8N -> M=0, PCE=0      8E/8O -> M=1, PCE=1      7E/7O -> M=0, PCE=1
   * 5 and 6 data bits, and 7N, cannot be produced by the peripheral.
   */
  if (config->parity > UART_PARITY_ODD) {
    errors |= DAP_UART_CFG_ERROR_PARITY;
  }
  if (config->data_bits == 8U) {
    if (config->parity != UART_PARITY_NONE) {
      cr1 |= CR1_M;
    }
  } else if (config->data_bits == 7U) {
    if (config->parity == UART_PARITY_NONE) {
      errors |= DAP_UART_CFG_ERROR_DATA_BITS;
    }
    mask = 0x7FU;
  } else {
    errors |= DAP_UART_CFG_ERROR_DATA_BITS;
  }
  if (config->parity != UART_PARITY_NONE) {
    cr1 |= CR1_PCE;
    if (config->parity == UART_PARITY_ODD) {
      cr1 |= CR1_PS;
    }
  }
  if (config->stop_bits == 2U) {
    cr2 |= CR2_STOP_2;
  } else if (config->stop_bits != 1U) {
    errors |= DAP_UART_CFG_ERROR_STOP_BITS;
  }

  /* USART1 sits on APB2 = HCLK, 16x oversampling: BRR = fPCLK2 / baud. */
  if ((config->baudrate != 0U) && (config->baudrate <= SYSTEM_CORE_CLOCK_HZ)) {
    divider = (SYSTEM_CORE_CLOCK_HZ + (config->baudrate / 2U)) /
              config->baudrate;
    if ((divider < 16U) || (divider > 0xFFFFU)) {
      divider = 0U;
    }
  }
  if (divider != 0U) {
    actual = (SYSTEM_CORE_CLOCK_HZ + (divider / 2U)) / divider;
  }
  if (actual_baud != 0) {
    *actual_baud = actual;
  }

  if ((errors != 0U) || (divider == 0U)) {
    return errors;   /* hardware untouched on a bad request */
  }

  uart_tx_settle();
  primask = platform_irq_save();
  U_USART1_CR1 = 0U;                 /* UE=0 while changing frame format */
  U_USART1_BRR = divider;
  U_USART1_CR2 = cr2;
  frame_cr1 = cr1;
  rx_data_mask = mask;
  configured = 1U;
  uart_apply();
  platform_irq_restore(primask);
  return 0U;
}

uint8_t uart_hw_rx_enable(uint8_t enable) {
  uint32_t primask;

  if ((enable != 0U) && ((configured == 0U) || (pins_claimed != 0U))) {
    return 0U;
  }
  primask = platform_irq_save();
  if (enable != 0U) {
    rx_tail = rx_head;
    rx_errors = 0U;
    (void)U_USART1_SR;               /* clear stale RXNE/error flags */
    (void)U_USART1_DR;
  }
  rx_enabled = (enable != 0U) ? 1U : 0U;
  uart_apply();
  platform_irq_restore(primask);
  return 1U;
}

uint8_t uart_hw_tx_enable(uint8_t enable) {
  uint32_t primask;

  if ((enable != 0U) && ((configured == 0U) || (pins_claimed != 0U))) {
    return 0U;
  }
  if (enable == 0U) {
    uart_tx_settle();                /* let the byte in flight finish */
  }
  primask = platform_irq_save();
  tx_head = tx_tail;                 /* enabling or disabling drops queued data */
  tx_enabled = (enable != 0U) ? 1U : 0U;
  uart_apply();
  platform_irq_restore(primask);
  return 1U;
}

void uart_hw_pins_claim(void) {
  uint32_t primask = platform_irq_save();

  if (pins_claimed == 0U) {
    pins_claimed = 1U;
    rx_enabled = 0U;
    tx_enabled = 0U;
    rx_tail = rx_head;
    tx_head = tx_tail;
    rx_errors = 0U;
    U_USART1_CR1 = 0U;
  }
  platform_irq_restore(primask);
}

void uart_hw_pins_release(void) {
  uint32_t primask = platform_irq_save();

  if (pins_claimed != 0U) {
    pins_claimed = 0U;
    uart_apply();                  /* UART stays off; pins return to floating inputs */
  }
  platform_irq_restore(primask);
}

uint8_t uart_hw_pins_available(void) {
  return (pins_claimed == 0U) ? 1U : 0U;
}

uint8_t uart_hw_rx_enabled(void) {
  return rx_enabled;
}

uint8_t uart_hw_tx_enabled(void) {
  return tx_enabled;
}

void uart_hw_rx_flush(void) {
  uint32_t primask = platform_irq_save();
  rx_tail = rx_head;
  platform_irq_restore(primask);
}

void uart_hw_tx_flush(void) {
  uint32_t primask = platform_irq_save();
  tx_head = tx_tail;
  U_USART1_CR1 &= ~CR1_TXEIE;
  platform_irq_restore(primask);
}

uint16_t uart_hw_write(const uint8_t *data, uint16_t length) {
  uint16_t head = tx_head;
  uint16_t count = 0U;
  uint16_t next;
  uint32_t primask;

  if (tx_enabled == 0U) {
    return 0U;
  }
  while (count < length) {
    next = (uint16_t)((head + 1U) & TX_MASK);
    if (next == tx_tail) {
      break;                         /* buffer full */
    }
    tx_buffer[head] = data[count++];
    head = next;
  }
  COMPILER_BARRIER();
  tx_head = head;

  if (count != 0U) {
    primask = platform_irq_save();
    if (tx_enabled != 0U) {
      U_USART1_CR1 |= CR1_TXEIE;
    }
    platform_irq_restore(primask);
  }
  return count;
}

uint16_t uart_hw_read(uint8_t *destination, uint16_t max_length) {
  uint16_t tail = rx_tail;
  uint16_t count = 0U;

  while ((count < max_length) && (tail != rx_head)) {
    destination[count++] = rx_buffer[tail];
    tail = (uint16_t)((tail + 1U) & RX_MASK);
  }
  COMPILER_BARRIER();
  rx_tail = tail;
  return count;
}

uint16_t uart_hw_rx_count(void) {
  return (uint16_t)((rx_head - rx_tail) & RX_MASK);
}

uint16_t uart_hw_tx_count(void) {
  return (uint16_t)((tx_head - tx_tail) & TX_MASK);
}

uint8_t uart_hw_take_errors(void) {
  uint32_t primask = platform_irq_save();
  uint8_t errors = rx_errors;
  rx_errors = 0U;
  platform_irq_restore(primask);
  return errors;
}

void USART1_IRQHandler(void) {
  uint32_t sr = U_USART1_SR;
  uint8_t errors;
  uint16_t next;
  uint8_t byte;

  if ((sr & (SR_RXNE | SR_ORE | SR_FE | SR_PE | SR_NE)) != 0U) {
    byte = (uint8_t)U_USART1_DR;     /* SR then DR read clears the error flags */
    errors = 0U;
    if ((sr & SR_ORE) != 0U) {
      errors |= DAP_UART_STATUS_RX_DATA_LOST;
    }
    if ((sr & SR_FE) != 0U) {
      errors |= DAP_UART_STATUS_FRAMING_ERROR;
    }
    if ((sr & SR_PE) != 0U) {
      errors |= DAP_UART_STATUS_PARITY_ERROR;
    }
    if ((sr & SR_RXNE) != 0U) {
      next = (uint16_t)((rx_head + 1U) & RX_MASK);
      if (next != rx_tail) {
        rx_buffer[rx_head] = (uint8_t)(byte & rx_data_mask);
        COMPILER_BARRIER();
        rx_head = next;
      } else {
        errors |= DAP_UART_STATUS_RX_DATA_LOST;
      }
    }
    rx_errors |= errors;
  }

  if (((sr & SR_TXE) != 0U) && ((U_USART1_CR1 & CR1_TXEIE) != 0U)) {
    if (tx_tail != tx_head) {
      U_USART1_DR = tx_buffer[tx_tail];
      tx_tail = (uint16_t)((tx_tail + 1U) & TX_MASK);
    } else {
      U_USART1_CR1 &= ~CR1_TXEIE;
    }
  }
}

/* ------------------------------------------------------------------------- */
/* CMSIS-DAP UART commands (transport via DAP commands)                      */
/*                                                                           */
/* request/response point just after the command ID. Return value is         */
/* (request bytes used << 16) | response bytes written, command ID excluded. */
/* ------------------------------------------------------------------------- */

#if (DAP_UART_USB_COM_PORT != 0)
static uint8_t uart_transport = DAP_UART_TRANSPORT_USB_COM_PORT;
#else
static uint8_t uart_transport = DAP_UART_TRANSPORT_NONE;
#endif

static uint8_t uart_status_byte(void) {
  uint8_t status = uart_hw_take_errors();   /* lost / framing / parity */

  if (uart_hw_rx_enabled() != 0U) {
    status |= DAP_UART_STATUS_RX_ENABLED;
  }
  if (uart_hw_tx_enabled() != 0U) {
    status |= DAP_UART_STATUS_TX_ENABLED;
  }
  return status;
}

static void put_u16(uint8_t *destination, uint32_t value) {
  destination[0] = (uint8_t)(value >> 0);
  destination[1] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *destination, uint32_t value) {
  put_u16(destination, value);
  put_u16(destination + 2, value >> 16);
}

uint32_t UART_Transport(const uint8_t *request, uint8_t *response) {
  uint8_t transport = request[0];

  if ((transport == DAP_UART_TRANSPORT_NONE) ||
      (transport == DAP_UART_TRANSPORT_DAP_COMMAND) ||
      ((transport == DAP_UART_TRANSPORT_USB_COM_PORT) &&
       (DAP_UART_USB_COM_PORT != 0))) {
    /* Every transport change starts from a clean, unconfigured UART. */
    (void)USB_COM_PORT_Activate(0U);
    (void)uart_hw_rx_enable(0U);
    (void)uart_hw_tx_enable(0U);
    uart_hw_rx_flush();
    uart_hw_tx_flush();
    configured = 0U;
    uart_transport = transport;
    if (transport == DAP_UART_TRANSPORT_USB_COM_PORT) {
      (void)USB_COM_PORT_Activate(1U);
    }
    response[0] = DAP_OK;
  } else {
    response[0] = DAP_ERROR;
  }
  return ((1UL << 16) | 1UL);
}

uint32_t UART_Configure(const uint8_t *request, uint8_t *response) {
  uart_config_t config;
  uint32_t actual = 0U;
  uint8_t control = request[0];
  uint8_t status;
  uint8_t data_bits = control & 0x0FU;
  uint8_t parity = (control >> 4) & 0x03U;
  uint8_t stop_bits = (control >> 6) & 0x03U;

  config.baudrate = (uint32_t)request[1] | ((uint32_t)request[2] << 8) |
                    ((uint32_t)request[3] << 16) | ((uint32_t)request[4] << 24);

  if (uart_transport != DAP_UART_TRANSPORT_DAP_COMMAND) {
    status = DAP_ERROR;
  } else {
    /* Control: data bits 0 = 8 (5..7 literal), parity 0/1/2, stop 0 = 1, 1 = 2 */
    config.data_bits = (data_bits == 0U) ? 8U : data_bits;
    config.parity = parity;
    config.stop_bits = (uint8_t)(stop_bits + 1U);
    if ((data_bits > 7U) || ((data_bits != 0U) && (data_bits < 5U))) {
      config.data_bits = 0U;       /* invalid -> reported as data bits error */
    }
    if (stop_bits > 1U) {
      config.stop_bits = 0U;       /* invalid -> reported as stop bits error */
    }
    status = uart_hw_configure(&config, &actual);
  }

  response[0] = status;
  put_u32(&response[1], actual);
  return ((5UL << 16) | 5UL);
}

uint32_t UART_Control(const uint8_t *request, uint8_t *response) {
  uint8_t control = request[0];
  uint8_t status = DAP_OK;

  if (uart_transport != DAP_UART_TRANSPORT_DAP_COMMAND) {
    status = DAP_ERROR;
  } else {
    /* Disable wins over enable when both bits are set. */
    if ((control & DAP_UART_CONTROL_RX_DISABLE) != 0U) {
      (void)uart_hw_rx_enable(0U);
    } else if ((control & DAP_UART_CONTROL_RX_ENABLE) != 0U) {
      if (uart_hw_rx_enable(1U) == 0U) {
        status = DAP_ERROR;        /* not configured yet */
      }
    }
    if ((control & DAP_UART_CONTROL_RX_BUF_FLUSH) != 0U) {
      uart_hw_rx_flush();
    }

    if ((control & DAP_UART_CONTROL_TX_DISABLE) != 0U) {
      (void)uart_hw_tx_enable(0U);
    } else if ((control & DAP_UART_CONTROL_TX_ENABLE) != 0U) {
      if (uart_hw_tx_enable(1U) == 0U) {
        status = DAP_ERROR;
      }
    }
    if ((control & DAP_UART_CONTROL_TX_BUF_FLUSH) != 0U) {
      uart_hw_tx_flush();
    }
  }

  response[0] = status;
  return ((1UL << 16) | 1UL);
}

uint32_t UART_Status(uint8_t *response) {
  uint8_t status = 0U;
  uint32_t rx_count = 0U;
  uint32_t tx_count = 0U;

  if (uart_transport == DAP_UART_TRANSPORT_DAP_COMMAND) {
    status = uart_status_byte();
    rx_count = uart_hw_rx_count();
    tx_count = uart_hw_tx_count();
  }

  response[0] = status;
  put_u32(&response[1], rx_count);
  put_u32(&response[5], tx_count);
  return 9UL;
}

/*
 * Request : RxCount(2) TxCount(2) TxData(TxCount)
 * Response: Status(1)  TxCount(2) RxCount(2) RxData(RxCount)
 * Counts are clamped so a single-command packet cannot overrun DAP_PACKET_SIZE.
 */
uint32_t UART_Transfer(const uint8_t *request, uint8_t *response) {
  uint32_t rx_request = (uint32_t)request[0] | ((uint32_t)request[1] << 8);
  uint32_t tx_request = (uint32_t)request[2] | ((uint32_t)request[3] << 8);
  uint32_t tx_accepted = 0U;
  uint32_t rx_count = 0U;
  uint32_t rx_limit = DAP_PACKET_SIZE - 6U;   /* ID + status + 2 + 2 + data */
  uint32_t tx_limit = DAP_PACKET_SIZE - 5U;   /* ID + 2 + 2 + data          */
  uint8_t status = 0U;

  if (tx_request > tx_limit) {
    tx_request = tx_limit;
  }
  if (rx_request > rx_limit) {
    rx_request = rx_limit;
  }

  if (uart_transport == DAP_UART_TRANSPORT_DAP_COMMAND) {
    if (tx_request != 0U) {
      tx_accepted = uart_hw_write(&request[4], (uint16_t)tx_request);
    }
    if ((rx_request != 0U) && (uart_hw_rx_enabled() != 0U)) {
      rx_count = uart_hw_read(&response[5], (uint16_t)rx_request);
    }
    status = uart_status_byte();
  }

  response[0] = status;
  put_u16(&response[1], tx_accepted);
  put_u16(&response[3], rx_count);
  return (((4UL + tx_request) << 16) | (5UL + rx_count));
}

#endif /* DAP_UART != 0 */