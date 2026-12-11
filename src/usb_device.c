#include <stdint.h>
#include <string.h>

#include "DAP_config.h" /* before DAP.h: DAP.h tests DAP_SWD / DAP_JTAG */
#include "DAP.h"
#include "platform.h"
#include "uart.h"
#include "usb_device.h"

#ifndef USB_DEVICE_VID
#define USB_DEVICE_VID 0x1209
#endif

#ifndef USB_DEVICE_PID
#define USB_DEVICE_PID 0xF103
#endif

#define REG16(address) (*(volatile uint16_t *)(address))
#define REG32(address) (*(volatile uint32_t *)(address))

#define RCC_APB1RSTR REG32(0x40021010UL)
#define RCC_APB1ENR REG32(0x4002101CUL)

#define USB_BASE 0x40005C00UL
#define USB_PMA_BASE 0x40006000UL
#define USB_EP(number) REG16(USB_BASE + ((uint32_t)(number) * 4U))
#define USB_CNTR REG16(USB_BASE + 0x40U)
#define USB_ISTR REG16(USB_BASE + 0x44U)
#define USB_DADDR REG16(USB_BASE + 0x4CU)
#define USB_BTABLE REG16(USB_BASE + 0x50U)

#define NVIC_ISER0 REG32(0xE000E100UL)
#define NVIC_ICPR0 REG32(0xE000E280UL)
#define NVIC_IPR ((volatile uint8_t *)0xE000E400UL)

#define USB_EP_CTR_RX 0x8000U
#define USB_EP_DTOG_RX 0x4000U
#define USB_EP_STAT_RX 0x3000U
#define USB_EP_SETUP 0x0800U
#define USB_EP_TYPE 0x0600U
#define USB_EP_KIND 0x0100U
#define USB_EP_CTR_TX 0x0080U
#define USB_EP_DTOG_TX 0x0040U
#define USB_EP_STAT_TX 0x0030U
#define USB_EP_ADDRESS 0x000FU

#define USB_EP_TYPE_BULK 0x0000U
#define USB_EP_TYPE_CONTROL 0x0200U
#define USB_EP_TYPE_INTERRUPT 0x0600U
#define USB_EP_DISABLED 0x0000U
#define USB_EP_STALL_RX 0x1000U
#define USB_EP_NAK_RX 0x2000U
#define USB_EP_VALID_RX 0x3000U
#define USB_EP_STALL_TX 0x0010U
#define USB_EP_NAK_TX 0x0020U
#define USB_EP_VALID_TX 0x0030U

#define USB_CNTR_FRES 0x0001U
#define USB_CNTR_RESETM 0x0400U
#define USB_CNTR_SUSPM 0x0800U
#define USB_CNTR_WKUPM 0x1000U
#define USB_CNTR_CTRM 0x8000U

#define USB_ISTR_EP_ID 0x000FU
#define USB_ISTR_DIR 0x0010U
#define USB_ISTR_RESET 0x0400U
#define USB_ISTR_SUSP 0x0800U
#define USB_ISTR_WKUP 0x1000U
#define USB_ISTR_CTR 0x8000U

#define USB_DADDR_EF 0x0080U

#define USB_ENDPOINT_CONTROL 0U
#define USB_ENDPOINT_DAP_OUT 1U /* CMSIS-DAP v2 bulk OUT (double-buffered) */
#define USB_ENDPOINT_CDC_INT 2U
#define USB_ENDPOINT_CDC_OUT 3U
#define USB_ENDPOINT_CDC_IN 4U
#define USB_ENDPOINT_DAP_IN 5U  /* CMSIS-DAP v2 bulk IN  (double-buffered) */

/* CDC ACM virtual COM port bridged to USART1 (needs DAP_UART and
 * DAP_UART_USB_COM_PORT). With it disabled this is a CMSIS-DAP v2 Bulk-only
 * device. */
#if (DAP_UART != 0) && (DAP_UART_USB_COM_PORT != 0)
#define USB_CDC_ENABLED 1
#define USB_INTERFACE_COUNT 3U
#define USB_CONFIG_TOTAL_LENGTH 98U
#define USB_DEVICE_CLASS 0xEFU    /* Miscellaneous         */
#define USB_DEVICE_SUBCLASS 0x02U /* Common class          */
#define USB_DEVICE_PROTOCOL 0x01U /* Interface Association */
#define USB_DEVICE_BCD_HI 0x02U
#define MSOS20_DESC_SET_TOTAL_LEN 178U
#define USB_EP0_PACKET_SIZE 32U
#else
#define USB_CDC_ENABLED 0
#define USB_INTERFACE_COUNT 1U
#define USB_CONFIG_TOTAL_LENGTH 32U
#define USB_DEVICE_CLASS 0x00U
#define USB_DEVICE_SUBCLASS 0x00U
#define USB_DEVICE_PROTOCOL 0x00U
#define USB_DEVICE_BCD_HI 0x01U
#define MSOS20_DESC_SET_TOTAL_LEN 162U
#define USB_EP0_PACKET_SIZE 64U
#endif

#define CDC_BULK_PACKET_SIZE 64U
#define CDC_NOTIFY_PACKET_SIZE 8U

/* PMA layout (512 bytes total, BTABLE uses 6 * 8 = 48 bytes at 0x0000..0x002F) */
#define PMA_EP0_TX 0x0030U
#define PMA_EP0_RX (PMA_EP0_TX + USB_EP0_PACKET_SIZE)
#define PMA_EP1_RX0 (PMA_EP0_RX + USB_EP0_PACKET_SIZE)
#define PMA_EP1_RX1 (PMA_EP1_RX0 + USB_DAP_PACKET_SIZE)
#define PMA_EP5_TX0 (PMA_EP1_RX1 + USB_DAP_PACKET_SIZE)
#define PMA_EP5_TX1 (PMA_EP5_TX0 + USB_DAP_PACKET_SIZE)
#if USB_CDC_ENABLED
#define PMA_EP2_TX (PMA_EP5_TX1 + USB_DAP_PACKET_SIZE)
#define PMA_EP3_RX (PMA_EP2_TX + CDC_NOTIFY_PACKET_SIZE)
#define PMA_EP4_TX (PMA_EP3_RX + CDC_BULK_PACKET_SIZE)
#define PMA_END (PMA_EP4_TX + CDC_BULK_PACKET_SIZE)
#else
#define PMA_END (PMA_EP5_TX1 + USB_DAP_PACKET_SIZE)
#endif

_Static_assert(PMA_END <= 0x0200U, "USB PMA layout exceeds 512-byte hardware SRAM");

#define DAP_RING_SIZE DAP_PACKET_COUNT
#define DAP_RING_MASK (DAP_RING_SIZE - 1U)

_Static_assert((DAP_RING_SIZE >= 2U) && ((DAP_RING_SIZE & DAP_RING_MASK) == 0U),
               "DAP_PACKET_COUNT must be a power of two >= 2");

#define CDC_REQ_SET_LINE_CODING 0x20U
#define CDC_REQ_GET_LINE_CODING 0x21U
#define CDC_REQ_SET_CONTROL_LINE_STATE 0x22U
#define CDC_REQ_SEND_BREAK 0x23U
#define CDC_LINE_CODING_SIZE 7U

/* Rates the 16x-oversampling USART1 can generate from PCLK2. */
#define CDC_BAUD_MAX (SYSTEM_CORE_CLOCK_HZ / 16U)
#define CDC_BAUD_MIN ((SYSTEM_CORE_CLOCK_HZ / 65535U) + 1U)

#define BTABLE_TX_ADDR(endpoint) ((uint16_t)((endpoint) * 8U + 0U))
#define BTABLE_TX_COUNT(endpoint) ((uint16_t)((endpoint) * 8U + 2U))
#define BTABLE_RX_ADDR(endpoint) ((uint16_t)((endpoint) * 8U + 4U))
#define BTABLE_RX_COUNT(endpoint) ((uint16_t)((endpoint) * 8U + 6U))

#define USB_REQ_GET_STATUS 0x00U
#define USB_REQ_CLEAR_FEATURE 0x01U
#define USB_REQ_SET_FEATURE 0x03U
#define USB_REQ_SET_ADDRESS 0x05U
#define USB_REQ_GET_DESCRIPTOR 0x06U
#define USB_REQ_GET_CONFIGURATION 0x08U
#define USB_REQ_SET_CONFIGURATION 0x09U
#define USB_REQ_GET_INTERFACE 0x0AU
#define USB_REQ_SET_INTERFACE 0x0BU

#define USB_DESC_DEVICE 0x01U
#define USB_DESC_CONFIGURATION 0x02U
#define USB_DESC_STRING 0x03U
#define USB_DESC_BOS 0x0FU

#define USB_RECIPIENT_MASK 0x1FU
#define USB_RECIPIENT_ENDPOINT 0x02U
#define USB_REQUEST_TYPE_MASK 0x60U
#define USB_REQUEST_TYPE_STANDARD 0x00U
#define USB_REQUEST_TYPE_CLASS 0x20U
#define USB_REQUEST_TYPE_VENDOR 0x40U

#define MSOS20_VENDOR_CODE 0x20U
#define MSOS20_DESC_INDEX 0x0007U

#define USB_EPREG_MASK                                                         \
  (USB_EP_CTR_RX | USB_EP_SETUP | USB_EP_TYPE | USB_EP_KIND | USB_EP_CTR_TX |  \
   USB_EP_ADDRESS)

static const uint8_t device_descriptor[] = {
    18U,
    USB_DESC_DEVICE,
    0x01U, /* bcdUSB = 2.01 (required for BOS / MS OS 2.0) */
    0x02U,
    USB_DEVICE_CLASS,
    USB_DEVICE_SUBCLASS,
    USB_DEVICE_PROTOCOL,
    USB_EP0_PACKET_SIZE,
    (uint8_t)(USB_DEVICE_VID & 0xFFU),
    (uint8_t)(USB_DEVICE_VID >> 8),
    (uint8_t)(USB_DEVICE_PID & 0xFFU),
    (uint8_t)(USB_DEVICE_PID >> 8),
    0x01U, /* bcdDevice bumped so Windows drops stale HID driver cache */
    USB_DEVICE_BCD_HI,
    1U,
    2U,
    3U,
    1U};

static const uint8_t configuration_descriptor[] = {
    /* Configuration */
    9U, USB_DESC_CONFIGURATION, (uint8_t)(USB_CONFIG_TOTAL_LENGTH & 0xFFU),
    (uint8_t)(USB_CONFIG_TOTAL_LENGTH >> 8), USB_INTERFACE_COUNT, 1U, 0U, 0x80U,
    50U,

    /* Interface 0: Vendor Specific (CMSIS-DAP v2 Bulk), iInterface = 4 */
    9U, 0x04U, 0U, 0U, 2U, 0xFFU, 0x00U, 0x00U, 4U,
    /* EP1 OUT bulk (double-buffered) */
    7U, 0x05U, 0x01U, 0x02U, USB_DAP_PACKET_SIZE, 0U, 0U,
    /* EP5 IN bulk (double-buffered) */
    7U, 0x05U, 0x85U, 0x02U, USB_DAP_PACKET_SIZE, 0U, 0U
#if USB_CDC_ENABLED
    ,
    /* Interface Association: interfaces 1-2 form one CDC function */
    8U, 0x0BU, 1U, 2U, 0x02U, 0x02U, 0x01U, 0U,

    /* Interface 1: CDC communication, ACM, 1 endpoint */
    9U, 0x04U, 1U, 0U, 1U, 0x02U, 0x02U, 0x01U, 0U,
    /* Header functional descriptor, bcdCDC 1.10 */
    5U, 0x24U, 0x00U, 0x10U, 0x01U,
    /* Call management: not handled by device, data interface 2 */
    5U, 0x24U, 0x01U, 0x00U, 2U,
    /* ACM: line coding and control line state supported */
    4U, 0x24U, 0x02U, 0x02U,
    /* Union: master 1, slave 2 */
    5U, 0x24U, 0x06U, 1U, 2U,
    /* EP2 IN interrupt (notifications, unused) */
    7U, 0x05U, 0x82U, 0x03U, CDC_NOTIFY_PACKET_SIZE, 0U, 16U,

    /* Interface 2: CDC data, 2 bulk endpoints */
    9U, 0x04U, 2U, 0U, 2U, 0x0AU, 0x00U, 0x00U, 0U,
    /* EP3 OUT bulk */
    7U, 0x05U, 0x03U, 0x02U, CDC_BULK_PACKET_SIZE, 0U, 0U,
    /* EP4 IN bulk */
    7U, 0x05U, 0x84U, 0x02U, CDC_BULK_PACKET_SIZE, 0U, 0U
#endif
};

_Static_assert(sizeof(configuration_descriptor) == USB_CONFIG_TOTAL_LENGTH,
               "configuration descriptor length mismatch");

/* Binary Device Object Store (BOS) descriptor with MS OS 2.0 Platform Cap. */
static const uint8_t bos_descriptor[] = {
    /* BOS Header */
    5U, USB_DESC_BOS, 33U, 0U, 1U,

    /* MS OS 2.0 Platform Capability Descriptor (28 bytes) */
    28U, 0x10U, 0x05U, 0x00U,
    /* UUID {D8DD60DF-4589-4CC7-9CD2-659D9E648A9F} */
    0xDFU, 0x60U, 0xDDU, 0xD8U, 0x89U, 0x45U, 0xC7U, 0x4CU, 0x9CU, 0xD2U,
    0x65U, 0x9DU, 0x9EU, 0x64U, 0x8AU, 0x9FU,
    /* dwWindowsVersion = Windows 8.1 (0x06030000) */
    0x00U, 0x00U, 0x03U, 0x06U,
    /* wMSOSDescriptorSetTotalLength */
    (uint8_t)(MSOS20_DESC_SET_TOTAL_LEN & 0xFFU),
    (uint8_t)(MSOS20_DESC_SET_TOTAL_LEN >> 8),
    /* bMS_VendorCode, bAltEnumCode */
    MSOS20_VENDOR_CODE, 0x00U};

_Static_assert(sizeof(bos_descriptor) == 33U, "BOS descriptor length mismatch");

/* MS OS 2.0 Descriptor Set: binds WinUSB and CMSIS-DAP v2 GUID to IF 0. */
static const uint8_t msos20_descriptor_set[] = {
    /* Descriptor Set Header (10 bytes) */
    0x0AU, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x03U, 0x06U, /* Windows 8.1+ */
    (uint8_t)(MSOS20_DESC_SET_TOTAL_LEN & 0xFFU),
    (uint8_t)(MSOS20_DESC_SET_TOTAL_LEN >> 8),

#if USB_CDC_ENABLED
    /* Configuration Subset Header (8 bytes) */
    0x08U, 0x00U, 0x01U, 0x00U, 0x00U, 0x00U,
    (uint8_t)((MSOS20_DESC_SET_TOTAL_LEN - 10U) & 0xFFU),
    (uint8_t)((MSOS20_DESC_SET_TOTAL_LEN - 10U) >> 8),

    /* Function Subset Header for Interface 0 (8 bytes) */
    0x08U, 0x00U, 0x02U, 0x00U, 0x00U, 0x00U,
    (uint8_t)((MSOS20_DESC_SET_TOTAL_LEN - 18U) & 0xFFU),
    (uint8_t)((MSOS20_DESC_SET_TOTAL_LEN - 18U) >> 8),
#endif

    /* Compatible ID Descriptor: "WINUSB" (20 bytes) */
    0x14U, 0x00U, 0x03U, 0x00U,
    'W', 'I', 'N', 'U', 'S', 'B', 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,

    /* Registry Property Descriptor: DeviceInterfaceGUIDs (132 bytes) */
    0x84U, 0x00U, 0x04U, 0x00U,
    0x07U, 0x00U, /* REG_MULTI_SZ */
    0x2AU, 0x00U, /* wPropertyNameLength = 42 bytes */
    'D', 0U, 'e', 0U, 'v', 0U, 'i', 0U, 'c', 0U, 'e', 0U, 'I', 0U, 'n', 0U,
    't', 0U, 'e', 0U, 'r', 0U, 'f', 0U, 'a', 0U, 'c', 0U, 'e', 0U, 'G', 0U,
    'U', 0U, 'I', 0U, 'D', 0U, 's', 0U, 0U, 0U,
    0x50U, 0x00U, /* wPropertyDataLength = 80 bytes */
    '{', 0U, 'C', 0U, 'D', 0U, 'B', 0U, '3', 0U, 'B', 0U, '5', 0U, 'A', 0U,
    'D', 0U, '-', 0U, '2', 0U, '9', 0U, '3', 0U, 'B', 0U, '-', 0U, '4', 0U,
    '6', 0U, '6', 0U, '3', 0U, '-', 0U, 'A', 0U, 'A', 0U, '3', 0U, '6', 0U,
    '-', 0U, '1', 0U, 'A', 0U, 'A', 0U, 'E', 0U, '4', 0U, '6', 0U, '4', 0U,
    '6', 0U, '3', 0U, '7', 0U, '7', 0U, '6', 0U, '}', 0U, 0U, 0U, 0U, 0U};

_Static_assert(sizeof(msos20_descriptor_set) == MSOS20_DESC_SET_TOTAL_LEN,
               "MS OS 2.0 descriptor set length mismatch");

static const uint8_t language_descriptor[] = {4U, USB_DESC_STRING, 0x09U,
                                              0x04U};

static uint8_t string_descriptor[64];

static uint8_t dap_rx_ring[DAP_RING_SIZE][USB_DAP_PACKET_SIZE]
    __attribute__((aligned(4)));
static uint8_t dap_rx_len[DAP_RING_SIZE];
static volatile uint8_t dap_rx_head;
static volatile uint8_t dap_rx_tail;
static volatile uint8_t dap_rx_nak;

static uint8_t dap_tx_ring[DAP_RING_SIZE][USB_DAP_PACKET_SIZE]
    __attribute__((aligned(4)));
static uint16_t dap_tx_len[DAP_RING_SIZE];
static volatile uint8_t dap_tx_head;
static volatile uint8_t dap_tx_tail;
/* 0 = idle, 1 = 1 buffer active in HW, 2 = 1 active in HW + 1 preloaded in PMA */
static volatile uint8_t dap_tx_inflight;
static volatile uint8_t dap_tx_sw_buf;

static volatile uint8_t usb_configuration;
static volatile uint8_t pending_address;
static volatile uint32_t usb_generation;

/* Control IN data stage that spans several EP0 packets. */
static const uint8_t *ep0_tx_data;
static uint16_t ep0_tx_remaining;
static uint8_t ep0_tx_zlp;
static uint8_t ep0_tx_more;
/* Control OUT data stage still to be received (CDC SET_LINE_CODING). */
static uint8_t ep0_out_request;

static void dap_rings_reset(void) {
  dap_rx_head = 0U;
  dap_rx_tail = 0U;
  dap_rx_nak = 0U;
  dap_tx_head = 0U;
  dap_tx_tail = 0U;
  dap_tx_inflight = 0U;
  dap_tx_sw_buf = 0U;
}

static inline void pma_write16(uint16_t offset, uint16_t value) {
  REG16(USB_PMA_BASE + ((uint32_t)offset << 1)) = value;
}

static inline uint16_t pma_read16(uint16_t offset) {
  return REG16(USB_PMA_BASE + ((uint32_t)offset << 1));
}

static void pma_write(uint16_t offset, const uint8_t *source, uint16_t length) {
  volatile uint16_t *pma =
      (volatile uint16_t *)(USB_PMA_BASE + ((uint32_t)offset << 1));

  while (length >= 4U) {
    uint32_t word;
    memcpy(&word, source, sizeof(word));
    pma[0] = (uint16_t)word;
    pma[2] = (uint16_t)(word >> 16);
    pma += 4;
    source += 4;
    length = (uint16_t)(length - 4U);
  }
  if (length >= 2U) {
    uint16_t half;
    memcpy(&half, source, sizeof(half));
    pma[0] = half;
    pma += 2;
    source += 2;
    length = (uint16_t)(length - 2U);
  }
  if (length != 0U) {
    pma[0] = *source;
  }
}

static void pma_read(uint16_t offset, uint8_t *destination, uint16_t length) {
  const volatile uint16_t *pma =
      (const volatile uint16_t *)(USB_PMA_BASE + ((uint32_t)offset << 1));

  while (length >= 4U) {
    uint32_t word = (uint32_t)pma[0] | ((uint32_t)pma[2] << 16);
    memcpy(destination, &word, sizeof(word));
    pma += 4;
    destination += 4;
    length = (uint16_t)(length - 4U);
  }
  if (length >= 2U) {
    uint16_t half = pma[0];
    memcpy(destination, &half, sizeof(half));
    pma += 2;
    destination += 2;
    length = (uint16_t)(length - 2U);
  }
  if (length != 0U) {
    *destination = (uint8_t)pma[0];
  }
}

static uint16_t encode_rx_capacity(uint16_t length) {
  if (length > 62U) {
    return (uint16_t)(0x8000U | ((((length + 31U) / 32U) - 1U) << 10));
  }
  return (uint16_t)(((length + 1U) / 2U) << 10);
}

static inline void btable_set_tx_address(uint8_t endpoint, uint16_t address) {
  pma_write16(BTABLE_TX_ADDR(endpoint), address);
}

static inline void btable_set_tx_count(uint8_t endpoint, uint16_t count) {
  pma_write16(BTABLE_TX_COUNT(endpoint), count);
}

static inline void btable_set_rx_address(uint8_t endpoint, uint16_t address) {
  pma_write16(BTABLE_RX_ADDR(endpoint), address);
}

static inline void btable_set_rx_count_raw(uint8_t endpoint, uint16_t count) {
  pma_write16(BTABLE_RX_COUNT(endpoint), count);
}

static inline void btable_set_rx_capacity(uint8_t endpoint, uint16_t capacity) {
  pma_write16(BTABLE_RX_COUNT(endpoint), encode_rx_capacity(capacity));
}

static inline uint16_t btable_get_rx_count(uint8_t endpoint) {
  return pma_read16(BTABLE_RX_COUNT(endpoint)) & 0x03FFU;
}

static void endpoint_set_tx_status(uint8_t endpoint, uint16_t status) {
  uint16_t current = USB_EP(endpoint);
  uint16_t toggles = (current ^ status) & USB_EP_STAT_TX;
  USB_EP(endpoint) =
      (current & USB_EPREG_MASK) | toggles | USB_EP_CTR_RX | USB_EP_CTR_TX;
}

static void endpoint_set_rx_status(uint8_t endpoint, uint16_t status) {
  uint16_t current = USB_EP(endpoint);
  uint16_t toggles = (current ^ status) & USB_EP_STAT_RX;
  USB_EP(endpoint) =
      (current & USB_EPREG_MASK) | toggles | USB_EP_CTR_RX | USB_EP_CTR_TX;
}

static void endpoint_clear_ctr_tx(uint8_t endpoint) {
  uint16_t current = USB_EP(endpoint);
  USB_EP(endpoint) =
      (current & (USB_EP_SETUP | USB_EP_TYPE | USB_EP_KIND | USB_EP_ADDRESS)) |
      USB_EP_CTR_RX;
}

static void endpoint_clear_ctr_rx(uint8_t endpoint) {
  uint16_t current = USB_EP(endpoint);
  USB_EP(endpoint) =
      (current & (USB_EP_SETUP | USB_EP_TYPE | USB_EP_KIND | USB_EP_ADDRESS)) |
      USB_EP_CTR_TX;
}

static void endpoint_reset_data_toggles(uint8_t endpoint) {
  uint16_t current = USB_EP(endpoint);
  uint16_t toggles = current & (USB_EP_DTOG_RX | USB_EP_DTOG_TX);
  USB_EP(endpoint) =
      (current & USB_EPREG_MASK) | toggles | USB_EP_CTR_RX | USB_EP_CTR_TX;
}

static inline void endpoint_toggle_dtog_rx(uint8_t endpoint) {
  uint16_t current = USB_EP(endpoint);
  USB_EP(endpoint) = (current & USB_EPREG_MASK) | USB_EP_DTOG_RX |
                     USB_EP_CTR_RX | USB_EP_CTR_TX;
}

static inline void endpoint_toggle_dtog_tx(uint8_t endpoint) {
  uint16_t current = USB_EP(endpoint);
  USB_EP(endpoint) = (current & USB_EPREG_MASK) | USB_EP_DTOG_TX |
                     USB_EP_CTR_RX | USB_EP_CTR_TX;
}

#if USB_CDC_ENABLED
static void endpoint_reset_tx_toggle(uint8_t endpoint) {
  uint16_t current = USB_EP(endpoint);
  USB_EP(endpoint) = (current & USB_EPREG_MASK) | (current & USB_EP_DTOG_TX) |
                     USB_EP_CTR_RX | USB_EP_CTR_TX;
}

static void endpoint_reset_rx_toggle(uint8_t endpoint) {
  uint16_t current = USB_EP(endpoint);
  USB_EP(endpoint) = (current & USB_EPREG_MASK) | (current & USB_EP_DTOG_RX) |
                     USB_EP_CTR_RX | USB_EP_CTR_TX;
}
#endif

static void endpoint_prepare(uint8_t endpoint, uint16_t type) {
  endpoint_set_tx_status(endpoint, USB_EP_DISABLED);
  endpoint_set_rx_status(endpoint, USB_EP_DISABLED);
  endpoint_clear_ctr_tx(endpoint);
  endpoint_clear_ctr_rx(endpoint);
  endpoint_reset_data_toggles(endpoint);
  USB_EP(endpoint) = type | endpoint;
}

static void endpoint0_send(const uint8_t *data, uint16_t length) {
  if (length != 0U) {
    pma_write(PMA_EP0_TX, data, length);
  }
  btable_set_tx_count(USB_ENDPOINT_CONTROL, length);
  endpoint_set_tx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_TX);
  endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);
}

static void endpoint0_stall(void) {
  endpoint_set_tx_status(USB_ENDPOINT_CONTROL, USB_EP_STALL_TX);
  endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_STALL_RX);
}

static uint16_t make_string_descriptor(const char *text) {
  uint16_t length = 0U;

  string_descriptor[1] = USB_DESC_STRING;
  while ((text[length] != '\0') && (length < 31U)) {
    string_descriptor[2U + (length * 2U)] = (uint8_t)text[length];
    string_descriptor[3U + (length * 2U)] = 0U;
    length++;
  }
  string_descriptor[0] = (uint8_t)(2U + (length * 2U));
  return string_descriptor[0];
}

static uint16_t make_serial_descriptor(void) {
  static const char hex[] = "0123456789ABCDEF";
  const volatile uint32_t *uid = (const volatile uint32_t *)0x1FFFF7E8UL;
  char serial[25];
  uint32_t word;
  uint32_t index;
  uint32_t nibble;

  for (index = 0U; index < 3U; index++) {
    word = uid[index];
    for (nibble = 0U; nibble < 8U; nibble++) {
      serial[index * 8U + nibble] = hex[(word >> (28U - nibble * 4U)) & 0x0FU];
    }
  }
  serial[24] = '\0';
  return make_string_descriptor(serial);
}

static const uint8_t *get_descriptor(uint8_t type, uint8_t index,
                                     uint16_t *length) {
  switch (type) {
  case USB_DESC_DEVICE:
    *length = sizeof(device_descriptor);
    return device_descriptor;
  case USB_DESC_CONFIGURATION:
    *length = sizeof(configuration_descriptor);
    return configuration_descriptor;
  case USB_DESC_BOS:
    *length = sizeof(bos_descriptor);
    return bos_descriptor;
  case USB_DESC_STRING:
    switch (index) {
    case 0U:
      *length = sizeof(language_descriptor);
      return language_descriptor;
    case 1U:
      *length = make_string_descriptor("Open Source");
      return string_descriptor;
    case 2U:
      *length = make_string_descriptor("STM32F103 CMSIS-DAP");
      return string_descriptor;
    case 3U:
      *length = make_serial_descriptor();
      return string_descriptor;
    case 4U:
      *length = make_string_descriptor("CMSIS-DAP v2");
      return string_descriptor;
    default:
      break;
    }
    break;
  default:
    break;
  }

  *length = 0U;
  return 0;
}

static void dap_endpoint_disable(void) {
  endpoint_set_tx_status(USB_ENDPOINT_DAP_OUT, USB_EP_DISABLED);
  endpoint_set_rx_status(USB_ENDPOINT_DAP_OUT, USB_EP_DISABLED);
  endpoint_set_tx_status(USB_ENDPOINT_DAP_IN, USB_EP_DISABLED);
  endpoint_set_rx_status(USB_ENDPOINT_DAP_IN, USB_EP_DISABLED);
  dap_rings_reset();
}

static void dap_endpoint_configure(void) {
  uint16_t rx_cap = encode_rx_capacity(USB_DAP_PACKET_SIZE);

  dap_rings_reset();

  /* EP1 OUT: double-buffered Bulk RX.
   * Buffer 0 uses TX_ADDR/TX_COUNT; Buffer 1 uses RX_ADDR/RX_COUNT.
   * Initialize DTOG_RX=0, SW_BUF(DTOG_TX)=1 so HW can receive into Buf 0. */
  endpoint_prepare(USB_ENDPOINT_DAP_OUT, USB_EP_TYPE_BULK | USB_EP_KIND);
  btable_set_tx_address(USB_ENDPOINT_DAP_OUT, PMA_EP1_RX0);
  btable_set_tx_count(USB_ENDPOINT_DAP_OUT, rx_cap);
  btable_set_rx_address(USB_ENDPOINT_DAP_OUT, PMA_EP1_RX1);
  btable_set_rx_count_raw(USB_ENDPOINT_DAP_OUT, rx_cap);
  endpoint_toggle_dtog_tx(USB_ENDPOINT_DAP_OUT);
  endpoint_set_rx_status(USB_ENDPOINT_DAP_OUT, USB_EP_VALID_RX);

  /* EP5 IN: double-buffered Bulk TX.
   * Initialize DTOG_TX=0, SW_BUF(DTOG_RX)=0 with STAT_TX=VALID: HW NAKs
   * automatically whenever DTOG_TX == SW_BUF until SW loads a buffer and
   * toggles SW_BUF. */
  endpoint_prepare(USB_ENDPOINT_DAP_IN, USB_EP_TYPE_BULK | USB_EP_KIND);
  btable_set_tx_address(USB_ENDPOINT_DAP_IN, PMA_EP5_TX0);
  btable_set_tx_count(USB_ENDPOINT_DAP_IN, 0U);
  btable_set_rx_address(USB_ENDPOINT_DAP_IN, PMA_EP5_TX1);
  btable_set_rx_count_raw(USB_ENDPOINT_DAP_IN, 0U);
  endpoint_set_tx_status(USB_ENDPOINT_DAP_IN, USB_EP_VALID_TX);
}

static inline void dap_tx_load_pma(uint8_t buf_idx, const uint8_t *packet,
                                   uint16_t length) {
  if (buf_idx == 0U) {
    if (length != 0U) {
      pma_write(PMA_EP5_TX0, packet, length);
    }
    btable_set_tx_count(USB_ENDPOINT_DAP_IN, length);
  } else {
    if (length != 0U) {
      pma_write(PMA_EP5_TX1, packet, length);
    }
    btable_set_rx_count_raw(USB_ENDPOINT_DAP_IN, length);
  }
}

#if USB_CDC_ENABLED

typedef struct {
  uint32_t rate;
  uint8_t format; /* 0 = 1 stop bit, 1 = 1.5, 2 = 2 */
  uint8_t parity; /* 0 none, 1 odd, 2 even, 3 mark, 4 space */
  uint8_t bits;
} cdc_line_coding_t;

static cdc_line_coding_t cdc_line_coding = {115200U, 0U, 0U, 8U};
static uint8_t cdc_out_buffer[CDC_BULK_PACKET_SIZE] __attribute__((aligned(4)));
static uint16_t cdc_out_length;
static uint16_t cdc_out_offset;
static volatile uint8_t cdc_out_pending;
static volatile uint8_t cdc_in_busy;
static volatile uint8_t cdc_in_zlp;
static volatile uint8_t cdc_dtr;
static volatile uint8_t cdc_active =
    1U; /* CDC owns the UART (DAP transport 1) */
static volatile uint8_t cdc_config_dirty;
static uint8_t cdc_uart_running;

static void cdc_endpoints_disable(void) {
  uint8_t endpoint;

  for (endpoint = USB_ENDPOINT_CDC_INT; endpoint <= USB_ENDPOINT_CDC_IN;
       endpoint++) {
    endpoint_set_tx_status(endpoint, USB_EP_DISABLED);
    endpoint_set_rx_status(endpoint, USB_EP_DISABLED);
  }
  cdc_out_pending = 0U;
  cdc_in_busy = 0U;
  cdc_in_zlp = 0U;
}

static void cdc_endpoints_configure(void) {
  endpoint_prepare(USB_ENDPOINT_CDC_INT, USB_EP_TYPE_INTERRUPT);
  btable_set_tx_address(USB_ENDPOINT_CDC_INT, PMA_EP2_TX);
  btable_set_tx_count(USB_ENDPOINT_CDC_INT, 0U);
  endpoint_set_tx_status(USB_ENDPOINT_CDC_INT, USB_EP_NAK_TX);

  endpoint_prepare(USB_ENDPOINT_CDC_OUT, USB_EP_TYPE_BULK);
  btable_set_rx_address(USB_ENDPOINT_CDC_OUT, PMA_EP3_RX);
  btable_set_rx_capacity(USB_ENDPOINT_CDC_OUT, CDC_BULK_PACKET_SIZE);

  endpoint_prepare(USB_ENDPOINT_CDC_IN, USB_EP_TYPE_BULK);
  btable_set_tx_address(USB_ENDPOINT_CDC_IN, PMA_EP4_TX);
  btable_set_tx_count(USB_ENDPOINT_CDC_IN, 0U);

  cdc_out_pending = 0U;
  cdc_in_busy = 0U;
  cdc_in_zlp = 0U;
  cdc_dtr = 0U;
  cdc_config_dirty = 1U;

  endpoint_set_rx_status(USB_ENDPOINT_CDC_OUT, USB_EP_VALID_RX);
  endpoint_set_tx_status(USB_ENDPOINT_CDC_IN, USB_EP_NAK_TX);
}

static void cdc_bus_reset(void) {
  cdc_endpoints_disable();
  cdc_dtr = 0U;
}

/* Host -> device packet received. Stays NAKed until the poll loop has moved
 * the bytes into the UART TX ring, which gives USB-level flow control. */
static void cdc_handle_out(void) {
  uint16_t count = btable_get_rx_count(USB_ENDPOINT_CDC_OUT);

  if ((usb_configuration != 0U) && (cdc_out_pending == 0U)) {
    if (count > CDC_BULK_PACKET_SIZE) {
      count = CDC_BULK_PACKET_SIZE;
    }
    pma_read(PMA_EP3_RX, cdc_out_buffer, count);
    cdc_out_length = count;
    cdc_out_offset = 0U;
    cdc_out_pending = 1U;
  }
}

static void cdc_handle_in(void) {
  /* Hardware already transitioned STAT_TX to NAK on CTR_TX. */
  cdc_in_busy = 0U;
}

static void cdc_out_release(void) {
  uint32_t primask = platform_irq_save();

  cdc_out_pending = 0U;
  if (usb_configuration != 0U) {
    endpoint_set_rx_status(USB_ENDPOINT_CDC_OUT, USB_EP_VALID_RX);
  }
  platform_irq_restore(primask);
}

static void cdc_uart_stop(void) {
  if (cdc_uart_running != 0U) {
    (void)uart_hw_rx_enable(0U);
    (void)uart_hw_tx_enable(0U);
    cdc_uart_running = 0U;
  }
}

static void cdc_apply_line_coding(const cdc_line_coding_t *coding) {
  uart_config_t config;
  uint32_t actual;

  config.baudrate = coding->rate;
  config.data_bits = coding->bits;
  config.parity =
      (coding->parity == 1U)
          ? UART_PARITY_ODD
          : ((coding->parity == 2U) ? UART_PARITY_EVEN : UART_PARITY_NONE);
  config.stop_bits = (coding->format == 2U) ? 2U : 1U;
  (void)uart_hw_configure(&config, &actual);
}

/* Call from the main loop. Moves bytes between the CDC bulk endpoints and the
 * UART rings, and follows line coding / DTR changes made by the host. */
void usb_cdc_poll(void) {
  uint8_t buffer[CDC_BULK_PACKET_SIZE] __attribute__((aligned(4)));
  cdc_line_coding_t coding;
  uint16_t count;
  uint32_t primask;

  if ((usb_configuration == 0U) || (cdc_active == 0U) ||
      (uart_hw_pins_available() == 0U)) { /* JTAG session has PA9/PA10 */
    cdc_uart_stop();
    if (cdc_out_pending != 0U) {
      cdc_out_release(); /* UART not ours (or no host): drop, don't block */
    }
    return;
  }

  if (cdc_config_dirty != 0U) {
    primask = platform_irq_save();
    coding = cdc_line_coding;
    cdc_config_dirty = 0U;
    platform_irq_restore(primask);
    cdc_apply_line_coding(&coding);
  }

  /* The port counts as open while the host asserts DTR. */
  if (cdc_dtr != 0U) {
    if (cdc_uart_running == 0U) {
      if ((uart_hw_rx_enable(1U) != 0U) && (uart_hw_tx_enable(1U) != 0U)) {
        cdc_uart_running = 1U;
      }
    }
  } else {
    cdc_uart_stop();
  }

  if (cdc_out_pending != 0U) {
    if (cdc_uart_running != 0U) {
      cdc_out_offset = (uint16_t)(cdc_out_offset +
                                  uart_hw_write(&cdc_out_buffer[cdc_out_offset],
                                                (uint16_t)(cdc_out_length -
                                                           cdc_out_offset)));
    } else {
      cdc_out_offset = cdc_out_length;
    }
    if (cdc_out_offset >= cdc_out_length) {
      cdc_out_release();
    }
  }

  if (cdc_in_busy == 0U) {
    count =
        (cdc_uart_running != 0U) ? uart_hw_read(buffer, sizeof(buffer)) : 0U;
    /* A full 64-byte packet is not a complete transfer for the host; follow
     * it with a zero-length packet once the data runs out. */
    if ((count != 0U) || (cdc_in_zlp != 0U)) {
      /* Copy into PMA before masking interrupts (only main loop writes EP4 TX
       * while cdc_in_busy == 0). */
      if (count != 0U) {
        pma_write(PMA_EP4_TX, buffer, count);
      }
      primask = platform_irq_save();
      if ((usb_configuration != 0U) && (cdc_in_busy == 0U)) {
        btable_set_tx_count(USB_ENDPOINT_CDC_IN, count);
        cdc_in_zlp = (count == CDC_BULK_PACKET_SIZE) ? 1U : 0U;
        cdc_in_busy = 1U;
        endpoint_set_tx_status(USB_ENDPOINT_CDC_IN, USB_EP_VALID_TX);
      }
      platform_irq_restore(primask);
    }
  }
}

/* DAP_UART_Transport: 1 hands the UART to the COM port, 0 takes it back. */
uint8_t USB_COM_PORT_Activate(uint32_t cmd) {
  if (cmd != 0U) {
    cdc_uart_running = 0U;
    cdc_config_dirty = 1U;
    cdc_active = 1U;
  } else {
    cdc_active = 0U;
    cdc_uart_stop();
  }
  return 1U;
}

#else /* !USB_CDC_ENABLED */

static void cdc_bus_reset(void) {}
static void cdc_endpoints_configure(void) {}
static void cdc_endpoints_disable(void) {}
static void cdc_handle_out(void) {}
static void cdc_handle_in(void) {}
void usb_cdc_poll(void) {}
uint8_t USB_COM_PORT_Activate(uint32_t cmd) {
  (void)cmd;
  return 0U;
}

#endif

static uint8_t endpoint_exists(uint8_t number, uint8_t is_in) {
  if (usb_configuration == 0U) {
    return 0U;
  }
  switch (number) {
  case USB_ENDPOINT_DAP_OUT:
    return (uint8_t)(is_in == 0U);
  case USB_ENDPOINT_DAP_IN:
    return is_in;
#if USB_CDC_ENABLED
  case USB_ENDPOINT_CDC_INT:
  case USB_ENDPOINT_CDC_IN:
    return is_in;
  case USB_ENDPOINT_CDC_OUT:
    return (uint8_t)(is_in == 0U);
#endif
  default:
    return 0U;
  }
}

static void endpoint_halt_clear(uint8_t number, uint8_t is_in) {
  if (is_in != 0U) {
    if (number == USB_ENDPOINT_DAP_IN) {
      endpoint_reset_data_toggles(USB_ENDPOINT_DAP_IN);
      dap_tx_head = 0U;
      dap_tx_tail = 0U;
      dap_tx_inflight = 0U;
      dap_tx_sw_buf = 0U;
      /* DTOG_TX == SW_BUF == 0 -> HW NAKs until SW loads data. */
      endpoint_set_tx_status(USB_ENDPOINT_DAP_IN, USB_EP_VALID_TX);
      return;
    }
#if USB_CDC_ENABLED
    endpoint_reset_tx_toggle(number);
    if (number == USB_ENDPOINT_CDC_IN) {
      cdc_in_busy = 0U;
      cdc_in_zlp = 0U;
    }
    endpoint_set_tx_status(number, USB_EP_NAK_TX);
#endif
  } else {
    if (number == USB_ENDPOINT_DAP_OUT) {
      endpoint_reset_data_toggles(USB_ENDPOINT_DAP_OUT);
      if (dap_rx_nak == 0U) {
        endpoint_toggle_dtog_tx(USB_ENDPOINT_DAP_OUT);
      }
      endpoint_set_rx_status(USB_ENDPOINT_DAP_OUT, USB_EP_VALID_RX);
      return;
    }
#if USB_CDC_ENABLED
    endpoint_reset_rx_toggle(number);
    endpoint_set_rx_status(number,
                           (cdc_out_pending == 0U) ? USB_EP_VALID_RX
                                                   : USB_EP_NAK_RX);
#endif
  }
}

static void usb_bus_reset(void) {
  USB_BTABLE = 0U;
  pending_address = 0xFFU;
  usb_configuration = 0U;
  usb_generation++;
  dap_rings_reset();
  ep0_tx_more = 0U;
  ep0_out_request = 0U;

  endpoint_prepare(USB_ENDPOINT_CONTROL, USB_EP_TYPE_CONTROL);
  btable_set_tx_address(USB_ENDPOINT_CONTROL, PMA_EP0_TX);
  btable_set_tx_count(USB_ENDPOINT_CONTROL, 0U);
  btable_set_rx_address(USB_ENDPOINT_CONTROL, PMA_EP0_RX);
  btable_set_rx_capacity(USB_ENDPOINT_CONTROL, USB_EP0_PACKET_SIZE);
  endpoint_set_tx_status(USB_ENDPOINT_CONTROL, USB_EP_NAK_TX);
  endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);

  dap_endpoint_disable();
  cdc_bus_reset();
  USB_DADDR = USB_DADDR_EF;
}

static void endpoint0_send_next(void) {
  uint16_t chunk = ep0_tx_remaining;

  if (chunk > USB_EP0_PACKET_SIZE) {
    chunk = USB_EP0_PACKET_SIZE;
  }
  endpoint0_send(ep0_tx_data, chunk);
  ep0_tx_data += chunk;
  ep0_tx_remaining = (uint16_t)(ep0_tx_remaining - chunk);

  if (ep0_tx_remaining != 0U) {
    ep0_tx_more = 1U;
  } else if ((ep0_tx_zlp != 0U) && (chunk == USB_EP0_PACKET_SIZE)) {
    ep0_tx_zlp = 0U; /* data was a multiple of EP0 packet size: end with ZLP */
    ep0_tx_more = 1U;
  } else {
    ep0_tx_more = 0U;
  }
}

static void endpoint0_send_limited(const uint8_t *data, uint16_t available,
                                   uint16_t requested) {
  uint16_t length = available;
  if (length > requested) {
    length = requested;
  }
  ep0_tx_data = data;
  ep0_tx_remaining = length;
  ep0_tx_zlp = ((length < requested) && ((length % USB_EP0_PACKET_SIZE) == 0U))
                   ? 1U
                   : 0U;
  if (length == 0U) {
    ep0_tx_zlp = 0U;
  }
  endpoint0_send_next();
}

static void handle_standard_setup(const uint8_t setup[8]) {
  uint8_t request = setup[1];
  uint16_t value = (uint16_t)setup[2] | ((uint16_t)setup[3] << 8);
  uint16_t index = (uint16_t)setup[4] | ((uint16_t)setup[5] << 8);
  uint16_t requested = (uint16_t)setup[6] | ((uint16_t)setup[7] << 8);
  const uint8_t *descriptor;
  uint16_t length;
  uint8_t response[2] = {0U, 0U};

  switch (request) {
  case USB_REQ_GET_DESCRIPTOR:
    descriptor = get_descriptor((uint8_t)(value >> 8), (uint8_t)value, &length);
    if (descriptor == 0) {
      endpoint0_stall();
    } else {
      endpoint0_send_limited(descriptor, length, requested);
    }
    break;

  case USB_REQ_SET_ADDRESS:
    pending_address = (uint8_t)(value & 0x7FU);
    endpoint0_send(0, 0U);
    break;

  case USB_REQ_SET_CONFIGURATION:
    if ((value == 0U) || (value == 1U)) {
      usb_generation++;
      usb_configuration = (uint8_t)value;
      if (usb_configuration != 0U) {
        dap_endpoint_configure();
        cdc_endpoints_configure();
      } else {
        dap_endpoint_disable();
        cdc_endpoints_disable();
      }
      endpoint0_send(0, 0U);
    } else {
      endpoint0_stall();
    }
    break;

  case USB_REQ_GET_CONFIGURATION:
    response[0] = usb_configuration;
    endpoint0_send_limited(response, 1U, requested);
    break;

  case USB_REQ_GET_STATUS:
    if (((setup[0] & USB_RECIPIENT_MASK) == USB_RECIPIENT_ENDPOINT) &&
        (endpoint_exists((uint8_t)(index & 0x7FU),
                         (uint8_t)((index >> 7) & 1U)) != 0U)) {
      uint16_t endpoint = USB_EP((uint8_t)(index & 0x7FU));
      if (((index & 0x80U) != 0U &&
           (endpoint & USB_EP_STAT_TX) == USB_EP_STALL_TX) ||
          ((index & 0x80U) == 0U &&
           (endpoint & USB_EP_STAT_RX) == USB_EP_STALL_RX)) {
        response[0] = 1U;
      }
    }
    endpoint0_send_limited(response, 2U, requested);
    break;

  case USB_REQ_CLEAR_FEATURE:
    if (((setup[0] & USB_RECIPIENT_MASK) == USB_RECIPIENT_ENDPOINT) &&
        (value == 0U) &&
        (endpoint_exists((uint8_t)(index & 0x7FU),
                         (uint8_t)((index >> 7) & 1U)) != 0U)) {
      endpoint_halt_clear((uint8_t)(index & 0x7FU),
                          (uint8_t)((index >> 7) & 1U));
      endpoint0_send(0, 0U);
    } else {
      endpoint0_stall();
    }
    break;

  case USB_REQ_SET_FEATURE:
    if (((setup[0] & USB_RECIPIENT_MASK) == USB_RECIPIENT_ENDPOINT) &&
        (value == 0U) &&
        (endpoint_exists((uint8_t)(index & 0x7FU),
                         (uint8_t)((index >> 7) & 1U)) != 0U)) {
      if ((index & 0x80U) != 0U) {
        endpoint_set_tx_status((uint8_t)(index & 0x7FU), USB_EP_STALL_TX);
      } else {
        endpoint_set_rx_status((uint8_t)(index & 0x7FU), USB_EP_STALL_RX);
      }
      endpoint0_send(0, 0U);
    } else {
      endpoint0_stall();
    }
    break;

  case USB_REQ_GET_INTERFACE:
    response[0] = 0U;
    endpoint0_send_limited(response, 1U, requested);
    break;

  case USB_REQ_SET_INTERFACE:
    if ((value == 0U) && (index < USB_INTERFACE_COUNT)) {
      endpoint0_send(0, 0U);
    } else {
      endpoint0_stall();
    }
    break;

  default:
    endpoint0_stall();
    break;
  }
}

static void handle_vendor_setup(const uint8_t setup[8]) {
  uint8_t request = setup[1];
  uint16_t index = (uint16_t)setup[4] | ((uint16_t)setup[5] << 8);
  uint16_t requested = (uint16_t)setup[6] | ((uint16_t)setup[7] << 8);

  if (((setup[0] & 0x80U) != 0U) && (request == MSOS20_VENDOR_CODE) &&
      (index == MSOS20_DESC_INDEX)) {
    endpoint0_send_limited(msos20_descriptor_set, sizeof(msos20_descriptor_set),
                           requested);
  } else {
    endpoint0_stall();
  }
}

#if USB_CDC_ENABLED

static uint8_t cdc_set_line_coding(const uint8_t data[CDC_LINE_CODING_SIZE]) {
  uint32_t rate = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                  ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
  uint8_t format = data[4];
  uint8_t parity = data[5];
  uint8_t bits = data[6];

  /* Only what USART1 can do: 8N/8E/8O/7E/7O, 1 or 2 stop bits. */
  if ((rate < CDC_BAUD_MIN) || (rate > CDC_BAUD_MAX) ||
      ((format != 0U) && (format != 2U)) || (parity > 2U) ||
      !((bits == 8U) || ((bits == 7U) && (parity != 0U)))) {
    return 0U;
  }
  cdc_line_coding.rate = rate;
  cdc_line_coding.format = format;
  cdc_line_coding.parity = parity;
  cdc_line_coding.bits = bits;
  cdc_config_dirty = 1U;
  return 1U;
}

static void handle_cdc_setup(const uint8_t setup[8]) {
  uint8_t request = setup[1];
  uint16_t value = (uint16_t)setup[2] | ((uint16_t)setup[3] << 8);
  uint16_t length = (uint16_t)setup[6] | ((uint16_t)setup[7] << 8);
  uint8_t data[CDC_LINE_CODING_SIZE];

  switch (request) {
  case CDC_REQ_SET_LINE_CODING:
    if (((setup[0] & 0x80U) == 0U) && (length == CDC_LINE_CODING_SIZE)) {
      ep0_out_request = CDC_REQ_SET_LINE_CODING; /* data stage follows */
    } else {
      endpoint0_stall();
    }
    break;
  case CDC_REQ_GET_LINE_CODING:
    data[0] = (uint8_t)(cdc_line_coding.rate >> 0);
    data[1] = (uint8_t)(cdc_line_coding.rate >> 8);
    data[2] = (uint8_t)(cdc_line_coding.rate >> 16);
    data[3] = (uint8_t)(cdc_line_coding.rate >> 24);
    data[4] = cdc_line_coding.format;
    data[5] = cdc_line_coding.parity;
    data[6] = cdc_line_coding.bits;
    endpoint0_send_limited(data, sizeof(data), length);
    break;
  case CDC_REQ_SET_CONTROL_LINE_STATE:
    cdc_dtr = (uint8_t)(value & 1U);
    endpoint0_send(0, 0U);
    break;
  case CDC_REQ_SEND_BREAK:
    endpoint0_send(0, 0U);
    break;
  default:
    endpoint0_stall();
    break;
  }
}

static void cdc_ep0_out_complete(uint16_t count) {
  uint8_t data[CDC_LINE_CODING_SIZE];

  if (count == CDC_LINE_CODING_SIZE) {
    pma_read(PMA_EP0_RX, data, sizeof(data));
    if (cdc_set_line_coding(data) != 0U) {
      endpoint0_send(0, 0U);
      return;
    }
  }
  endpoint0_stall();
}

#else

static void handle_cdc_setup(const uint8_t setup[8]) {
  (void)setup;
  endpoint0_stall();
}

static void cdc_ep0_out_complete(uint16_t count) {
  (void)count;
  endpoint0_stall();
}

#endif

static void handle_endpoint0_rx(uint8_t is_setup) {
  uint8_t setup[8];
  uint8_t req_type;
  uint16_t count;

  if (is_setup != 0U) {
    pending_address = 0xFFU;
    ep0_tx_more = 0U;
    ep0_out_request = 0U;
    pma_read(PMA_EP0_RX, setup, sizeof(setup));
    endpoint_set_tx_status(USB_ENDPOINT_CONTROL, USB_EP_NAK_TX);
    endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);

    req_type = setup[0] & USB_REQUEST_TYPE_MASK;
    if (req_type == USB_REQUEST_TYPE_CLASS) {
      if (setup[4] == 1U) {
        handle_cdc_setup(setup);
      } else {
        endpoint0_stall();
      }
    } else if (req_type == USB_REQUEST_TYPE_VENDOR) {
      handle_vendor_setup(setup);
    } else if (req_type == USB_REQUEST_TYPE_STANDARD) {
      handle_standard_setup(setup);
    } else {
      endpoint0_stall();
    }
  } else {
    count = btable_get_rx_count(USB_ENDPOINT_CONTROL);
    if (ep0_out_request != 0U) {
      ep0_out_request = 0U;
      cdc_ep0_out_complete(count);
    } else {
      endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);
    }
  }
}

static void handle_endpoint0_tx(void) {
  if (ep0_tx_more != 0U) {
    endpoint0_send_next();
    return;
  }
  endpoint_set_tx_status(USB_ENDPOINT_CONTROL, USB_EP_NAK_TX);
  if (pending_address != 0xFFU) {
    USB_DADDR = USB_DADDR_EF | pending_address;
    pending_address = 0xFFU;
  }
  endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);
}

static void handle_dap_rx(uint16_t endpoint_register) {
  uint8_t buf_idx = ((endpoint_register & USB_EP_DTOG_TX) != 0U) ? 0U : 1U;
  uint16_t pma_addr = (buf_idx == 0U) ? PMA_EP1_RX0 : PMA_EP1_RX1;
  uint16_t count = (buf_idx == 0U)
                       ? (pma_read16(BTABLE_TX_COUNT(USB_ENDPOINT_DAP_OUT)) &
                          0x03FFU)
                       : (pma_read16(BTABLE_RX_COUNT(USB_ENDPOINT_DAP_OUT)) &
                          0x03FFU);
  uint8_t used;
  uint8_t slot_idx;
  uint8_t *slot;
  uint8_t released_early = 0U;

  if (usb_configuration == 0U) {
    dap_rx_nak = 1U;
    return;
  }

  if (count == 0U) {
    endpoint_toggle_dtog_tx(USB_ENDPOINT_DAP_OUT);
    return;
  }

  used = (uint8_t)(dap_rx_head - dap_rx_tail);
  if (used >= DAP_RING_SIZE) {
    dap_rx_nak = 1U;
    return;
  }

  /* If at least one ring slot remains after this packet, toggle SW_BUF before
   * copying so hardware can receive the next OUT packet into the opposite PMA
   * buffer in parallel. Hardware protects buf_idx until the next toggle. */
  if ((uint8_t)(used + 1U) < DAP_RING_SIZE) {
    endpoint_toggle_dtog_tx(USB_ENDPOINT_DAP_OUT);
    released_early = 1U;
  }

  slot_idx = dap_rx_head & DAP_RING_MASK;
  slot = dap_rx_ring[slot_idx];
  if (count > USB_DAP_PACKET_SIZE) {
    count = USB_DAP_PACKET_SIZE;
  }
  pma_read(pma_addr, slot, count);

  if (slot[0] == ID_DAP_TransferAbort) {
    DAP_TransferAbort = 1U;
    if (released_early == 0U) {
      endpoint_toggle_dtog_tx(USB_ENDPOINT_DAP_OUT);
    }
    return;
  }

  dap_rx_len[slot_idx] = (uint8_t)count;
  dap_rx_head = (uint8_t)(dap_rx_head + 1U);

  if (released_early == 0U) {
    dap_rx_nak = 1U;
  }
}

static void handle_dap_tx(void) {
  if (usb_configuration == 0U) {
    dap_tx_inflight = 0U;
    return;
  }

  if (dap_tx_inflight == 2U) {
    /* Preloaded ping-pong buffer is ready: release it to hardware immediately
     * before copying the next queued packet. */
    endpoint_toggle_dtog_rx(USB_ENDPOINT_DAP_IN);
    dap_tx_sw_buf ^= 1U;
    dap_tx_inflight = 1U;
  } else if (dap_tx_inflight == 1U) {
    dap_tx_inflight = 0U;
  }

  if ((dap_tx_inflight == 0U) && (dap_tx_head != dap_tx_tail)) {
    uint8_t index = dap_tx_tail & DAP_RING_MASK;
    dap_tx_load_pma(dap_tx_sw_buf, dap_tx_ring[index], dap_tx_len[index]);
    dap_tx_tail = (uint8_t)(dap_tx_tail + 1U);
    endpoint_toggle_dtog_rx(USB_ENDPOINT_DAP_IN);
    dap_tx_sw_buf ^= 1U;
    dap_tx_inflight = 1U;
  }

  if ((dap_tx_inflight == 1U) && (dap_tx_head != dap_tx_tail)) {
    uint8_t index = dap_tx_tail & DAP_RING_MASK;
    dap_tx_load_pma(dap_tx_sw_buf, dap_tx_ring[index], dap_tx_len[index]);
    dap_tx_tail = (uint8_t)(dap_tx_tail + 1U);
    dap_tx_inflight = 2U;
  }
}

void USB_LP_CAN1_RX0_IRQHandler(void) {
  uint16_t status;
  uint16_t endpoint_register;
  uint8_t endpoint;

  status = USB_ISTR;
  if ((status & USB_ISTR_RESET) != 0U) {
    USB_ISTR = (uint16_t)~USB_ISTR_RESET;
    usb_bus_reset();
  }

  while (((status = USB_ISTR) & USB_ISTR_CTR) != 0U) {
    endpoint = (uint8_t)(status & USB_ISTR_EP_ID);
    endpoint_register = USB_EP(endpoint);

    if ((status & USB_ISTR_DIR) != 0U) {
      if ((endpoint_register & USB_EP_CTR_RX) != 0U) {
        uint8_t is_setup = (endpoint_register & USB_EP_SETUP) != 0U;

        if ((endpoint == USB_ENDPOINT_CONTROL) && (is_setup != 0U) &&
            ((endpoint_register & USB_EP_CTR_TX) != 0U)) {
          endpoint_clear_ctr_tx(endpoint);
        }
        endpoint_clear_ctr_rx(endpoint);
        if (endpoint == USB_ENDPOINT_CONTROL) {
          handle_endpoint0_rx(is_setup);
          if (is_setup != 0U) {
            continue;
          }
        } else if (endpoint == USB_ENDPOINT_DAP_OUT) {
          handle_dap_rx(endpoint_register);
          continue;
        } else if (endpoint == USB_ENDPOINT_CDC_OUT) {
          cdc_handle_out();
          continue;
        }
      }
    }

    if ((endpoint_register & USB_EP_CTR_TX) != 0U) {
      endpoint_clear_ctr_tx(endpoint);
      if (endpoint == USB_ENDPOINT_CONTROL) {
        handle_endpoint0_tx();
      } else if (endpoint == USB_ENDPOINT_DAP_IN) {
        handle_dap_tx();
      } else if (endpoint == USB_ENDPOINT_CDC_IN) {
        cdc_handle_in();
      }
    }
  }

  status = USB_ISTR;
  if ((status & USB_ISTR_SUSP) != 0U) {
    USB_ISTR = (uint16_t)~USB_ISTR_SUSP;
  }
  if ((status & USB_ISTR_WKUP) != 0U) {
    USB_ISTR = (uint16_t)~USB_ISTR_WKUP;
  }
}

void usb_device_init(void) {
  volatile uint32_t delay;

  RCC_APB2ENR |= 1UL << 2;

  /* Force D+ low briefly so a host sees a disconnect after a warm reset. */
  GPIOA_BRR = 1UL << 12;
  GPIOA_CRH = (GPIOA_CRH & ~(0xFUL << 16)) | (0x2UL << 16);
  for (delay = SYSTEM_CORE_CLOCK_HZ / 100U; delay != 0U; delay--) {
    __asm volatile("nop");
  }
  GPIOA_CRH = (GPIOA_CRH & ~(0xFUL << 16)) | (0x4UL << 16);

  RCC_APB1ENR |= 1UL << 23;
  RCC_APB1RSTR |= 1UL << 23;
  RCC_APB1RSTR &= ~(1UL << 23);

  USB_CNTR = USB_CNTR_FRES;
  USB_CNTR = 0U;
  USB_ISTR = 0U;
  usb_bus_reset();
  USB_CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM | USB_CNTR_SUSPM | USB_CNTR_WKUPM;

  NVIC_ICPR0 = 1UL << 20;
  NVIC_IPR[20] = 0x80U;
  NVIC_ISER0 = 1UL << 20;
}

uint8_t usb_has_pending_work(void) {
  if (dap_rx_head != dap_rx_tail) {
    return 1U;
  }
#if USB_CDC_ENABLED
  if (cdc_out_pending != 0U) {
    return 1U;
  }
#endif
  return 0U;
}

uint8_t usb_dap_tx_full(void) {
  if (usb_configuration == 0U) {
    return 1U;
  }
  return (uint8_t)((dap_tx_inflight >= 2U) &&
                   ((uint8_t)(dap_tx_head - dap_tx_tail) >= DAP_RING_SIZE));
}

uint8_t usb_dap_read(uint8_t packet[USB_DAP_PACKET_SIZE],
                     uint32_t *generation) {
  uint32_t gen;
  uint8_t tail;
  uint8_t slot_idx;
  uint8_t length;
  uint32_t primask;

  gen = usb_generation;
  tail = dap_rx_tail;
  if (dap_rx_head == tail) {
    return 0U;
  }

  slot_idx = tail & DAP_RING_MASK;
  length = dap_rx_len[slot_idx];
  if (length > USB_DAP_PACKET_SIZE) {
    length = USB_DAP_PACKET_SIZE;
  }
  memcpy(packet, dap_rx_ring[slot_idx], length);
  if (length < USB_DAP_PACKET_SIZE) {
    memset(packet + length, 0, USB_DAP_PACKET_SIZE - length);
  }

  primask = platform_irq_save();
  if (gen != usb_generation) {
    /* USB reset or re-configuration occurred mid-copy; discard cleanly. */
    platform_irq_restore(primask);
    return 0U;
  }

  dap_rx_tail = (uint8_t)(tail + 1U);
  *generation = gen;
  DAP_TransferAbort = 0U;

  if ((dap_rx_nak != 0U) && (usb_configuration != 0U)) {
    dap_rx_nak = 0U;
    endpoint_toggle_dtog_tx(USB_ENDPOINT_DAP_OUT);
  }

  platform_irq_restore(primask);
  return 1U;
}

uint8_t usb_dap_write(const uint8_t *packet, uint16_t length,
                      uint32_t generation) {
  uint8_t head;
  uint8_t direct_pma = 0U;
  uint32_t primask;

  if (length > USB_DAP_PACKET_SIZE) {
    length = USB_DAP_PACKET_SIZE;
  }

  /* Fast path: write straight into the free ping-pong PMA buffer with IRQs
   * enabled when no packets are queued ahead of us. */
  if ((dap_tx_inflight < 2U) && (dap_tx_head == dap_tx_tail)) {
    dap_tx_load_pma(dap_tx_sw_buf, packet, length);
    direct_pma = 1U;
  } else {
    head = dap_tx_head;
    if ((uint8_t)(head - dap_tx_tail) >= DAP_RING_SIZE) {
      return USB_DAP_WRITE_BUSY;
    }
    memcpy(dap_tx_ring[head & DAP_RING_MASK], packet, length);
    dap_tx_len[head & DAP_RING_MASK] = length;
  }

  primask = platform_irq_save();
  if (generation != usb_generation) {
    platform_irq_restore(primask);
    return USB_DAP_WRITE_STALE;
  }
  if (usb_configuration == 0U) {
    platform_irq_restore(primask);
    return USB_DAP_WRITE_BUSY;
  }

  if (direct_pma != 0U) {
    if (dap_tx_inflight == 0U) {
      endpoint_toggle_dtog_rx(USB_ENDPOINT_DAP_IN);
      dap_tx_sw_buf ^= 1U;
      dap_tx_inflight = 1U;
    } else {
      dap_tx_inflight = 2U;
    }
  } else if (dap_tx_inflight == 0U) {
    /* Both PMA buffers finished while we copied into the ring: start now. */
    dap_tx_load_pma(dap_tx_sw_buf, packet, length);
    endpoint_toggle_dtog_rx(USB_ENDPOINT_DAP_IN);
    dap_tx_sw_buf ^= 1U;
    dap_tx_inflight = 1U;
  } else if ((dap_tx_inflight == 1U) && (dap_tx_head == dap_tx_tail)) {
    /* One PMA slot freed up while we copied into the ring: preload now. */
    dap_tx_load_pma(dap_tx_sw_buf, packet, length);
    dap_tx_inflight = 2U;
  } else {
    if ((uint8_t)(dap_tx_head - dap_tx_tail) >= DAP_RING_SIZE) {
      platform_irq_restore(primask);
      return USB_DAP_WRITE_BUSY;
    }
    dap_tx_head = (uint8_t)(dap_tx_head + 1U);
  }

  platform_irq_restore(primask);
  return USB_DAP_WRITE_OK;
}