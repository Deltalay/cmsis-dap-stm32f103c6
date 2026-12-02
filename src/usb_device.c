#include <stdint.h>
#include <string.h>

#include "DAP.h"
#include "DAP_config.h"
#include "platform.h"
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
#define USB_ISTR_RESET 0x0400U
#define USB_ISTR_SUSP 0x0800U
#define USB_ISTR_WKUP 0x1000U
#define USB_ISTR_CTR 0x8000U

#define USB_DADDR_EF 0x0080U

#define USB_ENDPOINT_CONTROL 0U
#define USB_ENDPOINT_HID 1U
#define USB_ENDPOINT_CDC_INT 2U
#define USB_ENDPOINT_CDC_OUT 3U
#define USB_ENDPOINT_CDC_IN 4U

#define PMA_EP0_TX 0x0040U
#define PMA_EP0_RX 0x0080U
#define PMA_EP1_TX 0x00C0U
#define PMA_EP1_RX 0x0100U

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

#define HID_REQ_GET_REPORT 0x01U
#define HID_REQ_GET_IDLE 0x02U
#define HID_REQ_GET_PROTOCOL 0x03U
#define HID_REQ_SET_IDLE 0x0AU
#define HID_REQ_SET_PROTOCOL 0x0BU

#define USB_DESC_DEVICE 0x01U
#define USB_DESC_CONFIGURATION 0x02U
#define USB_DESC_STRING 0x03U
#define USB_DESC_HID 0x21U
#define USB_DESC_REPORT 0x22U

#define USB_RECIPIENT_MASK 0x1FU
#define USB_RECIPIENT_ENDPOINT 0x02U
#define USB_REQUEST_TYPE_MASK 0x60U
#define USB_REQUEST_TYPE_CLASS 0x20U

#define USB_EPREG_MASK                                                         \
  (USB_EP_CTR_RX | USB_EP_SETUP | USB_EP_TYPE | USB_EP_KIND | USB_EP_CTR_TX |  \
   USB_EP_ADDRESS)

static const uint8_t device_descriptor[] = {18U,
                                            USB_DESC_DEVICE,
                                            0x00U,
                                            0x02U,
                                            0x00U,
                                            0x00U,
                                            0x00U,
                                            64U,
                                            (uint8_t)(USB_DEVICE_VID & 0xFFU),
                                            (uint8_t)(USB_DEVICE_VID >> 8),
                                            (uint8_t)(USB_DEVICE_PID & 0xFFU),
                                            (uint8_t)(USB_DEVICE_PID >> 8),
                                            0x00U,
                                            0x01U,
                                            1U,
                                            2U,
                                            3U,
                                            1U};

static const uint8_t hid_report_descriptor[] = {0x06U, 0x00U,
                                                0xFFU, 0x09U,
                                                0x01U, 0xA1U,
                                                0x01U, 0x15U,
                                                0x00U, 0x26U,
                                                0xFFU, 0x00U,
                                                0x75U, 0x08U,
                                                0x95U, USB_HID_PACKET_SIZE,
                                                0x09U, 0x01U,
                                                0x81U, 0x02U,
                                                0x95U, USB_HID_PACKET_SIZE,
                                                0x09U, 0x01U,
                                                0x91U, 0x02U,
                                                0xC0U};

static const uint8_t configuration_descriptor[] = {
    9U,
    USB_DESC_CONFIGURATION,
    41U,
    0U,
    1U,
    1U,
    0U,
    0x80U,
    50U,

    9U,
    0x04U,
    0U,
    0U,
    2U,
    0x03U,
    0x00U,
    0x00U,
    0U,

    9U,
    USB_DESC_HID,
    0x11U,
    0x01U,
    0U,
    1U,
    USB_DESC_REPORT,
    (uint8_t)(sizeof(hid_report_descriptor) & 0xFFU),
    (uint8_t)(sizeof(hid_report_descriptor) >> 8),

    7U,
    0x05U,
    0x01U,
    0x03U,
    USB_HID_PACKET_SIZE,
    0U,
    1U,

    7U,
    0x05U,
    0x81U,
    0x03U,
    USB_HID_PACKET_SIZE,
    0U,
    1U};

static const uint8_t language_descriptor[] = {4U, USB_DESC_STRING, 0x09U,
                                              0x04U};

static uint8_t string_descriptor[64];
static uint8_t hid_out_packet[USB_HID_PACKET_SIZE];
static volatile uint8_t hid_out_pending;
static volatile uint8_t hid_tx_busy;
static volatile uint8_t usb_configuration;
static volatile uint8_t pending_address;
static volatile uint32_t usb_generation;
static uint8_t hid_idle_rate;
static uint8_t hid_protocol = 1U;

static void pma_write16(uint16_t offset, uint16_t value) {
  REG16(USB_PMA_BASE + ((uint32_t)offset * 2U)) = value;
}

static uint16_t pma_read16(uint16_t offset) {
  return REG16(USB_PMA_BASE + ((uint32_t)offset * 2U));
}

static void pma_write(uint16_t offset, const uint8_t *source, uint16_t length) {
  uint16_t value;

  while (length != 0U) {
    value = *source++;
    length--;
    if (length != 0U) {
      value |= (uint16_t)(*source++) << 8;
      length--;
    }
    pma_write16(offset, value);
    offset += 2U;
  }
}

static void pma_read(uint16_t offset, uint8_t *destination, uint16_t length) {
  uint16_t value;

  while (length != 0U) {
    value = pma_read16(offset);
    *destination++ = (uint8_t)value;
    length--;
    if (length != 0U) {
      *destination++ = (uint8_t)(value >> 8);
      length--;
    }
    offset += 2U;
  }
}

static uint16_t encode_rx_capacity(uint16_t length) {
  if (length > 62U) {
    return (uint16_t)(0x8000U | ((((length + 31U) / 32U) - 1U) << 10));
  }
  return (uint16_t)(((length + 1U) / 2U) << 10);
}

static void btable_set_tx_address(uint8_t endpoint, uint16_t address) {
  pma_write16(BTABLE_TX_ADDR(endpoint), address);
}

static void btable_set_tx_count(uint8_t endpoint, uint16_t count) {
  pma_write16(BTABLE_TX_COUNT(endpoint), count);
}

static void btable_set_rx_address(uint8_t endpoint, uint16_t address) {
  pma_write16(BTABLE_RX_ADDR(endpoint), address);
}

static void btable_set_rx_capacity(uint8_t endpoint, uint16_t capacity) {
  pma_write16(BTABLE_RX_COUNT(endpoint), encode_rx_capacity(capacity));
}

static uint16_t btable_get_rx_count(uint8_t endpoint) {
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
  case USB_DESC_HID:
    *length = 9U;
    return &configuration_descriptor[18];
  case USB_DESC_REPORT:
    *length = sizeof(hid_report_descriptor);
    return hid_report_descriptor;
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

static void hid_endpoint_disable(void) {
  endpoint_set_tx_status(USB_ENDPOINT_HID, USB_EP_DISABLED);
  endpoint_set_rx_status(USB_ENDPOINT_HID, USB_EP_DISABLED);
  hid_out_pending = 0U;
  hid_tx_busy = 0U;
}

static void hid_endpoint_configure(void) {
  endpoint_prepare(USB_ENDPOINT_HID, USB_EP_TYPE_INTERRUPT);
  btable_set_tx_address(USB_ENDPOINT_HID, PMA_EP1_TX);
  btable_set_tx_count(USB_ENDPOINT_HID, 0U);
  btable_set_rx_address(USB_ENDPOINT_HID, PMA_EP1_RX);
  btable_set_rx_capacity(USB_ENDPOINT_HID, USB_HID_PACKET_SIZE);
  hid_out_pending = 0U;
  hid_tx_busy = 0U;
  endpoint_set_tx_status(USB_ENDPOINT_HID, USB_EP_NAK_TX);
  endpoint_set_rx_status(USB_ENDPOINT_HID, USB_EP_VALID_RX);
}

static void usb_bus_reset(void) {
  USB_BTABLE = 0U;
  pending_address = 0xFFU;
  usb_configuration = 0U;
  usb_generation++;
  hid_idle_rate = 0U;
  hid_protocol = 1U;
  hid_out_pending = 0U;
  hid_tx_busy = 0U;

  endpoint_prepare(USB_ENDPOINT_CONTROL, USB_EP_TYPE_CONTROL);
  btable_set_tx_address(USB_ENDPOINT_CONTROL, PMA_EP0_TX);
  btable_set_tx_count(USB_ENDPOINT_CONTROL, 0U);
  btable_set_rx_address(USB_ENDPOINT_CONTROL, PMA_EP0_RX);
  btable_set_rx_capacity(USB_ENDPOINT_CONTROL, USB_HID_PACKET_SIZE);
  endpoint_set_tx_status(USB_ENDPOINT_CONTROL, USB_EP_NAK_TX);
  endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);

  hid_endpoint_disable();
  USB_DADDR = USB_DADDR_EF;
}

static void endpoint0_send_limited(const uint8_t *data, uint16_t available,
                                   uint16_t requested) {
  uint16_t length = available;
  if (length > requested) {
    length = requested;
  }
  if (length > USB_HID_PACKET_SIZE) {
    length = USB_HID_PACKET_SIZE;
  }
  endpoint0_send(data, length);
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
        hid_endpoint_configure();
      } else {
        hid_endpoint_disable();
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
        ((index & 0x7FU) == USB_ENDPOINT_HID)) {
      uint16_t endpoint = USB_EP(USB_ENDPOINT_HID);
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
        (value == 0U) && ((index & 0x7FU) == USB_ENDPOINT_HID) &&
        (usb_configuration != 0U)) {
      if ((index & 0x80U) != 0U) {
        endpoint_reset_tx_toggle(USB_ENDPOINT_HID);
        hid_tx_busy = 0U;
        endpoint_set_tx_status(USB_ENDPOINT_HID, USB_EP_NAK_TX);
      } else {
        endpoint_reset_rx_toggle(USB_ENDPOINT_HID);
        endpoint_set_rx_status(USB_ENDPOINT_HID, (hid_out_pending == 0U)
                                                     ? USB_EP_VALID_RX
                                                     : USB_EP_NAK_RX);
      }
      endpoint0_send(0, 0U);
    } else {
      endpoint0_stall();
    }
    break;

  case USB_REQ_SET_FEATURE:
    if (((setup[0] & USB_RECIPIENT_MASK) == USB_RECIPIENT_ENDPOINT) &&
        (value == 0U) && ((index & 0x7FU) == USB_ENDPOINT_HID) &&
        (usb_configuration != 0U)) {
      if ((index & 0x80U) != 0U) {
        endpoint_set_tx_status(USB_ENDPOINT_HID, USB_EP_STALL_TX);
      } else {
        endpoint_set_rx_status(USB_ENDPOINT_HID, USB_EP_STALL_RX);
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
    if ((value == 0U) && (index == 0U)) {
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

static void handle_hid_setup(const uint8_t setup[8]) {
  uint8_t request = setup[1];
  uint16_t value = (uint16_t)setup[2] | ((uint16_t)setup[3] << 8);
  uint16_t requested = (uint16_t)setup[6] | ((uint16_t)setup[7] << 8);
  static const uint8_t empty_report[USB_HID_PACKET_SIZE] = {0U};
  uint8_t response;

  switch (request) {
  case HID_REQ_GET_REPORT:
    endpoint0_send_limited(empty_report, sizeof(empty_report), requested);
    break;
  case HID_REQ_GET_IDLE:
    response = hid_idle_rate;
    endpoint0_send_limited(&response, 1U, requested);
    break;
  case HID_REQ_GET_PROTOCOL:
    response = hid_protocol;
    endpoint0_send_limited(&response, 1U, requested);
    break;
  case HID_REQ_SET_IDLE:
    hid_idle_rate = (uint8_t)(value >> 8);
    endpoint0_send(0, 0U);
    break;
  case HID_REQ_SET_PROTOCOL:
    hid_protocol = (uint8_t)value;
    endpoint0_send(0, 0U);
    break;
  default:
    endpoint0_stall();
    break;
  }
}

static void handle_endpoint0_rx(uint8_t is_setup) {
  uint8_t setup[8];
  uint16_t count;

  if (is_setup != 0U) {
    pending_address = 0xFFU;
    pma_read(PMA_EP0_RX, setup, sizeof(setup));
    endpoint_set_tx_status(USB_ENDPOINT_CONTROL, USB_EP_NAK_TX);
    endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);

    if ((setup[0] & USB_REQUEST_TYPE_MASK) == USB_REQUEST_TYPE_CLASS) {
      handle_hid_setup(setup);
    } else {
      handle_standard_setup(setup);
    }
  } else {
    count = btable_get_rx_count(USB_ENDPOINT_CONTROL);
    (void)count;
    endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);
  }
}

static void handle_endpoint0_tx(void) {
  endpoint_set_tx_status(USB_ENDPOINT_CONTROL, USB_EP_NAK_TX);
  if (pending_address != 0xFFU) {
    USB_DADDR = USB_DADDR_EF | pending_address;
    pending_address = 0xFFU;
  }
  endpoint_set_rx_status(USB_ENDPOINT_CONTROL, USB_EP_VALID_RX);
}

static void handle_hid_rx(void) {
  uint16_t count = btable_get_rx_count(USB_ENDPOINT_HID);

  if ((usb_configuration != 0U) && (hid_out_pending == 0U)) {
    memset(hid_out_packet, 0, sizeof(hid_out_packet));
    if (count > USB_HID_PACKET_SIZE) {
      count = USB_HID_PACKET_SIZE;
    }
    pma_read(PMA_EP1_RX, hid_out_packet, count);
    if ((count != 0U) && (hid_out_packet[0] == ID_DAP_TransferAbort)) {
      DAP_TransferAbort = 1U;
      btable_set_rx_capacity(USB_ENDPOINT_HID, USB_HID_PACKET_SIZE);
      endpoint_set_rx_status(USB_ENDPOINT_HID, USB_EP_VALID_RX);
    } else {
      hid_out_pending = 1U;
    }
  }
}

static void handle_hid_tx(void) {
  hid_tx_busy = 0U;
  endpoint_set_tx_status(USB_ENDPOINT_HID, USB_EP_NAK_TX);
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

  while ((USB_ISTR & USB_ISTR_CTR) != 0U) {
    endpoint = (uint8_t)(USB_ISTR & USB_ISTR_EP_ID);
    endpoint_register = USB_EP(endpoint);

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
      } else if (endpoint == USB_ENDPOINT_HID) {
        handle_hid_rx();
      }
    }

    endpoint_register = USB_EP(endpoint);
    if ((endpoint_register & USB_EP_CTR_TX) != 0U) {
      endpoint_clear_ctr_tx(endpoint);
      if (endpoint == USB_ENDPOINT_CONTROL) {
        handle_endpoint0_tx();
      } else if (endpoint == USB_ENDPOINT_HID) {
        handle_hid_tx();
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

uint8_t usb_hid_read(uint8_t packet[USB_HID_PACKET_SIZE],
                     uint32_t *generation) {
  uint32_t primask = platform_irq_save();

  if (hid_out_pending == 0U) {
    platform_irq_restore(primask);
    return 0U;
  }

  memcpy(packet, hid_out_packet, USB_HID_PACKET_SIZE);
  *generation = usb_generation;
  DAP_TransferAbort = 0U;
  hid_out_pending = 0U;
  if (usb_configuration != 0U) {
    btable_set_rx_capacity(USB_ENDPOINT_HID, USB_HID_PACKET_SIZE);
    endpoint_set_rx_status(USB_ENDPOINT_HID, USB_EP_VALID_RX);
  }

  platform_irq_restore(primask);
  return 1U;
}

uint8_t usb_hid_write(const uint8_t packet[USB_HID_PACKET_SIZE],
                      uint32_t generation) {
  uint32_t primask = platform_irq_save();

  if (generation != usb_generation) {
    platform_irq_restore(primask);
    return USB_HID_WRITE_STALE;
  }
  if ((usb_configuration == 0U) || (hid_tx_busy != 0U)) {
    platform_irq_restore(primask);
    return USB_HID_WRITE_BUSY;
  }

  hid_tx_busy = 1U;
  pma_write(PMA_EP1_TX, packet, USB_HID_PACKET_SIZE);
  btable_set_tx_count(USB_ENDPOINT_HID, USB_HID_PACKET_SIZE);
  endpoint_set_tx_status(USB_ENDPOINT_HID, USB_EP_VALID_TX);

  platform_irq_restore(primask);
  return USB_HID_WRITE_OK;
}
