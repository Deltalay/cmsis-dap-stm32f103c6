#ifndef USB_DEVICE_H
#define USB_DEVICE_H

#include <stdint.h>

#define USB_HID_PACKET_SIZE 64U

#define USB_HID_WRITE_BUSY  0U
#define USB_HID_WRITE_OK    1U
#define USB_HID_WRITE_STALE 2U

void usb_device_init(void);

/* CDC virtual COM port <-> USART1 bridge. Call regularly from the main loop. */
void usb_cdc_poll(void);
uint8_t usb_hid_read(uint8_t packet[USB_HID_PACKET_SIZE], uint32_t *generation);
uint8_t usb_hid_write(const uint8_t packet[USB_HID_PACKET_SIZE],
                      uint32_t generation);

#endif