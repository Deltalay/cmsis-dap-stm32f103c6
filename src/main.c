#include <stdint.h>
#include <string.h>

#include "DAP_config.h"
#include "DAP.h"
#include "dap_validate.h"
#include "platform.h"
#include "uart.h"
#include "usb_device.h"

#define ACTIVITY_HOLD_MS 25U

int main(void) {
  uint8_t request[DAP_PACKET_SIZE];
  uint8_t response[DAP_PACKET_SIZE];
  uint8_t write_status;
  uint8_t activity_active = 0U;
  uint32_t request_generation;
  uint32_t activity_deadline = 0U;
  
  DAP_Setup();
  uart_hw_init();
  platform_systick_init();
  usb_device_init();

  for (;;) {
    if (usb_hid_read(request, &request_generation) != 0U) {
      LED_ACTIVITY_OUT(1U);
      activity_active = 1U;
      memset(response, 0, sizeof(response));
      (void)DAP_ExecuteCommand(request, response);

      do {
        write_status = usb_hid_write(response, request_generation);
        if (write_status == USB_HID_WRITE_BUSY) {
          platform_wait_for_interrupt();
        }
      } while (write_status == USB_HID_WRITE_BUSY);
      activity_deadline = platform_millis() + ACTIVITY_HOLD_MS;
    }

    usb_cdc_poll();

    if ((activity_active != 0U) &&
        ((int32_t)(platform_millis() - activity_deadline) >= 0)) {
      LED_ACTIVITY_OUT(0U);
      activity_active = 0U;
    }

    platform_wait_for_interrupt();
  }
}