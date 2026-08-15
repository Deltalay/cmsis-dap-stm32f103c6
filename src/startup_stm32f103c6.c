#include <stdint.h>

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

void SystemInit(void);
int main(void);
void SysTick_Handler(void);
void USB_LP_CAN1_RX0_IRQHandler(void);

void Reset_Handler(void);
void Default_Handler(void);

void NMI_Handler(void)       __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void) __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)       __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)    __attribute__((weak, alias("Default_Handler")));

typedef void (*isr_handler_t)(void);

__attribute__((section(".isr_vector"), used, aligned(128)))
const isr_handler_t vector_table[] = {
  (isr_handler_t)&_estack,
  Reset_Handler,
  NMI_Handler,
  HardFault_Handler,
  MemManage_Handler,
  BusFault_Handler,
  UsageFault_Handler,
  0, 0, 0, 0,
  SVC_Handler,
  DebugMon_Handler,
  0,
  PendSV_Handler,
  SysTick_Handler,

  Default_Handler, /* WWDG */
  Default_Handler, /* PVD */
  Default_Handler, /* TAMPER */
  Default_Handler, /* RTC */
  Default_Handler, /* FLASH */
  Default_Handler, /* RCC */
  Default_Handler, /* EXTI0 */
  Default_Handler, /* EXTI1 */
  Default_Handler, /* EXTI2 */
  Default_Handler, /* EXTI3 */
  Default_Handler, /* EXTI4 */
  Default_Handler, /* DMA1 Channel 1 */
  Default_Handler, /* DMA1 Channel 2 */
  Default_Handler, /* DMA1 Channel 3 */
  Default_Handler, /* DMA1 Channel 4 */
  Default_Handler, /* DMA1 Channel 5 */
  Default_Handler, /* DMA1 Channel 6 */
  Default_Handler, /* DMA1 Channel 7 */
  Default_Handler, /* ADC1/ADC2 */
  Default_Handler, /* USB HP / CAN1 TX */
  USB_LP_CAN1_RX0_IRQHandler
};

void Reset_Handler(void) {
  uint32_t *src = &_sidata;
  uint32_t *dst = &_sdata;

  while (dst < &_edata) {
    *dst++ = *src++;
  }

  dst = &_sbss;
  while (dst < &_ebss) {
    *dst++ = 0U;
  }

  SystemInit();
  (void)main();

  for (;;) {
  }
}

void Default_Handler(void) {
  for (;;) {
  }
}
