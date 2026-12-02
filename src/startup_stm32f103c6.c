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
void USART1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

void Reset_Handler(void);
void Default_Handler(void);

void NMI_Handler(void) __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void) __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void) __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void) __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void) __attribute__((weak, alias("Default_Handler")));

typedef void (*isr_handler_t)(void);

__attribute__((section(".isr_vector"), used, aligned(256)))
const isr_handler_t vector_table[] = {
    (isr_handler_t)&_estack,
    Reset_Handler,
    NMI_Handler,
    HardFault_Handler,
    MemManage_Handler,
    BusFault_Handler,
    UsageFault_Handler,
    0,
    0,
    0,
    0,
    SVC_Handler,
    DebugMon_Handler,
    0,
    PendSV_Handler,
    SysTick_Handler,

    Default_Handler,            /* WWDG */
    Default_Handler,            /* PVD */
    Default_Handler,            /* TAMPER */
    Default_Handler,            /* RTC */
    Default_Handler,            /* FLASH */
    Default_Handler,            /* RCC */
    Default_Handler,            /* EXTI0 */
    Default_Handler,            /* EXTI1 */
    Default_Handler,            /* EXTI2 */
    Default_Handler,            /* EXTI3 */
    Default_Handler,            /* EXTI4 */
    Default_Handler,            /* DMA1 Channel 1 */
    Default_Handler,            /* DMA1 Channel 2 */
    Default_Handler,            /* DMA1 Channel 3 */
    Default_Handler,            /* DMA1 Channel 4 */
    Default_Handler,            /* DMA1 Channel 5 */
    Default_Handler,            /* DMA1 Channel 6 */
    Default_Handler,            /* DMA1 Channel 7 */
    Default_Handler,            /* ADC1/ADC2 */
    Default_Handler,            /* USB HP / CAN1 TX */
    USB_LP_CAN1_RX0_IRQHandler, /* USB LP / CAN1 RX0 (IRQ 20) */
    Default_Handler,            /* CAN1 RX1 */
    Default_Handler,            /* CAN1 SCE */
    Default_Handler,            /* EXTI9_5 */
    Default_Handler,            /* TIM1 BRK */
    Default_Handler,            /* TIM1 UP */
    Default_Handler,            /* TIM1 TRG/COM */
    Default_Handler,            /* TIM1 CC */
    Default_Handler,            /* TIM2 */
    Default_Handler,            /* TIM3 */
    Default_Handler,            /* TIM4 */
    Default_Handler,            /* I2C1 EV */
    Default_Handler,            /* I2C1 ER */
    Default_Handler,            /* I2C2 EV */
    Default_Handler,            /* I2C2 ER */
    Default_Handler,            /* SPI1 */
    Default_Handler,            /* SPI2 */
    USART1_IRQHandler           /* USART1 (IRQ 37) */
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
