#include "platform.h"

#define REG32(address) (*(volatile uint32_t *)(address))

#define RCC_CR          REG32(0x40021000UL)
#define RCC_CFGR        REG32(0x40021004UL)
#define FLASH_ACR       REG32(0x40022000UL)
#define SCB_VTOR        REG32(0xE000ED08UL)
#define SYST_CSR        REG32(0xE000E010UL)
#define SYST_RVR        REG32(0xE000E014UL)
#define SYST_CVR        REG32(0xE000E018UL)

#define RCC_CR_HSION    (1UL << 0)
#define RCC_CR_HSIRDY   (1UL << 1)
#define RCC_CR_HSEON    (1UL << 16)
#define RCC_CR_HSERDY   (1UL << 17)
#define RCC_CR_PLLON    (1UL << 24)
#define RCC_CR_PLLRDY   (1UL << 25)

#define FLASH_ACR_PRFTBE (1UL << 4)

static volatile uint32_t system_ticks;

void SystemInit(void) {
  RCC_CR |= RCC_CR_HSION;
  while ((RCC_CR & RCC_CR_HSIRDY) == 0U) {
  }

  RCC_CFGR = 0U;
  RCC_CR &= ~RCC_CR_PLLON;
  while ((RCC_CR & RCC_CR_PLLRDY) != 0U) {
  }

  /* 8 MHz HSE * 9 = 72 MHz; USB uses PLL / 1.5 = 48 MHz. */
  RCC_CR |= RCC_CR_HSEON;
  while ((RCC_CR & RCC_CR_HSERDY) == 0U) {
  }
  FLASH_ACR = FLASH_ACR_PRFTBE | 2U;
  RCC_CFGR = (4UL << 8) |       /* APB1 = HCLK / 2 */
             (2UL << 14) |      /* ADC = PCLK2 / 6 */
             (1UL << 16) |      /* PLL source = HSE */
             (7UL << 18);       /* PLL multiplier = 9 */

  RCC_CR |= RCC_CR_PLLON;
  while ((RCC_CR & RCC_CR_PLLRDY) == 0U) {
  }

  RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL;
  while ((RCC_CFGR & (3UL << 2)) != (2UL << 2)) {
  }

  SCB_VTOR = 0x08000000UL;
}

void platform_systick_init(void) {
  system_ticks = 0U;
  SYST_RVR = (SYSTEM_CORE_CLOCK_HZ / 1000U) - 1U;
  SYST_CVR = 0U;
  SYST_CSR = 7U;
}

uint32_t platform_millis(void) {
  return system_ticks;
}

void SysTick_Handler(void) {
  system_ticks++;
}
