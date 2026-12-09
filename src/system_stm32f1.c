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

#define IWDG_KR         REG32(0x40003000UL)
#define IWDG_PR         REG32(0x40003004UL)
#define IWDG_RLR        REG32(0x40003008UL)
#define IWDG_SR         REG32(0x4000300CUL)
#define DBGMCU_CR       REG32(0xE0042004UL)

/* Busy-wait limit for oscillator and PLL start-up, in loop passes. On the
 * 8 MHz internal oscillator this is a few hundred milliseconds; a working
 * crystal is ready in a few milliseconds. */
#define CLOCK_TIMEOUT   200000UL

static uint32_t wait_for_bits(uint32_t address, uint32_t mask, uint32_t value) {
  uint32_t timeout = CLOCK_TIMEOUT;

  while ((REG32(address) & mask) != value) {
    if (--timeout == 0U) {
      return 0U;
    }
  }
  return 1U;
}

/* No usable crystal or PLL: USB cannot work, so say so. Blink PB8 (the
 * activity LED) at about 2 Hz instead of sitting there silently. */
static void clock_fault(void) {
  volatile uint32_t delay;

  REG32(0x40021018UL) |= (1UL << 3);                              /* GPIOB clock */
  REG32(0x40010C04UL) = (REG32(0x40010C04UL) & ~0xFUL) | 0x2UL;   /* PB8: 2 MHz push-pull */
  for (;;) {
    REG32(0x40010C0CUL) ^= (1UL << 8);                            /* toggle PB8 */
    for (delay = 400000UL; delay != 0U; delay--) {
    }
  }
}

void SystemInit(void) {
  RCC_CR |= RCC_CR_HSION;
  if (wait_for_bits(0x40021000UL, RCC_CR_HSIRDY, RCC_CR_HSIRDY) == 0U) {
    clock_fault();
  }

  RCC_CFGR = 0U;
  RCC_CR &= ~RCC_CR_PLLON;
  if (wait_for_bits(0x40021000UL, RCC_CR_PLLRDY, 0U) == 0U) {
    clock_fault();
  }

  /* 8 MHz HSE * 9 = 72 MHz; USB uses PLL / 1.5 = 48 MHz. */
  RCC_CR |= RCC_CR_HSEON;
  if (wait_for_bits(0x40021000UL, RCC_CR_HSERDY, RCC_CR_HSERDY) == 0U) {
    clock_fault();
  }
  FLASH_ACR = FLASH_ACR_PRFTBE | 2U;
  RCC_CFGR = (4UL << 8) |       /* APB1 = HCLK / 2 */
             (2UL << 14) |      /* ADC = PCLK2 / 6 */
             (1UL << 16) |      /* PLL source = HSE */
             (7UL << 18);       /* PLL multiplier = 9 */

  RCC_CR |= RCC_CR_PLLON;
  if (wait_for_bits(0x40021000UL, RCC_CR_PLLRDY, RCC_CR_PLLRDY) == 0U) {
    clock_fault();
  }

  RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL;
  if (wait_for_bits(0x40021004UL, 3UL << 2, 2UL << 2) == 0U) {
    clock_fault();
  }

  SCB_VTOR = 0x08000000UL;
}

void platform_watchdog_init(void) {
  uint32_t timeout = CLOCK_TIMEOUT;

  DBGMCU_CR |= (1UL << 8);      /* freeze the watchdog while a debugger halts the core */
  IWDG_KR = 0xCCCCU;            /* start (also starts the 40 kHz LSI) */
  IWDG_KR = 0x5555U;            /* unlock PR and RLR */
  IWDG_PR = 6U;                 /* LSI / 256 = about 156 Hz */
  IWDG_RLR = 2000U;             /* 2000 / 156 Hz = about 13 s (LSI is 30 to 60 kHz) */
  while ((IWDG_SR != 0U) && (--timeout != 0U)) {
  }
  IWDG_KR = 0xAAAAU;            /* load the counter */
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