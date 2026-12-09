#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>

/* SystemInit always runs the core at 72 MHz from the 8 MHz crystal (USB needs
 * it). The constant below must match, because baud rates, SysTick, SWD timing
 * and DAP timestamps are all derived from it. */
#ifdef SYSTEM_CLOCK_HSI
#warning "SYSTEM_CLOCK_HSI is ignored: the firmware always runs at 72 MHz from the crystal"
#endif
#ifndef SYSTEM_CORE_CLOCK_HZ
#define SYSTEM_CORE_CLOCK_HZ 72000000U
#endif

void SystemInit(void);
void platform_systick_init(void);
uint32_t platform_millis(void);

/* Independent watchdog: about 13 s. Reloaded once per main-loop pass, which
 * comes round at least every millisecond (SysTick wakes the loop). */
void platform_watchdog_init(void);

static inline void platform_watchdog_kick(void) {
  *(volatile uint32_t *)0x40003000UL = 0xAAAAUL;   /* IWDG_KR reload */
}

static inline uint32_t platform_irq_save(void) {
  uint32_t primask;
  __asm volatile ("mrs %0, primask\n"
                  "cpsid i"
                  : "=r" (primask) :: "memory");
  return primask;
}

static inline void platform_irq_restore(uint32_t primask) {
  if ((primask & 1U) == 0U) {
    __asm volatile ("cpsie i" ::: "memory");
  }
}

static inline void platform_wait_for_interrupt(void) {
  __asm volatile ("wfi");
}

#endif