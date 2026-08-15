#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>

#ifndef SYSTEM_CORE_CLOCK_HZ
#if defined(SYSTEM_CLOCK_HSI)
#define SYSTEM_CORE_CLOCK_HZ 48000000U
#else
#define SYSTEM_CORE_CLOCK_HZ 72000000U
#endif
#endif

void SystemInit(void);
void platform_systick_init(void);
uint32_t platform_millis(void);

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
