#include <stddef.h>

void *memcpy(void *destination, const void *source, size_t count) {
  unsigned char *dst = (unsigned char *)destination;
  const unsigned char *src = (const unsigned char *)source;

  while (count-- != 0U) {
    *dst++ = *src++;
  }
  return destination;
}

void *memset(void *destination, int value, size_t count) {
  unsigned char *dst = (unsigned char *)destination;

  while (count-- != 0U) {
    *dst++ = (unsigned char)value;
  }
  return destination;
}
