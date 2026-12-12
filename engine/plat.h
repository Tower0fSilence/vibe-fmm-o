/* Vibe FM port shim for the FM-1 plat.h contract used by drone.c.
 * PLAT_RAM_CODE / PLAT_FAR are no-ops in WebAssembly; the second core does not
 * exist on this host, so plat_cpu2_* report "off" and drone_render runs the
 * chord job inline (its own fallback path). */
#pragma once
#include <stdint.h>
#include <stddef.h>
void *memcpy(void *d, const void *s, size_t n);
void *memset(void *d, int c, size_t n);
void *memmove(void *d, const void *s, size_t n);
int memcmp(const void *a, const void *b, size_t n);
#define PLAT_RAM_CODE
#define PLAT_FAR(x) (x)
static inline int plat_cpu2_on(void) { return 0; }
static inline int plat_cpu2_run(void (*job)(uint32_t), uint32_t n) { (void)job; (void)n; return 0; }
static inline int plat_cpu2_wait(void) { return 0; }
