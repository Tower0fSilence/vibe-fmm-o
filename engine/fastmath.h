/* Vibe FM port shim: drone.c carries its own punning-free fastmath copies
 * (ram_*); this header only supplies the FM_* constants it references. */
#pragma once
#define FM_PI 3.14159265358979f
#define FM_TWO_PI 6.28318530717959f
#define FM_LOG2E 1.44269504088896f
