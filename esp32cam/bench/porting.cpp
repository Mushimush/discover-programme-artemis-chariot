#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <chrono>
#include "edge-impulse-sdk/porting/ei_classifier_porting.h"
EI_IMPULSE_ERROR ei_run_impulse_check_canceled() { return EI_IMPULSE_OK; }
EI_IMPULSE_ERROR ei_sleep(int32_t) { return EI_IMPULSE_OK; }
uint64_t ei_read_timer_us() { return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
uint64_t ei_read_timer_ms() { return ei_read_timer_us() / 1000; }
void ei_printf(const char *fmt, ...) { va_list a; va_start(a, fmt); vfprintf(stderr, fmt, a); va_end(a); }
void ei_printf_float(float f) { fprintf(stderr, "%f", f); }
void *ei_malloc(size_t s) { return malloc(s); }
void *ei_calloc(size_t n, size_t s) { return calloc(n, s); }
void ei_free(void *p) { free(p); }
void ei_putchar(char c) { fputc(c, stderr); }
extern "C" void DebugLog(const char *s) { fputs(s, stderr); }
