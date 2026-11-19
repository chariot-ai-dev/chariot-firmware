#ifndef HX711_H
#define HX711_H
#include <stdbool.h>
#include <stdint.h>
void hx711_init(void);
bool hx711_both_ready(void);
/* clock both chips together (shared SCK), 24 bits + 1 pulse = channel A, gain 128 next */
void hx711_read_both(int32_t *a, int32_t *b);
bool hx711_ready(int ch);
#endif
