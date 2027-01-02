/* The receiver as pair.c sees it. Implemented in pair_rx.c, which is compiled against the receiver's own headers. */
#ifndef PAIR_RX_H
#define PAIR_RX_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t now_ms, hold_ack;
    bool line, vehicle_armed, remote_hold, parked;
} rx_in_t;

typedef struct {
    bool owns, driving, want_hold, want_manual, start_self;
    int throttle, steering;       /* -1000..1000 */
    uint32_t hold_seq;
} rx_out_t;

void rx_init(void);
void rx_step(const rx_in_t *in, const uint8_t *bytes, size_t n, rx_out_t *out);   /* once per ms */
#endif
