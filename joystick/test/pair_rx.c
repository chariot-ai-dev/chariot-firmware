/* Glue to the real receiver sources (joy_arb.c, joy_frame.c of the ArduPilot fork), see pair.c. The Makefile gives this
 * file and theirs the receiver's include path only, and renames their codec, so that both ends keep their own copy. */
#include "joy_arb.h"
#include "pair_rx.h"
#include <string.h>

static struct joy_arb arb;
static joy_parser_t parser;

void rx_init(void) { joy_arb_init(&arb); joy_parser_init(&parser); }

void rx_step(const rx_in_t *in, const uint8_t *bytes, size_t n, rx_out_t *out)
{
    joy_state_t frame;
    bool have = false;
    for (size_t i = 0; i < n; i++)
        if (joy_parser_push(&parser, bytes[i]) == JOY_TYPE_STATE &&
            joy_decode_state(joy_parser_payload(&parser), joy_parser_len(&parser), &frame) == 0) have = true;
    struct joy_arb_in ai;
    struct joy_arb_out ao;
    memset(&ai, 0, sizeof ai);
    ai.now_ms = in->now_ms;
    ai.new_frame = have ? &frame : NULL;
    ai.enable_pin = in->line;
    ai.vehicle_armed = in->vehicle_armed;
    ai.hold_ack = in->hold_ack;
    ai.parked = ai.parked_soft = in->parked;
    ai.remote_hold = in->remote_hold;
    joy_arb_step(&arb, &ai, &ao);
    *out = (rx_out_t){ .owns = ao.owns, .driving = ao.driving, .want_hold = ao.want_mode == JOY_WANT_HOLD,
                       .want_manual = ao.want_mode == JOY_WANT_MANUAL, .throttle = ao.throttle, .steering = ao.steering,
                       .start_self = ao.start_self, .hold_seq = ao.hold_seq };
}
