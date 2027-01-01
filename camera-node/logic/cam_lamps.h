/* What a camera node lights, and what it does without a link. Spec: chariot-device camera-node/SPI-FRAME.md.
   Pure: the caller passes the node's microsecond counter (low 32 bits, may wrap) and drives the MOSFETs. */
#ifndef CAM_LAMPS_H
#define CAM_LAMPS_H
#include "cam_frame.h"

#define CAM_LINK_LOST_US    300000u
#define CAM_BRIGHTNESS_MIN  26      /* about 10 %: a lamp that is asked for is never dark */
#define CAM_TAIL_DIV        5       /* the tail light is the stop lamp at a fifth */

enum { CAM_LINK_BOOT = 0, CAM_LINK_OK, CAM_LINK_LOST };  /* BOOT: no fresh frame yet since the start */

typedef struct {
    uint8_t node, link;
    cam_seq_t seq;
    cam_down_t want;                /* of the last fresh frame */
    uint32_t last_us;               /* chip select of the last fresh frame */
    uint32_t on_start_us;           /* a moment at which the blinkers went on */
} cam_lamps_t;

typedef struct {
    uint8_t blink, red, back;       /* PWM 0..255 */
    uint8_t lamps;                  /* the same as CAM_L_ bits, for the UP frame */
} cam_out_t;

uint8_t cam_node_lamps(uint8_t node);                    /* CAM_L_ bits this node has; 0 for an unknown one */
void cam_lamps_init(cam_lamps_t *s, uint8_t node);       /* everything off */
/* A decoded good DOWN frame for this node, with the node clock at its chip select. 1: fresh and taken. */
int cam_lamps_rx(cam_lamps_t *s, const cam_down_t *d, uint32_t rx_us);
/* Call at least every 5 ms, and at once after a taken frame. */
void cam_lamps_tick(cam_lamps_t *s, uint32_t now_us, cam_out_t *out);
#endif
