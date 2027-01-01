/* Camera node SPI frame codec, spec: chariot-device camera-node/SPI-FRAME.md (v1, DRAFT). Pure C, no platform code, no
   allocation; the same two files serve Linux (master) and the ESP32-C3 (slave). */
#ifndef CAM_FRAME_H
#define CAM_FRAME_H
#include <stddef.h>
#include <stdint.h>

#define CAM_FRAME_BYTES 512         /* every transfer, both directions */
#define CAM_MAGIC       0xC4
#define CAM_VERSION     0x01
#define CAM_TYPE_DOWN   0x01        /* Linux -> node */
#define CAM_TYPE_UP     0x81        /* node -> Linux */
#define CAM_IMU_MAX     6           /* samples in one UP frame */
#define CAM_AUDIO_MAX   192
#define CAM_AUDIO_HZ    16000       /* by the node's own clock */

enum { CAM_NODE_FL = 0, CAM_NODE_FR = 1, CAM_NODE_RL = 2, CAM_NODE_RR = 3, CAM_NODES = 4, CAM_NODE_NONE = 0xFF };

/* lamps: what the chair wants (DOWN), what is lit at this moment (UP). Bit 3 is free. */
enum { CAM_L_LEFT = 1u << 0, CAM_L_RIGHT = 1u << 1, CAM_L_STOP = 1u << 2, CAM_L_TAIL = 1u << 4, CAM_L_BACK = 1u << 5 };
/* UP flags */
enum { CAM_U_LINKED = 1u << 0, CAM_U_FAILSAFE = 1u << 1, CAM_U_RX_VALID = 1u << 2, CAM_U_TEMP_VALID = 1u << 3 };
/* UP faults */
enum { CAM_F_NO_ID = 1u << 0, CAM_F_IMU = 1u << 1, CAM_F_IMU_LOST = 1u << 2, CAM_F_MIC = 1u << 3, CAM_F_AUDIO_LOST = 1u << 4,
       CAM_F_HOT = 1u << 5, CAM_F_BROWNOUT = 1u << 6, CAM_F_WATCHDOG = 1u << 7, CAM_F_DOWN_BAD = 1u << 8 };
enum { CAM_IMU_NONE = 0, CAM_IMU_LSM6DS3 = 1, CAM_IMU_LSM6DS3TRC = 2 };

/* limits of the blink schedule; a frame outside them is refused. 400 ms keeps clear of 3 flashes a second. */
#define CAM_PERIOD_MIN_MS 400
#define CAM_PERIOD_MAX_MS 2000
#define CAM_ON_MIN_MS     100       /* and at least this long off */

typedef struct {
    uint8_t node, seq, ack;         /* ack: seq of the last UP frame accepted */
    uint8_t lamps;
    uint16_t period_ms, on_ms, phase_ms; /* blinkers are lit while phase < on; phase is the one at the chip select */
    uint8_t brightness;             /* stop lamp not affected; a node raises it to its floor */
} cam_down_t;

typedef struct {
    int16_t gyro[3], accel[3];      /* raw counts in the chip's axes: 2000 dps, 16 g */
} cam_imu_sample_t;

typedef struct {
    uint8_t node, seq, ack;         /* ack: seq of the last DOWN frame accepted */
    uint8_t flags, boot;            /* boot: random number drawn at every start */
    uint16_t faults;
    uint8_t lamps;                  /* lit now */
    uint32_t t_us;                  /* node clock when this frame was built */
    uint32_t rx_us;                 /* node clock at the falling chip select of DOWN frame rx_seq */
    uint8_t rx_seq;
    int16_t temp_cC;                /* 0.01 degC */
    uint8_t imu_n, imu_type;
    uint32_t imu_t_us;              /* node clock at the first sample */
    uint16_t imu_index;             /* running number of the first sample; a gap = samples lost */
    uint16_t imu_period_dus;        /* measured, 0.1 us */
    uint32_t audio_index;           /* running number of the first sample; a gap = samples lost */
    uint32_t audio_t_us;            /* node clock at the first sample */
    uint16_t audio_n, audio_left;   /* in this frame; still waiting in the node */
    cam_imu_sample_t imu[CAM_IMU_MAX];
    int16_t audio[CAM_AUDIO_MAX];
} cam_up_t;

typedef enum {
    CAM_OK = 0,
    CAM_E_SILENT,                   /* only 0x00 or only 0xFF: nobody there, or not ready */
    CAM_E_MAGIC, CAM_E_VERSION, CAM_E_CRC, CAM_E_TYPE,
    CAM_E_NODE,                     /* a good frame of, or for, another node */
    CAM_E_VALUE
} cam_err_t;

uint16_t cam_crc16(const uint8_t *data, size_t len);
void cam_encode_down(const cam_down_t *d, uint8_t out[CAM_FRAME_BYTES]);
void cam_encode_up(const cam_up_t *u, uint8_t out[CAM_FRAME_BYTES]);    /* never more than fits */
/* node: who the frame must be for (DOWN) or from (UP). *d / *u are written only if the result is CAM_OK. */
cam_err_t cam_decode_down(const uint8_t in[CAM_FRAME_BYTES], uint8_t node, cam_down_t *d);
cam_err_t cam_decode_up(const uint8_t in[CAM_FRAME_BYTES], uint8_t node, cam_up_t *u);

/* Sequence rule, both sides: fresh = 1 to 5 after the last one. Anything else only sets the count. */
typedef struct { uint8_t have, last; } cam_seq_t;
int cam_seq_accept(cam_seq_t *s, uint8_t seq);                          /* 1: fresh */

/* Linux: a node time in host time, from one moment known in both clocks. Right within +-35 min of that moment, and as
   good as the two clocks run alike; for more, fit offset and rate over many chip selects (SPI-FRAME.md). */
static inline uint64_t cam_to_host_us(uint64_t host_us, uint32_t node_us, uint32_t t_us)
{
    uint32_t d = t_us - node_us;
    return d < 0x80000000u ? host_us + d : host_us - (uint32_t)(0u - d);
}
#endif
