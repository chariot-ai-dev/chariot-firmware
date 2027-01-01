# Camera node (ESP32-C3)

A small controller beside each of the chair's four cameras: IMU, microphone, lamps. The camera itself is a separate Ethernet camera and is not
connected to it. The node is a slave on SPI7 of the BeagleBone AI-64, which Linux owns. Frame, pins and rules:
[SPI-FRAME.md](https://github.com/chariot-ai-dev/chariot-device/blob/main/camera-node/SPI-FRAME.md), **v1, DRAFT, parked**.

**There is no ESP-IDF app yet, nothing is wired, and nothing has run on a chip.** Here is only the logic that both ends need.

| Path | What |
|---|---|
| `logic/cam_frame.c` | both frames (512 bytes): encode, decode, CRC, sequence rule. For Linux and the node |
| `logic/cam_lamps.c` | the node: which lamps are lit, blinking in step, loss of the link. Time is passed in |
| `test/` | host tests with ASan and UBSan: `make -C test test`. `golden.h` was made with Python, not with this C code |

Plain C11, no allocation, no platform code. The node:

1. decodes each transfer with `cam_decode_down`; a good frame goes to `cam_lamps_rx` with the time of its chip select;
2. calls `cam_lamps_tick` every 5 ms or faster and sets the PWM from `cam_out_t`;
3. starts with all MOSFETs off, and has a watchdog: these files cannot help if nobody calls them.
