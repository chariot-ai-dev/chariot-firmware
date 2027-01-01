# chariot-firmware

L1 integration: R5F image, ArduRover parameter baselines, bench and HIL fixtures.

| | |
|---|---|
| Boundary | L1 embedded integration |
| Governing docs | [CH-DES-005-hardware-integration](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-005-hardware-integration.md), [ADR-002-independent-human-control](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-002-independent-human-control.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | percept/setup/*-ai64 scripts and overlays; wc-hardware joystick firmware; forks perotheia/zephyr@ai64 acd7993, perotheia/ardupilot@ai64 1072915 |
| Status | The force-joystick firmware is migrated ([MIGRATION.md](MIGRATION.md)): host tests pass and it builds for the ESP32-C3; not run on hardware, with known defects listed there. `build/` reproduces the prototype's simulation image byte for byte. `board/` has two overlays. `params/` and `bench/` are still skeletons. |

## Layout

| Path | Purpose |
|---|---|
| `build/` | reproducible Zephyr + ArduRover build from the pinned perotheia ai64 forks |
| `board/` | device-tree overlays, keep-psc module, remoteproc setup |
| `params/` | the ArduRover parameter baselines per board and target (single owner) |
| `joystick/` | ESP32-C3 force-stick firmware and its host tests (frame spec: [chariot-device](https://github.com/chariot-ai-dev/chariot-device/blob/main/joystick/JOYSTICK-FRAME.md)) |
| `camera-node/` | IMU, microphone and lamps beside each camera (ESP32-C3): frame codec and lamp logic with host tests, no app yet (DRAFT frame spec: [chariot-device](https://github.com/chariot-ai-dev/chariot-device/blob/main/camera-node/SPI-FRAME.md)) |
| `bench/` | board bench and HIL fixtures and tests; V3 physical cases held, not run |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.

## Licence

Apache-2.0 ([LICENSE](LICENSE)), except `board/k3-j721e-ai64-ethfw-noserdes.dtso`, which derives from a Texas Instruments
file and keeps its licence, GPL-2.0-only OR MIT. `build/` fetches ArduPilot (GPL-3.0) and Zephyr (Apache-2.0); a built R5F
image contains ArduPilot and falls under GPL-3.0.
