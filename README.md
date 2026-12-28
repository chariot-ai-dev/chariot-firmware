# chariot-firmware

L1 integration: R5F image, ArduRover parameter baselines, bench and HIL fixtures.

| | |
|---|---|
| Boundary | L1 embedded integration |
| Governing docs | [CH-DES-005-hardware-integration](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-005-hardware-integration.md), [ADR-002-independent-human-control](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-002-independent-human-control.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | percept/setup/*-ai64 scripts and overlays; wc-hardware joystick firmware; forks perotheia/zephyr@ai64 acd7993, perotheia/ardupilot@ai64 1072915 |
| Status | Skeleton. No code migrated yet; each move is its own PR with a [migration record](https://github.com/chariot-ai-dev/chariot-docs/blob/main/migration/README.md). |

## Layout

| Path | Purpose |
|---|---|
| `build/` | reproducible Zephyr + ArduRover build from the pinned perotheia ai64 forks |
| `board/` | device-tree overlays, keep-psc module, remoteproc setup |
| `params/` | the ArduRover parameter baselines per board and target (single owner) |
| `joystick/` | ESP32-C3 force-stick firmware build (spec lives in chariot-device) |
| `bench/` | board bench and HIL fixtures and tests; V3 physical cases held, not run |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.
