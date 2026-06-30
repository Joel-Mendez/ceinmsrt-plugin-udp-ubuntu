# Exo Plugin — CEINMS-RT

CEINMS-RT plugin for bilateral hip exoskeleton control. Reads hip angle and motor state from two Arduinos over USB serial, computes gait phase and muscle excitation patterns (MEP), and delivers torque commands back to the exo.

## Architecture

```
[Arduino R ttyACM0] ──┐
                       ├─► serialFeed() thread (100 Hz, SCHED_FIFO core 1)
[Arduino L ttyACM1] ──┘        │
                                ├─► GaitPhaseEstimate (R + L)
                                ├─► WalkingSpeedEstimate (R + L)
                                ├─► MEP_class (R + L)
                                └─► shared state (mutex-protected)
                                         │
CEINMS-RT main loop ◄────────────────────┘
     │
     └─► setDofTorque() → serial_write() → [Arduino R + L]
                        → UDP log packet  → laptop visualizer
                        → ROS2 /swag/sensor/hip_joints
                        → CSV log
```

**Serial protocol**
- TX (Jetson → Arduino): `0xBB` + float torque (4 B) + float counter (4 B) = 9 bytes
- RX (Arduino → Jetson): `0xAA` + `MuxPacket` (44 bytes)
- Baud: 115200
- Both ports opened non-blocking; `read_latest()` drains the RX buffer each tick and keeps only the newest packet.

## Dependencies

- CEINMS-RT core (`XMLIKIDInterpreter`, `XMLExecutionInterpreter`, `FileIO`)
- ROS2 Humble (`rclcpp`, `std_msgs`)
- POSIX threads (`pthread`), real-time scheduling (`SCHED_FIFO`)

## Build

Built as part of the CEINMS-RT CMake tree. From the repo root:

```sh
cmake -B build \
  -DUSE_GUI=OFF \
  -DCOMPILE_PLUGIN=ON \
  -DCOMPILE_EXO_PLUGIN=ON \
  -DOpenSim_DIR=~/opensim-core/cmake \
  -DCALIBRATION_REFLEX=ON \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build --target Exo_Plugin
```

The plugin is a shared library (`libExo_Plugin.so`) installed into `bin/Unix/`.

## Runtime Requirements

- Run as root or with `CAP_SYS_NICE` for SCHED_FIFO thread scheduling
- Arduinos on `/dev/ttyACM0` (right) and `/dev/ttyACM1` (left)
- `dat/` directory alongside the working directory containing `gaussXP.txt`, `regression.txt`, `baseline.txt` (MEP model data)
- For RT isolation: kernel cmdline `isolcpus=1,2 nohz_full=1,2 rcu_nocbs=1,2`

The `ceinms.service` systemd unit handles RT setup automatically (nvpmodel, jetson_clocks, USB IRQ pinning).

## Supporting Classes

| Class | Files | Purpose |
|---|---|---|
| `GaitPhaseEstimate` | `Gait_Phase.h/cpp` | Sliding-window theta_max/min, heel-strike/toe-off detection, gait phase (atan2 in phase plane) |
| `WalkingSpeedEstimate` | `Walking_Speed_Estimate.h/cpp` | Biomechanical speed estimate from stride length × frequency |
| `MEP_class` | `MEP_class.h/cpp` | Muscle Excitation Pattern model — quadratic regression over elevation/speed conditions, 15-muscle × 200-sample lookup table |

## Diagnostics

`serial_debug.cpp` is a standalone tool for characterizing serial link latency without running CEINMS-RT:

```sh
g++ -o serial_debug serial_debug.cpp
./serial_debug /dev/ttyACM0 /dev/ttyACM1 debug_out.csv
```

Outputs per-tick frame lag (dFrames = Jetson counter − Arduino echo) for both ports.
