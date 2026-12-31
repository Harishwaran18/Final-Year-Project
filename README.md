# SIL Autonomous Emergency Braking

Software-in-the-loop Automatic Emergency Braking stack: LiDAR and camera tracks in, a 50 Hz TTC state machine, and SocketCAN brake frames on `vcan0`.

[![CI](https://github.com/Harishwaran18/Final-Year-Project/actions/workflows/ci.yml/badge.svg)](https://github.com/Harishwaran18/Final-Year-Project/actions/workflows/ci.yml)

Built by [Harishwaran B](https://github.com/Harishwaran18), an Electronics and Communication Engineering student looking for embedded and ADAS internships. The workspace is six ROS 2 Humble packages in C++17. A synthetic actor publisher and a CAN dry-run mode let the full pipeline run without CARLA or a physical bus.

## Architecture

```mermaid
flowchart LR
    subgraph inputs["Sensor boundary"]
        SCEN[carla_scenario_publisher<br/>synthetic actors]
        EXT[External CARLA / HIL publisher]
        BR[sil_carla_bridge<br/>synthesis or relay]
    end

    subgraph fusion["sil_sensor_fusion"]
        F[ground removal, clustering, EKF]
    end

    subgraph control["sil_aeb_controller"]
        C[TTC + 4-state FSM at 50 Hz]
    end

    subgraph gateway["sil_can_gateway"]
        G[frame codec + SocketCAN]
    end

    CAN[(vcan0)]

    SCEN -- "carla/actors" --> BR
    EXT -- "carla/actors" --> BR
    EXT -- "lidar/points, camera/detections" --> F
    BR -- "lidar/points" --> F
    BR -- "camera/detections" --> F
    BR -- "vehicle/ego_speed" --> C
    F -- "fusion/obstacles" --> C
    C -- "aeb/alert" --> G
    G -- "0x1A0 / 0x1A1" --> CAN
```

The CARLA bridge owns the sensor boundary, fusion owns the world model, the controller owns the braking decision, and the gateway owns the actuator frames.

**Synthesis mode** (the default) turns a `carla/actors` list into a ray-cast LiDAR sweep and pinhole camera detections. **Relay mode** (`use_carla:=true`) publishes ego speed from the actor list and expects an external publisher to supply `lidar/points` and `camera/detections`. This repository talks to CARLA through those ROS 2 topics.

### Sensor fusion

The fusion node crops the sweep to a region of interest, removes the ground plane with a deterministic RANSAC fit, clusters the remaining points, and feeds range/bearing observations into a per-track Extended Kalman Filter:

```
X = [x, y, vx, vy]^T
```

The process model is constant velocity. The measurement is polar, so the innovation is computed in range/bearing space and gated by a chi-square distance of 9.2103 (2 degrees of freedom at 99%) before the update. Camera detections are converted to range/bearing observations and associated with the same tracker. A published obstacle sets `multimodal` when the track has been seen by both LiDAR and camera.

`test_fusion_latency` fails if the mean fusion cycle on a synthetic sweep exceeds the 18 ms budget. That is a regression gate, not a published vehicle-level timing result.

### Braking FSM

The controller computes Time-To-Collision as `TTC = distance / closing_speed` and drives a four-state machine at 50 Hz:

```mermaid
stateDiagram-v2
    [*] --> NORMAL
    NORMAL --> FORWARD_COLLISION_WARNING: TTC <= 2.5 s
    NORMAL --> PARTIAL_BRAKING: TTC <= 1.6 s
    NORMAL --> FULL_EMERGENCY_BRAKE: TTC <= 0.8 s or range <= 4 m
    FORWARD_COLLISION_WARNING --> PARTIAL_BRAKING: TTC <= 1.6 s
    FORWARD_COLLISION_WARNING --> FULL_EMERGENCY_BRAKE: TTC <= 0.8 s or range <= 4 m
    PARTIAL_BRAKING --> FULL_EMERGENCY_BRAKE: TTC <= 0.8 s or range <= 4 m
    FULL_EMERGENCY_BRAKE --> PARTIAL_BRAKING: TTC clears threshold + 0.4 s
    PARTIAL_BRAKING --> FORWARD_COLLISION_WARNING: TTC clears threshold + 0.4 s
    FORWARD_COLLISION_WARNING --> NORMAL: TTC clears threshold + 0.4 s
    FULL_EMERGENCY_BRAKE --> NORMAL: no in-lane threat
    PARTIAL_BRAKING --> NORMAL: no in-lane threat
    FORWARD_COLLISION_WARNING --> NORMAL: no in-lane threat
```

Escalation is immediate and can jump more than one state. De-escalation waits for `release_ttc_margin` (0.4 s) and `min_state_duration` (0.4 s). With no threatening in-lane target, the FSM returns to `NORMAL` after the hold time. Default thresholds live in `src/sil_aeb_controller/config/aeb_controller.yaml`.

The FSM is a pure function of its input, with no ROS types, so it is unit tested directly. The `aeb/set_state` service can force a state (`1`–`3`) or release the override (`0`).

## Packages

| Package | Purpose | Key components |
| --- | --- | --- |
| `sil_interfaces` | Custom message and service definitions | `Obstacle`, `ObstacleArray`, `SafetyAlert`, `Detection2D`, `Detection2DArray`, `CarlaActor`, `CarlaActorArray`, `SetAebState` |
| `sil_carla_bridge` | Actor ingestion and sensor synthesis | `CarlaBridgeNode`, `LidarSynthesizer`, `FrameTransform`, `ScenarioPublisher` |
| `sil_sensor_fusion` | Ground removal, clustering, EKF tracking | `LidarClusterer`, `ClusterGeometry`, `EkfTracker`, `MultiTargetTracker`, `CameraProjection` |
| `sil_aeb_controller` | TTC computation and the braking FSM | `TtcCalculator`, `TargetSelector`, `AebFsm` |
| `sil_can_gateway` | Frame serialization and SocketCAN transport | `CanFrameCodec`, `SocketCanTransport`, `CanGatewayNode` |
| `sil_bringup` | Top-level launch files | `sil_aeb_stack.launch.py` |

Each package except `sil_interfaces` and `sil_bringup` separates a ROS-free numerical core from its ROS wrapper. The core is a static library that CI builds without a ROS installation.

## Tech stack

| Area | Used here |
| --- | --- |
| Language | C++17 |
| Middleware | ROS 2 Humble, `rclcpp`, custom `sil_interfaces` messages |
| Perception | PCL (LiDAR clustering), Eigen3 (EKF and geometry) |
| Vehicle I/O | Linux SocketCAN on `vcan0`, classic 8-byte frames |
| Simulation hooks | Synthetic CARLA actor stream; optional external sensor topics |
| Build and test | CMake, colcon, GoogleTest, GitHub Actions |

## Build and run

Ubuntu 22.04 (Jammy) is the target platform for ROS 2 Humble.

```bash
# 1. Install dependencies. Add --core for the ROS-free build only.
./scripts/install_dependencies.sh

# 2. Build and run the ROS-free core tests.
./scripts/run_tests.sh

# 3. Build the ROS 2 workspace and run the full test suite.
source /opt/ros/humble/setup.bash
./scripts/run_tests.sh --ros

# 4. Create the virtual CAN interface when you want live frames.
./scripts/setup_vcan.sh
```

The core build needs CMake, Eigen3, PCL, and GoogleTest. The ROS build adds ROS 2 Humble, `pcl_conversions`, and the ament tooling.

Equivalent colcon commands:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

Manual `vcan0` setup, if you prefer not to use the script:

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

### Running the stack

The self-contained demo publishes a synthetic actor stream. The CAN gateway stays in dry-run unless you ask it to transmit.

```bash
source install/setup.bash
ros2 launch sil_bringup sil_aeb_stack.launch.py publish_scenario:=true
```

Watch the braking decision:

```bash
ros2 topic echo /aeb/alert
```

Available synthetic scenarios are `lead_vehicle_braking` (the default), `lead_vehicle_constant`, `static_obstacle`, and `pedestrian_crossing`:

```bash
ros2 launch sil_bringup sil_aeb_stack.launch.py \
  publish_scenario:=true scenario:=pedestrian_crossing
```

Relay mode, with an external publisher providing the actor list and sensor topics:

```bash
ros2 launch sil_bringup sil_aeb_stack.launch.py use_carla:=true
```

Live CAN instead of dry-run, after `vcan0` is up:

```bash
ros2 launch sil_bringup sil_aeb_stack.launch.py \
  publish_scenario:=true dry_run:=false
# in another shell
candump vcan0
```

### Services

`aeb/set_state` (`sil_interfaces/srv/SetAebState`) forces or releases the FSM:

```bash
ros2 service call /aeb/set_state sil_interfaces/srv/SetAebState \
  "{state: 3, latch: true}"    # force FULL_EMERGENCY_BRAKE
ros2 service call /aeb/set_state sil_interfaces/srv/SetAebState \
  "{state: 0, latch: false}"   # release the override
```

## CAN protocol

Two classic 8-byte frames carry the brake interface. Both use CRC-8/SAE-J1850 (polynomial `0x1D`, init `0xFF`, final XOR `0xFF`) over bytes 0..6.

### `0x1A0` brake command

| Byte | Signal | Encoding |
| --- | --- | --- |
| 0..1 | Requested deceleration | `uint16` little endian, 0.001 m/s² per count |
| 2 | Brake pressure | `uint8`, 0.4% per count, saturating at 250 |
| 3 | Status | bits [1:0] FSM state, bit 2 `state_changed`, bit 3 override, bit 4 valid |
| 4..5 | Target track id | `uint16` little endian |
| 6 | Rolling counter | high nibble |
| 7 | CRC-8/SAE-J1850 | over bytes 0..6 |

### `0x1A1` target speed

| Byte | Signal | Encoding |
| --- | --- | --- |
| 0..1 | Target speed | `int16` little endian, 0.001 m/s per count |
| 2..3 | Ego speed | `int16` little endian, same scaling |
| 4 | Deceleration request | `uint8`, 0.01 m/s² per count |
| 5 | Brake pressure | `uint8`, same scaling as above |
| 6 | Rolling counter | high nibble |
| 7 | CRC-8/SAE-J1850 | over bytes 0..6 |

Decode checks the identifier, the DLC, and the CRC. A command that fails validation is dropped. The gateway also drops a stale `aeb/alert` and falls back to a zero-deceleration `NORMAL` command.

## Testing

Every package has GoogleTest coverage, split between pure-math suites and node-level suites. The ROS-free core build currently runs 245 GoogleTest cases.

| Suite | What it covers |
| --- | --- |
| `test_ekf_tracker` | Predict/update matrices, covariance growth, gating, angle wrapping |
| `test_multi_target_tracker` | Track lifecycle: tentative, confirmed, coast, deletion |
| `test_cluster_geometry` | Ground plane fitting, bounding boxes, centroid geometry |
| `test_lidar_clusterer` | Euclidean clustering, ROI and height filters |
| `test_camera_projection` | Pinhole projection, bearing/range conversion |
| `test_fusion_latency` | The 18 ms cycle budget |
| `test_ttc_calculator` | TTC, time-to-impact with braking, no-collision cases |
| `test_target_selector` | Threat ranking, lane and range gates |
| `test_aeb_fsm` | State transitions, hysteresis, override, reset |
| `test_aeb_scenario` | Closed-loop scenario replays through the FSM |
| `test_can_frame_codec` | Bit packing, round trips, CRC, saturation |
| `test_crc8` | CRC-8/SAE-J1850 known-answer vectors |
| `test_scaling` | Fixed-point scaling and saturation limits |
| `test_frame_transform` | CARLA left-handed to REP-103 conversion |
| `test_lidar_synthesizer` | Ray casting, ring/azimuth layout, noise |
| `test_sensor_fusion_node` | Node construction, parameters, sweep to track |
| `test_aeb_controller_node` | Timer rate, escalation, stale-track release, service |
| `test_can_gateway_node` | Encoding, dry-run, stale-alert fallback |
| `test_carla_bridge_node` | Synthesis vs relay mode, published messages |
| `test_socketcan_transport` | Failure paths without a CAN interface |

```bash
# ROS-free core suites.
ctest --test-dir core/build --output-on-failure

# Full ROS 2 suite.
colcon test --event-handlers console_direct+
colcon test-result --all --verbose
```

This repository does not include measured stopping-distance, false-positive, or on-vehicle timing results. The numbers above are configuration values and test budgets.

## CI

`.github/workflows/ci.yml` runs three jobs on pull requests into `main`:

- **core-tests** builds the ROS-free core on `ubuntu-22.04` and runs every GoogleTest suite.
- **ros-humble** builds the workspace inside `ros:humble-ros-base` with `colcon build` and runs `colcon test`.
- **lint** runs `ament_cpplint` over `src`, using the ROS 2 style configuration.

## Repository layout

```
.
├── core/                       # ROS-free build of the algorithm cores
│   ├── CMakeLists.txt
│   ├── COLCON_IGNORE
│   └── cmake/core_tests.cmake
├── .github/workflows/ci.yml
├── LICENSE
├── scripts/
│   ├── install_dependencies.sh
│   ├── setup_vcan.sh
│   └── run_tests.sh
└── src/
    ├── sil_interfaces/
    ├── sil_carla_bridge/
    ├── sil_sensor_fusion/
    ├── sil_aeb_controller/
    ├── sil_can_gateway/
    └── sil_bringup/
```

Each package follows the same layout: `include/<pkg>/` for headers, `src/` for implementations, `test/` for GoogleTest suites, and `config/` plus `launch/` for runtime configuration.

## Design notes

**Core libraries are ROS-free.** The EKF, the FSM, and the CAN codec include no ROS headers, so the CI core job needs no ROS installation.

**Failures degrade instead of holding the brakes.** The CAN gateway logs an error and continues without transmitting when the interface cannot be opened. The controller and the gateway drop stale input rather than latching the last command.

**Escalation is immediate, release is damped.** AEB reacts on the cycle the threat appears. De-escalation waits for both a TTC margin and a minimum state duration so the state does not chatter on a threshold.

## Contact

- GitHub: [Harishwaran18](https://github.com/Harishwaran18)
- X: [@Harishwaran1826](https://x.com/Harishwaran1826)
- Portfolio: [https://harishwaran18.github.io/Portfolio/](https://harishwaran18.github.io/Portfolio/)

## License

Apache-2.0. See [LICENSE](LICENSE). Source files carry `SPDX-License-Identifier: Apache-2.0`.
