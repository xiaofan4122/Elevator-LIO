# Elevator-LIO

[Chinese](README.md) | [English](README_en.md)

Authors: Yifan Zhang, Yudong Huang, Yuchong Zhang, Changze Li, Haoran Liu, Ming Yang, Tong Qin*

Elevator-LIO is a LiDAR-inertial odometry system for localization across floors. It accounts for the non-inertial motion of elevators and also provides robust odometry in everyday environments. Our research group uses it extensively, including in joint projects with Huawei, Zhuoyu Technology (ZYT), and SEER Robotics.

We primarily test Elevator-LIO with the Livox MID-360. We also support Ouster, Velodyne, and XT32 LiDARs, though we have yet to test them at scale.

To use Elevator-LIO for general-purpose odometry, disable elevator mode in the YAML configuration. Trigger-based updates and adaptive downsampling remain available.

[![Project Page](https://img.shields.io/badge/Project-Page-blue)](https://xiaofan4122.github.io/Elevator_LIO_Page/)
[![arXiv](https://img.shields.io/badge/arXiv-2605.24495-b31b1b)](https://arxiv.org/abs/2605.24495)
[![Dataset](https://img.shields.io/badge/HuggingFace-Dataset-ffcc00)](https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset)

Dataset download and usage notes are available in [DATASET.md](DATASET.md).

<p align="center">
  <a href="https://xiaofan4122.github.io/Elevator_LIO_Page/#replays">
    <img src="docs/images/elevator-scenes.gif" alt="Cross-floor mapping on six recorded routes. White traces show walking, orange traces show elevator rides, and heights are relative to each start. Open the full replays." width="100%">
  </a>
</p>

<details>
<summary>How Elevator-LIO tracks motion across floors</summary>

<p align="center">
  <img src="docs/images/background.jpg" alt="Elevator-LIO overview" width="100%">
</p>

</details>

> [!WARNING]
> Elevator-LIO allows the robot to move freely inside an elevator, but we recommend using a wide-FOV LiDAR such as Livox MID-360 with a tilted mounting angle to obtain geometric constraints from as many directions as possible. If your LiDAR is mounted horizontally and the robot barely moves vertically inside the elevator, set `elevator.strong_prior_enable` under `yaml/runtime` to `true`. This option strongly interprets vertical IMU acceleration as elevator acceleration, allowing the system to work under this mounting condition.

## Timeline

- **2026-05-23**: [arXiv preprint](https://arxiv.org/abs/2605.24495) released.
- **2026-05-26**: Public announcement on [Xiaohongshu / RedNote](http://xhslink.com/o/9MTzcbzjGaQ).
- **2026-06-06**: [@编程猫小渐](http://xhslink.com/o/5bhSpWqEbeO) reproduced the Elevator-LIO paper results.
- **2026-06-20**: [Elevator-LIO dataset](https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset) released, including 20 sequences and 79 elevator rides; two additional sequences from @编程猫小渐 are also included.
- **2026-06-22**: Published the [rosbag manager video](https://www.bilibili.com/video/BV1n3jt64Eoi/?share_source=copy_web&vd_source=392db04838f1edf7d12e58a3d68775d8); the tool is released together with Elevator-LIO.
- **2026-06-26**: ROS 1 source code released.
- **2026-07-29**: ROS 2 Humble support was officially released; the same source tree supports both ROS 1 Noetic and ROS 2 Humble.
- **2026-11-09**: Fixed known bugs, improved performance in LiDAR-degenerate scenarios, and added dataset parameter presets. See the [configuration guide](yaml/README.md#数据集预设与估计器参数).
- **2026-12-26**: Released the hardware designs, software and documentation for the [handheld data-collection platform](https://github.com/xiaofan4122/handheld).
- **Planned**: More dataset releases, including additional complete sequences with images.

## Supporting Works

Please also check out other works from our group. Elevator-LIO provides localization support for the following works:

- [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner): a spatial collision-aware local planner for route-guided long-range quadruped navigation, providing a low-level planning foundation for tasks such as autonomous exploration and vision-language navigation.
- [TravExplorer](https://github.com/wuyi2121/TravExplorer): a traversability-aware 3D planning system for cross-floor embodied exploration, supporting object navigation in both single-floor and cross-floor scenarios.

## Scenarios

| [▶ Mall2 · 0:48](https://xiaofan4122.github.io/Elevator_LIO_Page/?video=mall2#replays) | [▶ M3DGR Elevator01 · 1:20](https://xiaofan4122.github.io/Elevator_LIO_Page/?video=m3dgr#replays) |
|:---:|:---:|
| [![Mall2](docs/images/mall2-height.jpg)](https://xiaofan4122.github.io/Elevator_LIO_Page/?video=mall2#replays) | [![M3DGR Elevator01](docs/images/m3dgr-elevator01-v7.jpg)](https://xiaofan4122.github.io/Elevator_LIO_Page/?video=m3dgr#replays) |
| Synchronized camera, point cloud and trajectory | Floor separation, height drift and endpoint error with Elevator-LIO and CT-LIO |

![Elevator-LIO multi-floor and elevator scenarios](docs/images/Scenarios.png)

## Method Overview

Conventional LIO assumes an inertial navigation frame. Inside a moving elevator cabin, however, the IMU senses the elevator motion while the LiDAR mainly observes relative cabin geometry, which breaks the assumptions of most existing LIO systems. Elevator-LIO decouples robot motion relative to the elevator from elevator motion itself, and uses a mode-aware iterated error-state Kalman filter for continuous multi-floor localization. Standard LIO propagation is used in normal indoor environments, while non-inertial state propagation and constraints are enabled after entering an elevator.

![Elevator-LIO system overview](docs/images/system_overview.png)

The system processes IMU and LiDAR data in timestamp order, including static IMU initialization, adaptive downsampling, mode-dependent propagation, IESKF LiDAR update, optional elevator-exit update, and incremental ikd-tree mapping.

### Elevator Mode Management

Entry detection uses LiDAR range statistics to determine whether the robot has moved from an open area into a closed elevator cabin. Exit detection uses the estimated vertical elevator motion state and its covariance to determine whether the elevator has stopped. Both events can also be triggered manually through ROS topics.

<p align="center">
  <img src="docs/images/elevator_mode_manager.png" alt="Elevator mode entry and exit detection" width="70%">
</p>

### Elevator Exit Update

After the elevator stops, the system applies zero-velocity and zero-acceleration constraints, anchors the estimated vertical elevator displacement back into the robot state, and resets elevator-related states. This suppresses height drift accumulated during elevator motion.

<p align="center">
  <img src="docs/images/exit_update.png" alt="Event-triggered update when exiting the elevator" width="70%">
</p>

### Adaptive Downsampling

The system adjusts voxel size online so that the number of downsampled effective points remains near the target. This preserves enough geometric information inside the elevator cabin while controlling computation in open scenes.

<p align="center">
  <img src="docs/images/adaptive_downsampling.png" alt="Adaptive voxel downsampling" width="70%">
</p>

## Data Collection Platform

<p align="center">
  <a href="https://github.com/xiaofan4122/handheld">
    <img src="docs/images/handheld_platform.jpg" alt="Elevator-LIO handheld data collection platform" width="85%">
  </a>
</p>

The dataset was collected with a [portable handheld device](https://github.com/xiaofan4122/handheld) integrating a Livox MID-360, an industrial camera, and a Jetson Orin Nano.

## 🔥 Design Notes

Elevator-LIO is designed to work out of the box, with practical features, detailed comments, and a logging and debugging system.

Useful features include:

- **Standalone ROS 1 build, driver-compatible ROS 2 type**: ROS 1 generates the Livox messages locally,
  while ROS 2 consumes `livox_ros_driver2/msg/CustomMsg` so the subscription exactly matches the real
  MID-360 driver.
- **Initial gravity alignment**: regardless of LiDAR mounting direction, the world frame is initialized horizontally.
- **Spherical or box blind-zone filtering**: near-field points can be removed using either a spherical blind zone or a rectangular box.
- **Additional body-frame output**: configure `offset.lidar_R_body` and `offset.lidar_t_body` under
  `yaml/sensors`.
- **Simple relocation mode**: load a PCD map, start near the map origin, and run localization against it.
- **Covariance visualization**: can be enabled under `yaml/logging` for debugging.
- **High-frequency odometry output**: can be enabled under `yaml/runtime` to publish IMU-preintegrated poses for downstream applications.

Unlike mainstream LIO systems, Elevator-LIO does not rely on an explicit measurement package abstraction. It follows an "update when data arrives" design, which is more convenient for multi-sensor fusion. The tradeoff is that the state machine must poll at a high rate to detect incoming data.

## 🛠️ Installation and Usage

### Requirements

The same source tree and `package.xml` support:

- Ubuntu 20.04 + ROS 1 Noetic
- Ubuntu 22.04 + ROS 2 Humble

These combinations have been regression-tested on x86_64. The core source does not require x86-specific
instructions, but ARM64 has not yet been validated by a native build and runtime test. On ARM64, build
Livox-SDK2, `livox_ros_driver2`, and Elevator-LIO natively on the target instead of reusing x86_64 binaries.

OpenCV is currently only used for debugging windows such as covariance matrix and elevator-state curve visualization. These windows are disabled in the default configuration, but the source code and CMake still include and link OpenCV. You can remove these dependencies if needed.

The simulation node also requires the JSON header package:

```bash
sudo apt install -y nlohmann-json3-dev
```

### Build

For ROS 1, place the package under a catkin workspace `src` directory:

```bash
ROS1_WS=~/catkin_ws
cd "$ROS1_WS"
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

For ROS 2, Elevator-LIO uses `livox_ros_driver2/msg/CustomMsg`. The recommended setup builds Livox ROS
Driver 2 for Humble in a separate workspace before building Elevator-LIO:

```bash
# Build Livox ROS Driver 2 once
LIVOX_WS=~/ws_livox_ros_driver2
cd "$LIVOX_WS/src/livox_ros_driver2"
source /opt/ros/humble/setup.bash
./build.sh humble

# Build Elevator-LIO
LIO_ROS2_WS=~/ws_elevator_lio_ros2
cd "$LIO_ROS2_WS"
source /opt/ros/humble/setup.bash
source "$LIVOX_WS/install/setup.bash"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

The driver and Elevator-LIO may share one colcon workspace, but run `./build.sh humble` from the driver
directory so that its ROS 2 `package.xml` is selected first. A bare `colcon build` is not sufficient while
the driver checkout still contains the ROS 1 manifest.

### Run

Launch on ROS 1 with:

```bash
roslaunch lio start.launch
```

You can specify a YAML root configuration. The default is `root_config.yaml`:

```bash
roslaunch lio start.launch config_path:=path_to_yaml
```

Launch on ROS 2 with:

```bash
ros2 launch lio start_ros2.launch.py
ros2 launch lio start_ros2.launch.py config_path:=path_to_yaml
```

`config_path` values are resolved under the package's `yaml/` directory. The ROS 2 launch accepts
`use_rviz:=false` to run without RViz2. ROS 1 uses `rviz/LIO.rviz`, while ROS 2 uses
`rviz/LIO_ros2.rviz`; the elevator status panel is built for both versions.

### Elevator Mode

Elevator behavior is controlled by one global switch:

```yaml
elevator:
  enable: true
```

Automatic elevator entry is controlled by the door-closing detector:

```yaml
elevator:
  door_detector:
    enable: true
```

This detector is based on point-cloud range percentiles and may be triggered incorrectly in narrow scenes such as corridors. You can disable automatic detection and use manual topic triggers instead.

Enter elevator mode:

```bash
rostopic pub /LIO/set_elevator_flag std_msgs/Bool "data: true" -1
```

Exit elevator mode:

```bash
rostopic pub /LIO/set_elevator_flag std_msgs/Bool "data: false" -1
```

The ROS 2 equivalents are:

```bash
ros2 topic pub --once /LIO/set_elevator_flag std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /LIO/set_elevator_flag std_msgs/msg/Bool "{data: false}"
```

Automatic exit is controlled by:

```yaml
elevator:
  self_exit_detector: true # Exit automatically according to estimated elevator velocity and covariance.
```

The internal elevator state is published at LiDAR rate. `/LIO/in_elevator` keeps the boolean mode flag, and `/LIO/elevator_state` publishes the elevator mode, relative displacement, velocity, and acceleration for the RViz elevator status panel.

### Simulation Node

The early development version includes a `sim_node` for constructing elevator scenarios and generating LiDAR and IMU messages. The code and configuration are under `src/sim`.

The simulator keeps the original path behavior: its default configuration and generated CSV files live under
the source tree's `src/sim/` directory:

```bash
# ROS 1 (start roscore first)
rosrun lio sim_node

# ROS 2
ros2 run lio sim_node
```

### Configuration

Choose the sensor, runtime, and logging configurations in [yaml/root_config.yaml](yaml/root_config.yaml). The default setup uses a Livox LiDAR for mapping.

```yaml
sensor_config: "sensors/livox.yaml"
runtime_config: "runtime/mapping.yaml"
logging_config: "logging/default.yaml"
```

- **Reduce processing load.** Increase `point_filter_num` under `downsample` in the runtime configuration. With adaptive downsampling enabled, you can also lower `adaptive.target_points` (the target number of points per second) or increase `adaptive.min_voxel`.
- **Disable elevator mode.** Set `elevator.enable` to `false` in the runtime configuration. See [Elevator Mode](#elevator-mode) for automatic detection and manual triggers.
- **Relocalize using an existing map.** Set `runtime_config` to `runtime/relocation.yaml`. In the [relocalization configuration](yaml/runtime/relocation.yaml), set `relocation.pcd_load_name` to the map file name relative to `PCD/`.

See the [configuration guide](yaml/README.md) (in Chinese) for the full parameter reference.

## Directory Layout

After mapping, maps are saved under the `PCD` directory.

Log files are generated under the project's `temp` directory.

Core code lives under `src` and `include`.

The `temp` directory stores key data records from the current run.

```text
├── CMakeLists.txt
├── PCD                         # Mapping results, relocation maps, and temporary point clouds
│   └── Temp                    # Temporary point clouds generated at runtime
├── docs                        # Images and documentation assets used by README
│   └── images
├── include                     # C++ headers
│   ├── support                 # Common types, config loading, buffers, and node interfaces
│   ├── elevator                # Elevator detection, state machine, and ZUPT interfaces
│   ├── estimator               # ESEKF and IMU preintegration/propagation interfaces
│   ├── AdaptiveFilter          # Adaptive voxel downsampling
│   ├── ikd_tree                # Incremental ikd-tree map and nearest-neighbor query
│   ├── node                    # Internal LiDAR pipeline interfaces
│   └── rviz                    # Debug visualization interfaces
├── launch                      # ROS launch files
├── msg                         # Custom ROS messages
├── package.xml
├── README.md
├── README_en.md
├── rviz                        # RViz display configuration
├── scripts                     # Dataset download, bag conversion, and evaluation utilities
│   ├── bag_runner_ui.py
│   ├── convert_rosbag1_to_rosbag2.py
│   └── download_dataset.sh
├── src                         # C++ implementation
│   ├── main.cpp
│   ├── elevator
│   ├── estimator
│   ├── node
│   ├── rviz
│   ├── support
│   └── sim
└── yaml                        # Layered runtime configuration
    ├── root_config.yaml
    ├── sensors                 # LiDAR type, extrinsics, and subscribed topics
    ├── runtime                 # Mapping, relocation, estimator, and elevator parameters
    └── logging                 # Console logging, file logging, and debug visualization
```

## Citation

If you use this software or dataset, please cite the Elevator-LIO paper:

```bibtex
@article{zhang2026elevatorlio,
  title={Elevator-LIO: Robust LiDAR-Inertial Odometry for Multi-Floor Navigation under Elevator-Induced Non-Inertial Motion},
  author={Zhang, Yifan and Huang, Yudong and Zhang, Yuchong and Li, Changze and Liu, Haoran and Yang, Ming and Qin, Tong},
  journal={arXiv preprint arXiv:2605.24495},
  year={2026}
}
```

## License

Original Elevator-LIO code is released under the [GNU General Public License v2.0 or later](LICENSE).
Independent MIT components retain their file-level MIT SPDX identifiers. Incorporated third-party code,
including ikd-Tree, retains its upstream GPLv2 notice; provenance and local modifications are documented in
[THIRD_PARTY.md](include/ikd_tree/THIRD_PARTY.md).
