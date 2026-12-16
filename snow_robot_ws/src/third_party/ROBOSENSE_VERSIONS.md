# RoboSense third-party versions

The RoboSense source is vendored without nested Git metadata so this ROS 2
workspace remains a single clean source tree. The imported version is recorded below. One ROS 2 shutdown compatibility patch is
listed explicitly after the upstream revisions.

- `rslidar_sdk`: official tag `v1.5.20`
  - repository: https://github.com/RoboSense-LiDAR/rslidar_sdk
  - commit: `8b4b4b7ff910799260347821084c59e1c73d50d5`
- bundled `rs_driver` submodule:
  - repository: https://github.com/RoboSense-LiDAR/rs_driver
  - commit: `897b14d3bdb6186a75df27ba51b65b5bd5557723`
- `rslidar_msg`:
  - repository: https://github.com/RoboSense-LiDAR/rslidar_msg
  - commit: `fe8a95cb242bd294cc3d5e3422f2093fb49a56ee`

Imported on 2026-09-21. Both projects retain their upstream BSD license files.
Robot-specific network, topic and frame settings are kept in
`snow_robot_bringup/config/rslidar_rs16.yaml`.

## Local compatibility patch

- File: `rslidar_sdk/src/source/source_driver.hpp`.
- Reason: upstream `NodeManager` stops each source in its destructor and the
  subsequent `SourceDriver` destructor calls `stop()` again. On ROS 2 Humble,
  normal `Ctrl+C` therefore attempted to join an already joined thread and
  terminated the driver with `std::system_error: Invalid argument` (exit `-6`).
- Change: make `SourceDriver::stop()` idempotent and join only joinable point
  cloud and optional IMU processing threads.
- Scope: shutdown only; packet decoding, point coordinates, timestamps, topics
  and runtime parameters are unchanged.
