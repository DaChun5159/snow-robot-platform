# OpenZen source provenance

- ROS 1 wrapper archive: `openzenros` 1.3.2
- OpenZen core commit recorded in the archive: `0d1667670081b450ca4b70b1a3249a6c15e46b9d`
- Source license: see `openzen/LICENSE`

Local changes:

- Added a ROS 2 Humble `rclcpp` wrapper and launch/config files.
- Disabled unused Bluetooth, BLE, CAN, network, C#, Python, examples and upstream tests.
- Added guards for ROS 2 Humble's existing spdlog CMake targets.
- Replaced removed `fmt::underlying` calls with explicit enum casts.
- Removed upstream documentation, examples, generated bindings and disabled dependency source trees from the vendored copy.

The package builds entirely offline. Do not replace it with an unpinned network clone during routine setup.
