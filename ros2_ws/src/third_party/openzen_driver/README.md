# openzen_driver

ROS 2 Humble driver for the LP-Research OpenZen IMU used by the tracked snow robot.
The package vendors the OpenZen core source archived with the original ROS 1 project,
so building does not require access to GitHub or Bitbucket.

## Topics

- `data` (`sensor_msgs/msg/Imu`)
- `mag` (`sensor_msgs/msg/MagneticField`)
- `nav` (`sensor_msgs/msg/NavSatFix`, only when the sensor has a GNSS component)
- `is_autocalibration_active` (`std_msgs/msg/Bool`, transient local)

With the standard launch namespace these become `/openzen/data`, `/openzen/mag`, etc.

## Services

- `enable_gyro_autocalibration` (`std_srvs/srv/SetBool`)
- `calibrate_gyroscope` (`std_srvs/srv/Trigger`)
- `reset_heading` (`std_srvs/srv/Trigger`)

## Test without hardware

```bash
ros2 run openzen_driver openzen_node --ros-args \
  -p sensor_interface:=TestSensor -p sensor_name:=Sensor1
```

## Real sensor

The LPMS-IG1-RS232 is configured at 921600 bit/s. Use the OpenZen device identifier
`devicefile:/dev/snow_robot_imu` with `sensor_interface:=LinuxDevice`; a bare
`/dev/...` path is not a valid OpenZen sensor name. The short udev alias also avoids
OpenZen's fixed-length device-identifier limit. The `a` user must belong to the
`dialout` group.
