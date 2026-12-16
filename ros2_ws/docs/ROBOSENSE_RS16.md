# 速腾聚创 16 线雷达接入记录

## 已确认硬件与网络

2026-09-21 在工控机雷达网口 `eno1` 上完成实测：

- 雷达正常旋转；
- 雷达地址：`192.168.1.201`；
- 工控机地址：`192.168.1.102/24`；
- 雷达 MAC：`00:1c:23:1a:37:64`；
- 测距数据：UDP `6700`，1248 B，约 833 包/s；
- 设备信息：UDP `7789`，1248 B，约 10 包/s；
- 40 包抓包检查中内核丢包数为 0；
- 主数据协议头 `55aa050a5aa550a0`，设备信息协议头 `a5ff005a11115555`。

这台雷达使用的端口不是官方示例默认值 `6699/7788`，程序必须使用实测
端口 `6700/7789`。雷达已经单播到本机地址，无需修改雷达网络设置。

## 软件版本与目录

官方第三方代码独立放在：

- `src/third_party/rslidar_sdk`；
- `src/third_party/rslidar_msg`。

固定版本和提交号见 `src/third_party/ROBOSENSE_VERSIONS.md`。机器人自己的
参数位于 `snow_robot_bringup/config/rslidar_rs16.yaml`，不直接修改第三方
默认配置。

关键接口：

- 点云话题：`/rslidar_points`；
- 消息类型：`sensor_msgs/msg/PointCloud2`；
- 点云坐标系：`lidar_link`；
- 时间戳：工控机系统时间（`use_lidar_clock: false`）。

使用系统时间可以让点云与当前 IMU、底盘里程计处于同一时钟域。以后若给雷达
配置了可靠的 GNSS/PTP 时间同步，再单独评估是否启用雷达时钟。

## 单独启动和检查

雷达测试不需要启动底盘、IMU、控制器或定位节点：

```bash
cd ~/snow_robot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch snow_robot_bringup lidar.launch.py

# 驱动并打开预配置的 RViz 点云窗口
ros2 launch snow_robot_bringup lidar.launch.py start_rviz:=true
```

另开终端检查：

```bash
source /opt/ros/humble/setup.bash
source ~/snow_robot_ws/install/setup.bash
ros2 topic info /rslidar_points -v
ros2 topic hz /rslidar_points
ros2 topic echo /rslidar_points --once --field header
```

统一启动入口默认不启动雷达。需要时显式加入：

```bash
ros2 launch snow_robot_bringup system.launch.py start_lidar:=true

# 统一入口同时打开 RViz
ros2 launch snow_robot_bringup system.launch.py start_lidar:=true start_lidar_rviz:=true
```

## 2026-09-21 静态验证结果

统一入口仅启用雷达，底盘、IMU、控制和定位节点均关闭。100 帧正式采样结果：

- 点云发布者：1；
- 帧名：`lidar_link`；
- 平均发布频率：10.0004 Hz；
- 最大帧间隔：0.10125 s；
- 时间戳严格单调；
- 平均点数：31,999.04 点/帧；
- 首帧有限点比例：93.184%；
- 点字段：`x`、`y`、`z`、`intensity`；
- 节点日志无 WARN、ERROR 或异常退出；
- 工控机本地 RViz 能稳定显示 `/rslidar_points`，现场确认点云与地面显示正常。

结构化结果：

`data/validation/lidar/2026-09-21/rs16_static_01.json`

SHA-256：

`2949b926c090e47b1eaa82d9df0b2fc3ea03bf3635cc905f3f2aed33049cd071`

## 外参与后续验证

`base_link -> lidar_link` 正式采用已确认的安装外参：

- 位置：`xyz="0.02 0 0.885"` m；
- 姿态：`rpy="0 0 0"` rad。

2026-09-21 已在 RViz 中完成首次点云显示检查，现场确认点云稳定、地面显示正常。静态联合录包已完成，下一阶段录制低速直行 rosbag，用于动态定位算法接入和时间同步检查。


## 2026-09-21 多传感器静态联合验证

在底盘只接收、禁止运动指令的条件下，同时启动底盘、IMU、RS16、自适应里程计和 EKF，录制 `rs16_multisensor_static_20260921_01`：

- 有效时长：19.715 s，共 6,510 条消息；
- `/imu/data`：100.024 Hz，共 1,973 帧；
- `/rslidar_points`：9.9999 Hz，共 197 帧，平均 31,999.84 点/帧；
- `/odom/raw`：19.9997 Hz，共 394 帧；
- 395 次安全状态均为 `false`，电机电流原始值始终为 0；
- 滑移因子始终为 0，滑移状态未触发，速度缩放始终为 1；
- 原始及自适应里程计静态位移为 0，EKF 位移变化约 0.025 mm；
- IMU 航向变化约 -0.00127°；
- `/tf_static` 中 `base_link -> lidar_link` 与正式外参完全一致；
- 所有自动检查通过。

点云消息的接收时刻比消息头时间平均晚约 0.102 s，与 10 Hz 机械扫描周期及 `ts_first_point: true` 一致。动态算法接入时应按一帧扫描跨度处理时间，不把该值误判为网络延迟。

原始 bag 保存在工控机 `data/bags/rs16_multisensor_static_20260921_01/`；结构化报告保存在 `data/validation/multisensor/2026-09-21/rs16_multisensor_static_01.json`。可使用 `scripts/analyze_multisensor_bag.py` 对后续室内和雪地 bag 生成相同口径的报告。

不要复用镭神 C16 的驱动、启动文件、话题名或端口配置。
