# 履带扫雪机器人基础平台程序（底层单片机 + 上层 ROS 2）

本仓库为课题组履带扫雪机器人的**通用软硬件基础平台代码**，分为**底层单片机固件**与**上层 ROS 2 Humble 驱动及基础控制**两大部分。课题组同学拉取本仓库后，即可完成底盘上电联调、传感器接入、速度指令下发以及后续的建图、定位、导航与感知二次开发。

<p align="center">
  <img src="docs/images/robot_front_clean.jpg" width="46.2%" alt="履带扫雪机器人整车外观" />
  <img src="docs/images/snowfield_scene_rtk.jpg" width="49.8%" alt="室外自然积雪实车场景" />
</p>

---

## 仓库目录总览

```text
.
├── docs/                              # 硬件资料与实车图片
│   ├── images/                        # 实车外观与传感器布局照片
│   └── manuals/                       # 驱动器、IMU 与遥控器原厂手册
├── firmware/                          # 一、底层单片机程序（STM32F4 / Keil MDK），详见 firmware/README.md
│   ├── README.md                      # 底层源码详解、安全逻辑、按键切换与编译烧录说明
│   ├── CONFIGURATION_REQUIRED.md      # 编译与上电前必读配置
│   ├── USER/ ...                      # Keil 工程源码（编译目标：Diff_Car）
│   └── release/                       # 已验证的可直接烧录 .hex 固件
└── snow_robot_ws/                     # 二、上层 ROS 2 Humble 基础工作空间，详见 snow_robot_ws/README.md
    ├── README.md                      # 上层各功能包与核心源码文件逐一导读
    ├── config/udev/                   # 串口固定设备别名规则（99-snow-robot.rules）
    ├── docs/                          # 环境安装、硬件联调、雷达与 RTK 接入指南
    ├── scripts/                       # 依赖安装、udev 安装与一键编译脚本
    └── src/
        ├── snow_robot/
        │   ├── snow_robot_msgs/       # 自定义消息（底盘状态、电机反馈、GNSS 状态/航向）
        │   ├── snow_robot_description/# 机器人 URDF 模型与传感器外参
        │   ├── snow_robot_base/       # 底盘串口驱动（订阅 /cmd_vel，发布 /odom 等）
        │   ├── snow_robot_gnss/       # WTRTK-982（UM982）双天线 RTK 驱动
        │   ├── snow_robot_control/    # 可选基础控制（角速度内环、定角转向、直线航向保持）
        │   └── snow_robot_bringup/    # 组合启动文件与 RViz 配置
        └── third_party/
            ├── openzen_driver/        # LPMS-IG1 六轴 IMU 驱动
            ├── rslidar_msg/           # 速腾聚创 RS16 激光雷达消息包
            └── rslidar_sdk/           # 速腾聚创 RS16 激光雷达驱动
```

---

## 整车尺寸与核心参数

### 1. 底盘与驱动参数
| 参数项 | 数值 / 规格 |
| :--- | :--- |
| 底盘类型 | 双侧橡胶履带差速转向底盘 |
| 整车外形尺寸（长 × 宽） | 约 `1.60 m × 0.80 m`（URDF 车体包络 `1.615 × 0.85 × 0.35 m`） |
| 整备质量 | 约 `200 kg` |
| 履带中心距（轮距） | `0.700 m` |
| 主动轮直径 | `0.209 m` |
| 减速比 | `40 : 1` |
| 驱动电机与控制器 | KYDAS4860-2E 双路直流伺服驱动器（`48 V` 牵引电源，额定 `30 A` / 峰值 `60 A`，额定转速 `3000 rpm`） |
| 编码器等效周向分辨率 | `1.64 μm`（`20 Hz` 反馈） |
| 辅助控制供电 | `12 V` 稳压辅助轨（停机阈值 `10.0 V`，告警/恢复 `10.5 V / 11.0 V`） |
| 上位机计算平台 | x86 工控机（Ubuntu 22.04 + ROS 2 Humble） |

### 2. 传感器安装外参（相对 `base_link`，右手系前 `X` 左 `Y` 上 `Z`）
`base_link` 位于地面投影系 `base_footprint` 正上方 `0.040 m` 处，各传感器在 `snow_robot.urdf` 中的静态安装坐标如下（安装姿态角 `rpy` 均为 `0 0 0`）：

| 传感器 / 坐标系 | 型号 | 安装位置 `xyz (m)` | 备注 |
| :--- | :--- | :--- | :--- |
| 三维激光雷达 (`lidar_link`) | RoboSense RS16 | `(0.020, 0, 0.885)` | 16 线，千兆网口，`10 Hz` |
| 六轴 IMU (`imu_link`) | LPMS-IG1-RS232 | `(-0.255, 0, 0.332)` | USB 串口 `921600 bit/s`，`100 Hz` |
| RTK 主天线 (`gnss_main_mount`) | WTRTK-982（UM982） | `(-0.065, 0.4725, 0.350)` | 横向刚性基线 `0.945 m`，`20 Hz` |
| RTK 辅天线 (`gnss_aux_mount`) | WTRTK-982（UM982） | `(-0.065, -0.4725, 0.350)` | 距地面机械安装面高度 `0.390 m` |

---

## 第一部分：底层单片机程序（`firmware/`）

底层基于 **STM32F4 + FreeRTOS**，采用双侧履带差速转向模型，通过扩展帧 **CAN（500 kbit/s，驱动器地址 `1`）** 驱动 **KYDAS4860-2E** 双路直流伺服控制器，同时通过串口（`115200 bit/s`）与上层工控机通信。

### 1. 控制权限与安全保护逻辑
1. **默认航模遥控**：上电后底盘默认由直连的 **C7 航模遥控器** 掌控，确保安全。
2. **切换上位机接管**：按下 PS2 手柄 **START** 键请求 STM32 CAN 接管后，底盘方可响应上位机串口下发的速度指令。
3. **退出接管与急停**：再次按下 **START** 键或断开 PS2 手柄时，单片机发送一帧零速并停止 CAN 发送，控制权交回 C7 遥控器。
4. **超时与故障门控**：串口运动指令超过 **500 ms** 未刷新自动超时停车；急停、软件停机、欠压或 CAN 反馈超时（300 ms 看门狗）均会立即切断速度输出。

### 2. 编译与烧录
- **直接烧录**：若无需修改底层逻辑，可直接使用 `firmware/release/` 下已验证的 `.hex` 固件，通过 FlyMcu 等串口工具烧录。
- **源码编译**：使用 Keil MDK 打开 `firmware/USER/WHEELTEC.uvprojx`，选择目标 `Diff_Car` 编译（验证工具链：ARM Compiler 5.06 update 7）。编译前请先阅读 `firmware/CONFIGURATION_REQUIRED.md`；底层各 `.c/.h` 核心源码与二次开发修改入口详见 [`firmware/README.md`](firmware/README.md)。

---

## 第二部分：上层 ROS 2 程序（`snow_robot_ws/`）

运行环境：**Ubuntu 22.04 + ROS 2 Humble**（各 ROS 2 功能包与核心源码文件的逐一解释详见 [`snow_robot_ws/README.md`](snow_robot_ws/README.md)）。

### 1. 环境安装与编译
```bash
cd snow_robot_ws
bash scripts/install_dependencies.sh
sudo bash scripts/install_udev_rules.sh
bash scripts/build.sh
source install/setup.bash
```

### 2. 启动底盘与各传感器

- **最常用：一键启动底盘（允许下发速度）、IMU、激光雷达与 RTK**（不用的传感器设为 `false` 即可）：
```bash
ros2 launch snow_robot_bringup system.launch.py \
  base_enable_motion_commands:=true \
  start_imu:=true \
  start_lidar:=true \
  start_gnss:=true
```

- **仅启动底盘与 IMU（只读监测，不下发运动指令，适合初次接线排查）**：
```bash
ros2 launch snow_robot_bringup system.launch.py
```

- **按模块单独启动**：
```bash
# 仅底盘（包含 robot_state_publisher 与静态 TF）
ros2 launch snow_robot_bringup base.launch.py enable_motion_commands:=true

# 仅 IMU（LPMS-IG1）
ros2 launch snow_robot_bringup imu.launch.py

# 仅 16 线激光雷达（可选 start_rviz:=true 打开点云可视化）
ros2 launch snow_robot_bringup lidar.launch.py start_rviz:=true

# 仅双天线 RTK（WTRTK-982）
ros2 launch snow_robot_gnss gnss.launch.py
```

### 3. 启动后下发速度指令控制机器人
确认底层已切换至上位机接管模式，且启动底盘时开启了 `base_enable_motion_commands:=true`，直接向 `/cmd_vel` 发布 `geometry_msgs/msg/Twist` 即可控制机器人运动（注意需持续发布，间隔小于 500 ms 否则底层触发超时停车）：

```bash
# 示例：以 0.2 m/s 线速度前进（10 Hz 持续发送，按 Ctrl+C 停止）
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"

# 或使用键盘遥控节点（需安装 ros-humble-teleop-twist-keyboard）
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## 第三部分：传感器替换与外设扩展接口（换 IMU / 换雷达 / 加相机）

若课题组后续需要**更换不同型号的 IMU、激光雷达、RTK，或新增深度相机/双目相机**，只需按以下标准接口对接，无需改动底盘驱动与上层通用框架：

### 1. 标准 ROS 2 话题与坐标系（TF）约定

| 功能模块 | 标准话题名 | 消息类型 | 坐标系 (`frame_id`) | 当前硬件默认值 |
| :--- | :--- | :--- | :--- | :--- |
| **速度控制输入** | `/cmd_vel` | `geometry_msgs/Twist` | `base_footprint` | 最大限幅 `vx=1.5 m/s`, `wz=2.0 rad/s`（见 `base.yaml`） |
| **轮速里程计** | `/odom` | `nav_msgs/Odometry` | `odom` → `base_footprint` | `20 Hz`，默认不发 TF（`publish_tf: false`） |
| **电机与状态反馈** | `/base/motor_feedback`<br>`/base/control_state` | `snow_robot_msgs/MotorFeedback`<br>`snow_robot_msgs/BaseControlState` | `base_link` | 轮速、电机电流与接管状态 |
| **IMU 惯导** | `/imu/data` | `sensor_msgs/Imu` | `imu_link` | LPMS-IG1，`/dev/snow_robot_imu`，`921600 bit/s`，`100 Hz` |
| **激光雷达** | `/rslidar_points` | `sensor_msgs/PointCloud2` | `lidar_link` | 速腾聚创 RS16，千兆网口，`10 Hz` |
| **双天线 RTK** | `/gnss/fix`<br>`/gnss/heading` | `sensor_msgs/NavSatFix`<br>`snow_robot_msgs/GnssHeading` | `gnss_main_mount` | WTRTK-982，`/dev/snow_robot_gnss`，`20 Hz`（NTRIP 由接收机自行配置） |

### 2. 更换或新增传感器的标准操作步骤

- **① 更换 IMU**：
  1. 在 `system.launch.py` 中传 `start_imu:=false` 关闭原 `openzen_driver`；
  2. 启动新 IMU 驱动，将输出话题重映射至 `/imu/data`、`frame_id` 设为 `imu_link`；
  3. 在 `snow_robot_ws/src/snow_robot/snow_robot_description/urdf/snow_robot.urdf` 中更新 `imu_joint` 的安装外参（当前为 `xyz="-0.255 0 0.332"`）；
  4. 如走 USB 串口，在 `snow_robot_ws/config/udev/99-snow-robot.rules` 中更新 `snow_robot_imu` 的 `idVendor / idProduct / serial`。

- **② 更换激光雷达**：
  1. 在 `system.launch.py` 中传 `start_lidar:=false` 关闭原 `rslidar_sdk`；
  2. 启动新雷达驱动，将点云 `frame_id` 设为 `lidar_link`；
  3. 在 `snow_robot.urdf` 中更新 `lidar_joint` 外参（当前为 `xyz="0.02 0 0.885"`）；
  4. 若使用 RS16 仅调整网口 IP/端口，修改 `snow_robot_ws/src/snow_robot/snow_robot_bringup/config/rslidar_rs16.yaml` 即可。

- **③ 新增相机（如 RealSense / ZED / USB 相机）**：
  1. 在 `snow_robot.urdf` 中以 `base_link` 为父坐标系，新增 `camera_joint` 与 `camera_link`（填写实测安装位置 `xyz` 与姿态 `rpy`），`robot_state_publisher` 会自动广播静态 TF；
  2. 将相机驱动包放入 `snow_robot_ws/src/third_party/` 或单独启动，保证相机图像/点云话题的 `frame_id` 与 URDF 中定义一致即可。

- **④ 接入自己的 SLAM / Nav2 / 路径跟踪算法**：
  - 建图与定位节点：直接订阅 `/odom`、`/imu/data`、`/rslidar_points`（或相机话题），并发布 `odom -> base_footprint` 或 `map -> odom` 变换；
  - 规划与控制节点：直接向 `/cmd_vel` 发布速度指令即可驱动底盘（若希望经过 IMU 角速度闭环内环，则将指令发至 `/cmd_vel_target`）。

---

## 第四部分：可选基础控制模块（`snow_robot_control`）

除直接向 `/cmd_vel` 发送速度指令外，本仓库还提供一套**基础 IMU 闭环辅助控制包**（`snow_robot_control`），有需要时可在 `system.launch.py` 中通过参数开启：

- **角速度闭环内环**（`start_control:=true`）：启动 `yaw_rate_controller_node`，订阅 `/cmd_vel_target` 与 `/imu/data`，以 100 Hz 闭环修正偏航角速度后输出至 `/cmd_vel`。
- **定角转向模式**（额外加 `start_angle_controller:=true`）：启动 `turn_angle_controller_node`，用于原位定角度转向测试。
- **固定参数直线航向保持**（额外加 `start_heading_hold_controller:=true`）：启动 `heading_hold_controller_node`，订阅 `/cmd_vel_heading_target`，结合 IMU 航向锁定执行直线保持（注意：定角转向与直线航向保持二者不可同时开启）。

更多硬件接线、串口固定别名、雷达网络配置与 RTK 联调细节，请查阅 `snow_robot_ws/docs/` 下的对应文档。

---

## 硬件原厂手册（`docs/manuals/`）

| 硬件模块 | 手册文件 |
| :--- | :--- |
| 双路直流伺服驱动器（KYDAS4860-2E） | [`KYDAS4860-2E使用手册（V2.3）.pdf`](docs/manuals/KYDAS4860-2E使用手册（V2.3）.pdf) |
| 六轴惯性测量单元（LPMS-IG1） | [`LpmsIG1UserManual.pdf`](docs/manuals/LpmsIG1UserManual.pdf) |
| 航模遥控器（迷你 C7） | [`迷你C7说明书（中文）.pdf`](docs/manuals/迷你C7说明书（中文）.pdf) |
