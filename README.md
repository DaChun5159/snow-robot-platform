# 履带扫雪机器人基础平台程序（底层固件 + 上层 ROS 2）

本仓库为课题组履带扫雪机器人的**通用软硬件基础平台代码**，涵盖 STM32F4 底层控制固件与 Ubuntu 22.04 / ROS 2 Humble 上层传感驱动及基础运动控制，便于课题组同学在此基础上快速开展建图、定位、路径规划与运动控制等二次开发。

> **说明**：本仓库仅包含机器人底盘驱动、传感器接口与基础运动控制闭环，不包含特定论文的自适应定位、滑移风险预测及前瞻控制算法；亦不包含任何 NTRIP/CORS 账号密码。

---

## 一、目录结构

```text
.
├── firmware/                          # STM32F4 底层单片机固件（Keil MDK 工程）
│   ├── README.md                      # 固件安全逻辑、按键切换与编译说明
│   ├── CONFIGURATION_REQUIRED.md      # 编译与上电前必读配置说明
│   ├── USER/ ...                      # Keil 工程源码（目标：Diff_Car）
│   └── release/                       # 已验证的可直接烧录 .hex 固件
└── ros2_ws/                           # 上层 ROS 2 Humble 基础工作空间
    ├── config/udev/                   # 串口设备固定别名规则（99-snow-robot.rules）
    ├── docs/                          # 安装、硬件联调、激光雷达与 RTK 接入文档
    ├── scripts/                       # 依赖安装、udev 安装与一键编译脚本
    └── src/
        ├── snow_robot/
        │   ├── snow_robot_msgs/       # 基础自定义消息（底盘状态、电机反馈、GNSS 状态/航向）
        │   ├── snow_robot_description/# 机器人 URDF 模型与几何参数
        │   ├── snow_robot_base/       # 底盘串口驱动（/cmd_vel -> CAN、/odom 与电机反馈）
        │   ├── snow_robot_gnss/       # WTRTK-982（UM982）双天线 RTK 驱动与参考位姿发布
        │   ├── snow_robot_control/    # 基础运动控制（IMU 角速度内环、定角转向、直线航向保持）
        │   └── snow_robot_bringup/    # 系统组合启动文件与激光雷达 RViz 配置
        └── third_party/
            ├── openzen_driver/        # LPMS-IG1 六轴 IMU 驱动
            ├── rslidar_msg/           # RoboSense RS16 激光雷达消息包
            └── rslidar_sdk/           # RoboSense RS16 激光雷达驱动
```

---

## 二、硬件平台与安全接管说明

- **底盘与驱动**：双侧履带差速底盘 + KYDAS4860-2E 双路直流伺服驱动器（扩展帧 CAN，500 kbit/s，驱动器地址 `1`）。
- **传感器配置**：
  - 六轴 IMU：`LPMS-IG1-RS232`（921600 bit/s，100 Hz）
  - 双天线 RTK：`WTRTK-982`（UM982 核心板，USB 串口解析；**NTRIP/CORS 差分服务由接收机端自行配置，上位机驱动不读取或保存任何账号密码**）
  - 三维激光雷达：`RoboSense RS16`（16 线，千兆以太网）
- **安全控制权限**（详见 `firmware/README.md`）：
  1. 上电默认由直连的 **C7 航模遥控器** 掌控底盘。
  2. 通过 PS2 手柄按键请求 STM32 CAN 接管后，方可响应上位机串口 `/cmd_vel` 指令。
  3. 串口运动指令超过 **500 ms** 未刷新将自动超时停车；急停、软件停机、欠压或 CAN 反馈超时均会立即切断速度输出。

---

## 三、上层 ROS 2 快速上手（Ubuntu 22.04 + ROS 2 Humble）

### 1. 安装依赖与串口 udev 规则
```bash
cd ros2_ws
bash scripts/install_dependencies.sh
sudo bash scripts/install_udev_rules.sh
```

### 2. 编译工作空间
```bash
cd ros2_ws
bash scripts/build.sh
source install/setup.bash
```

### 3. 启动系统

- **仅启动底盘（只读监测，不下发运动指令）与 IMU**：
```bash
ros2 launch snow_robot_bringup system.launch.py
```

- **允许上位机下发 `/cmd_vel` 运动指令，并按需开启激光雷达 / RTK / 基础控制**：
```bash
ros2 launch snow_robot_bringup system.launch.py \
  base_enable_motion_commands:=true \
  start_lidar:=true \
  start_gnss:=true \
  start_control:=true
```

- **开启定角转向或固定参数直线航向保持**（二者不可同时开启）：
```bash
# 定角转向模式
ros2 launch snow_robot_bringup system.launch.py \
  base_enable_motion_commands:=true \
  start_control:=true \
  start_angle_controller:=true

# 直线航向保持模式
ros2 launch snow_robot_bringup system.launch.py \
  base_enable_motion_commands:=true \
  start_control:=true \
  start_heading_hold_controller:=true
```

---

## 四、核心 ROS 2 话题接口

| 话题 | 类型 | 说明 |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/Twist` | 下发至底盘驱动的速度指令 |
| `/cmd_vel_target` | `geometry_msgs/Twist` | 输入至 IMU 角速度闭环内环的目标速度 |
| `/cmd_vel_heading_target` | `geometry_msgs/Twist` | 输入至直线航向保持节点的目标速度 |
| `/odom` | `nav_msgs/Odometry` | 底盘轮速里程计 |
| `/imu/data` | `sensor_msgs/Imu` | LPMS-IG1 原始惯导数据 |
| `/rslidar_points` | `sensor_msgs/PointCloud2` | RS16 激光雷达点云 |
| `/gnss/fix` | `sensor_msgs/NavSatFix` | 双天线 RTK 定位输出 |
| `/gnss/heading` | `snow_robot_msgs/GnssHeading` | 双天线 RTK 定向航向输出 |

更多硬件接线、雷达网络配置与 RTK 联调细节请查阅 `ros2_ws/docs/` 下对应文档。
