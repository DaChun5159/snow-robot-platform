# 上层 ROS 2 基础平台代码导读（`snow_robot_ws`）

本目录为运行在工控机（Ubuntu 22.04 + ROS 2 Humble）上的上层软件工作空间，负责底盘串口通信、传感器驱动（IMU / 16 线激光雷达 / 双天线 RTK）、机器人 URDF/TF 维护以及可选的基础闭环控制。

---

## 一、系统数据流总览

```text
                ┌──────────────────────┐
  /cmd_vel ───▶ │   snow_robot_base    │ ──(USB串口 115200)──▶ STM32F4 底层
                │  (base_driver_node)  │ ◀──(32字节遥测帧)────
                └──────────┬───────────┘
                           ├──▶ /odom (轮速里程计, 20 Hz)
                           ├──▶ /base/motor_feedback (电机电流/反馈)
                           └──▶ /base/control_state (权限/急停状态)

  LPMS-IG1 ───▶ openzen_driver ───────▶ /imu/data (100 Hz, frame: imu_link)
  RS16 雷达 ──▶ rslidar_sdk ──────────▶ /rslidar_points (10 Hz, frame: lidar_link)
  WTRTK-982 ──▶ snow_robot_gnss ──────▶ /gnss/fix, /gnss/heading (20 Hz)
  URDF 模型 ──▶ robot_state_publisher ─▶ /tf_static (base_footprint → 各传感器)
```

---

## 二、逐包核心源码详解（`src/snow_robot/`）

### 1. `snow_robot_base` — 底盘串口驱动与里程计
负责工控机与 STM32 底层单片机的双向通信，是整个上层最核心的基础包。

| 文件 | 含义与核心逻辑 |
| :--- | :--- |
| `snow_robot_base/protocol.py` | **串口二进制协议编解码**：定义帧头 `0x7B`、帧尾 `0x7D`、异或校验、下行速度帧打包（`build_command_frame`）与上行 28/32 字节遥测帧解析（含速度、电压、左右电机电流、MCU 毫秒时间戳与接管权限标志位） |
| `snow_robot_base/clock_sync.py` | **上位机-单片机时钟对齐**：消除 STM32 晶振漂移与串口传输延迟，将 MCU 毫秒时间戳映射到 ROS 2 系统时间轴 |
| `snow_robot_base/base_driver_node.py` | **底盘驱动主节点**：订阅 `/cmd_vel`（支持 `enable_motion_commands` 安全总开关与 `0.5 s` 超时清零），发布 `/odom`、`/base/motor_feedback` 与 `/base/control_state` |
| `config/base.yaml` | **底盘核心参数**：串口号 `/dev/snow_robot_base`、波特率 `115200`、速度限幅、里程计标定比例 `odom_x_scale: 1.0207`、是否发布 `odom→base_footprint` TF 等 |

### 2. `snow_robot_description` — 机器人模型与外参
| 文件 | 含义与核心逻辑 |
| :--- | :--- |
| `urdf/snow_robot.urdf` | **全车几何与静态 TF 定义**：定义 `base_footprint → base_link` 及所有传感器安装外参（`lidar_link`、`imu_link`、`gnss_main_mount`、`gnss_aux_mount`）。**更换传感器或新增相机时直接修改此文件** |
| `snow_robot_description/geometry.py` | 机器人轮距、传感器外参等常量读取与几何换算工具 |

### 3. `snow_robot_gnss` — 双天线 RTK 驱动（WTRTK-982 / UM982）
| 文件 | 含义与核心逻辑 |
| :--- | :--- |
| `snow_robot_gnss/framing.py` | NMEA 与 Unicore 混合串口数据帧切分与校验 |
| `snow_robot_gnss/protocol.py` | 解析 GGA、UNIHEADING 等语句，提取经纬度、高程、RTK 固定解状态、基线长度与双天线航向角 |
| `snow_robot_gnss/receiver_setup.py` | 启动时的只读语句输出请求（不修改接收机内部参数，不读取或保存 NTRIP/CORS 账号密码） |
| `snow_robot_gnss/gnss_node.py` | **GNSS 驱动主节点**：发布 `/gnss/fix`（`NavSatFix`）、`/gnss/heading`（`GnssHeading`）与 `/gnss/status`（`GnssStatus`） |
| `snow_robot_gnss/reference.py` / `reference_node.py` / `reference_sync.py` | 将经纬度与双天线航向转换到局部 ENU 平面参考系，便于作为室外轨迹可视化或评测参考 |
| `config/gnss.yaml` / `reference.yaml` | 串口设备路径、波特率与双天线安装方向标定参数 |
| `launch/gnss.launch.py` | 独立启动 GNSS 驱动与局部参考节点 |

### 4. `snow_robot_bringup` — 系统组合启动与配置
| 文件 | 含义与核心逻辑 |
| :--- | :--- |
| `launch/system.launch.py` | **整车总启动入口**：通过 `start_base`、`base_enable_motion_commands`、`start_imu`、`start_lidar`、`start_gnss`、`start_control` 等参数自由组合启动所需模块 |
| `launch/base.launch.py` | 启动底盘驱动节点 `base_driver_node` 与 `robot_state_publisher`（加载 URDF 广播静态 TF） |
| `launch/imu.launch.py` | 启动 `openzen_driver`，并将原始话题 `/openzen/data` 重映射为标准 `/imu/data`（`frame_id: imu_link`） |
| `launch/lidar.launch.py` | 启动速腾聚创 RS16 激光雷达驱动及可选 RViz 点云可视化 |
| `config/rslidar_rs16.yaml` | RS16 激光雷达 IP、端口、坐标系（`lidar_link`）与点云话题配置 |

### 5. `snow_robot_msgs` — 自定义消息包
| 文件 | 含义 |
| :--- | :--- |
| `msg/BaseControlState.msg` | 底盘控制权限、急停状态、航模/上位机接管标志与辅助电压 |
| `msg/MotorFeedback.msg` | 左右履带反馈速度与驱动电机电流原始值 |
| `msg/GnssHeading.msg` | 双天线 RTK 定向航向角、俯仰角、基线长与解状态 |
| `msg/GnssStatus.msg` | 卫星数、定位解类型（单点/浮点/固定解）与差分龄期 |

### 6. `snow_robot_control` — 可选基础运动控制包
不涉及论文算法，提供 3 个独立的标准 IMU 闭环辅助控制节点（若上层直接发 `/cmd_vel` 可完全不启用本包）：

| 文件 | 含义与核心逻辑 |
| :--- | :--- |
| `snow_robot_control/controller.py` / `yaw_rate_controller_node.py` | **100 Hz IMU 角速度闭环内环**：订阅 `/cmd_vel_target` 与 `/imu/data`，采用前馈 + 离散 PI 抑制偏航角速度偏差，输出到 `/cmd_vel` |
| `snow_robot_control/angle_controller.py` / `turn_angle_controller_node.py` | **定角转向节点**：订阅目标转向角，结合 IMU 积分航向完成原位定角度转向 |
| `snow_robot_control/heading_controller.py` / `heading_hold_controller_node.py` | **固定参数直线航向保持节点**：订阅 `/cmd_vel_heading_target`，起步自动锁定当前 IMU 航向并作 PD 直线纠偏 |
| `snow_robot_control/imu_input.py` / `input_quality.py` | IMU 四元数归一化、航向角提取与消息新鲜度（防过期）校验 |
| `config/*.yaml` / `launch/control.launch.py` | 各控制节点的增益、限幅与超时参数配置及组合启动文件 |

---

## 三、第三方传感器驱动（`src/third_party/`）

- `openzen_driver/`：LPMS-IG1 六轴 IMU 官方 ROS 2 驱动（串口 `/dev/snow_robot_imu`，`921600 bit/s`）。
- `rslidar_msg/` 与 `rslidar_sdk/`：速腾聚创 RS16 16 线激光雷达官方 ROS 2 驱动与消息定义。

---

## 四、配套配置与文档

- `config/udev/99-snow-robot.rules`：将底盘、IMU、RTK 三个 USB 串口固定映射为 `/dev/snow_robot_base`、`/dev/snow_robot_imu`、`/dev/snow_robot_gnss`，避免重启后 `/dev/ttyUSB*` 序号漂移。
- `scripts/install_dependencies.sh` / `install_udev_rules.sh` / `build.sh`：一键安装依赖、配置 udev 与 `colcon build` 编译脚本。
- `docs/`：包含 `INSTALL.md`（环境安装）、`HARDWARE_BRINGUP.md`（上电联调）、`ROBOSENSE_RS16.md`（雷达网络配置）、`RTK_INTEGRATION.md`（RTK 接入说明）。
