# 履带扫雪机器人底层控制固件（STM32F4）

本目录为履带扫雪机器人的 STM32F4 + FreeRTOS 底层单片机固件工程（Keil MDK），负责底盘安全门控、航模/PS2/上位机控制权限切换、KYDAS 电机驱动器 CAN 通信以及向上位机回报里程计与状态帧。

---

## 一、硬件与编译基本信息

- **Keil 工程文件**：`USER/WHEELTEC.uvprojx`
- **编译目标**：`Diff_Car`（ARM Compiler 5.06 update 7 验证通过）
- **运动学模型**：双侧履带差速转向
- **电机驱动器**：KYDAS4860-2E（扩展帧 CAN 协议，`500 kbit/s`，驱动器地址 `1`）
- **上位机串口**：`115200 bit/s`（帧头 `0x7B`、帧尾 `0x7D`、异或校验）
- **供电检测**：监测经 48 V 牵引系统稳压后的 12 V 辅助供电轨（停机阈值 `10.0 V`，告警/恢复 `10.5 V / 11.0 V`）

> 编译或上电移动车辆前，请先阅读同目录下的 `CONFIGURATION_REQUIRED.md`。

---

## 二、控制权限与安全门控流程

1. **上电默认航模遥控**：上电后 KYDAS 驱动器由直连的 **C7 航模遥控接收机** 直接控制（需提前将 C7 接收机失控保护 Fail-safe 设为中位零速）。
2. **PS2 按键请求接管**：按下 PS2 手柄 **START** 键，STM32 进入 CAN 接管状态，开始响应上位机串口指令并向 KYDAS 下发速度帧。
3. **强制安全门控**：CAN 接管期间，所有速度帧在发送前均须通过 `Turn_Off()` 急停、软件停机、电压检测与 CAN 链路健康检查（300 ms 反馈看门狗 + 发送邮箱失败计数）。
4. **退出接管与串口超时**：再次按下 **START** 键或断开 PS2 手柄时，发送一帧零速并停止 CAN 通信，平稳交回 C7 遥控；上位机串口指令超过 **500 ms** 未刷新自动超时停车。

---

## 三、核心目录与重要源码文件说明

### 1. 系统入口与初始化（`USER/`）
| 文件 | 作用说明 |
| :--- | :--- |
| `USER/main.c` | 程序入口，创建 FreeRTOS 各类周期任务并启动调度器 |
| `USER/system.c` / `system.h` | 外设统一初始化（时钟、串口、CAN、ADC、定时器、编码器、OLED 等）及全局数据结构定义 |
| `USER/stm32f4xx_it.c` | 中断服务函数入口 |

### 2. 核心控制与通信任务（`BALANCE/`）
| 文件 | 作用说明 |
| :--- | :--- |
| `BALANCE/balance_task.c` | **核心控制主任务**：读取控制源优先级、执行 `Turn_Off()` 安全门控、将线速度/角速度解算为左右履带目标转速并通过 CAN 下发给 KYDAS 驱动器 |
| `BALANCE/control.c` | 差速运动学正/逆解算及底层速度限幅辅助逻辑 |
| `BALANCE/data_task.c` | **上位机串口上行任务**：打包当前线速度、角速度、板载 IMU、12 V 辅助电压、左右电机电流、MCU 毫秒时间戳与控制权限状态位，以 28/32 字节帧发给工控机 |
| `BALANCE/uartx_callback.c` | **上位机串口下行解析**：独立维护 `USART1` 与 `USART3` 帧解析状态机，解析工控机发来的 `/cmd_vel` 速度指令并刷新 500 ms 通信超时计时 |
| `BALANCE/can_callback.c` | **CAN 接收回调与健康监测**：解析 KYDAS 驱动器回报的左右轮速、电流及状态帧，维护 300 ms CAN 反馈看门狗（超时即拒收过期反馈） |
| `BALANCE/ps2_task.c` | **PS2 手柄任务**：处理手柄按键逻辑（`START` 切换 CAN 接管/退出、手柄断连保护） |
| `BALANCE/robot_select_init.c` | 根据拨码/ADC 通道读取车型配置并加载对应轮距、轮径、减速比参数（已拦截未实现的 6–8 档防零参运算） |
| `BALANCE/imu_task.c` / `filter.c` | 板载 IMU 采样与基础滤波（上位机默认使用外置高精度 LPMS-IG1，板载 IMU 仅作备用） |
| `BALANCE/show_task.c` / `led_task.c` | OLED 状态显示与 LED 闪烁指示 |

### 3. 车型物理参数（`CarType/`）
| 文件 | 作用说明 |
| :--- | :--- |
| `CarType/diff_robot_init.c` | **本车使用的差速履带参数定义**：履带中心距、主动轮直径、减速比、电机额定转速等（其余 `4wd/akm/mec/omni` 为框架预留车型） |

### 4. 硬件底层驱动（`HARDWARE/`）
| 文件 | 作用说明 |
| :--- | :--- |
| `HARDWARE/can.c` | STM32 CAN 外设初始化与扩展帧收发封装（已移除周期阻塞延时） |
| `HARDWARE/uartx.c` / `dma.c` | 串口与 DMA 收发底层驱动 |
| `HARDWARE/motor.c` / `encoder.c` | 电机与编码器接口驱动 |
| `HARDWARE/adc.c` / `enable_key.c` / `key.c` | 辅助电压采样、使能/急停开关与按键检测 |
| `HARDWARE/pstwo.c` / `remote.c` / `USB_APP/` | PS2 手柄及 USB HID 主机驱动 |

---

## 四、二次开发常见修改入口

- **修改履带轮距、轮径或减速比**：改 `CarType/diff_robot_init.c` 与 `BALANCE/robot_select_init.c`。
- **修改 KYDAS CAN 驱动器地址、波特率或协议**：改 `HARDWARE/can.c`、`BALANCE/can_callback.c` 与 `BALANCE/balance_task.c`。
- **修改上位机串口通信帧格式或超时时间**：改 `BALANCE/data_task.c`、`BALANCE/uartx_callback.c`（需与上层 `snow_robot_ws/src/snow_robot/snow_robot_base/snow_robot_base/protocol.py` 保持同步）。
- **修改 PS2 切换接管按键逻辑**：改 `BALANCE/ps2_task.c`。

---

## 五、编译产物与烧录固件

- 编译中间文件输出至 `OBJ/`（已由 `.gitignore` 忽略）。
- `release/` 目录存放已核验的可直接烧录 `.hex` 固件，使用 FlyMcu 即可下载（注：`release/legacy/Diff_Car_2025-12-17_unmodified.hex` 为早期未加固原始固件，不建议使用）。
