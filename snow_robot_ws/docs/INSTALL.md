# 安装与构建

## 系统要求

- Ubuntu 22.04 64 位
- ROS 2 Humble Desktop
- Python 3.10

安装工程运行依赖：

```bash
cd ~/snow_robot_ws
./scripts/install_dependencies.sh
```

脚本需要 sudo 密码，仅安装 ROS 和 Python 运行依赖，不下载新的源代码仓库。

构建：

```bash
./scripts/build.sh
source install/setup.bash
```

测试与无硬件验收：

```bash
./scripts/test.sh
./scripts/validate_offline.sh
```

每个新终端需要：

```bash
source /opt/ros/humble/setup.bash
source ~/snow_robot_ws/install/setup.bash
```

不要把 `build/`、`install/`、`log/`、bag 或临时日志提交到源代码仓库。
