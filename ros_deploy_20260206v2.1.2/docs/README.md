# 天工行者人形机器人 MuJoCo 仿真与真机部署文档

> **版本**: v2.1  
> **发布日期**: 2026-02-06  
> **适用系统**: Ubuntu 22.04 LTS + ROS 2 Humble

---

## 📖 项目简介

`ros_deploy` ros_deploy是天工人形机器人ROS2仿真与控制软件包集合，用于实现基于强化学习的人形机器人控制。该项目支持MuJoCo仿真环境和真实机器人硬件，提供完整的强化学习控制管道。


## 核心特性

- 🤖 **强化学习控制** - 基于神经网络策略的实时运动控制
- 🎮 **多模态运动** - 支持站立、行走、跑步三种运动模式
- 🔄 **仿真与真机统一** - MuJoCo 高精度仿真 + 真机硬件部署，使用相同控制接口
- ⚡ **OpenVINO 加速** - 神经网络推理优化，降低控制延迟
- 🎯 **安全状态机** - 多状态切换管理（STOP/ZERO/MLP），确保操作安全
- 🕹️ **多种控制方式** - 支持 GUI、手柄、键盘、控制台输入
- 🔧 **模块化架构** - 基于 ROS 2 插件系统，易于扩展和维护

---

## 📁 项目结构

```
┌── README.md                   # Readme文档
├── DeveloperGuide.md           # 开发者详细文档
├── UserGuide.md                # 用户快速入门指南
└── DISCLAIMER.md               # 免责声明

ros_deploy/
├── src/
│   ├── bodyctrl_msgs/          # 天工机器人基础消息定义包
│   ├── mujoco_node/            # MuJoCo仿真节点与场景配置
│   ├── rl_control_new/         # 强化学习控制主程序
│   ├── sim_joy/                # 仿真遥控与GUI工具
│   ├── tienkung2_pro/          # 天工无疆（Pro）URDF模型、配置文件与策略模型
│   ├── tienkung2_plus/         # 天工无界（Plus）URDF模型、配置文件与策略模型
│   ├── tienkung2_lite/         # 天工行者（Lite）URDF模型、配置文件与策略模型
│   └── x_humanoid_rl_sdk/      # 强化学习控制SDK（状态机+接口）
├── run_body_control.sh         # 真机环境的底层驱动启动脚本
├── run_sim.sh                  # 仿真启动脚本
├── run_real.sh                 # 真机启动脚本（可选）
├── build/                      # 编译输出目录
├── install/                    # 安装输出目录
└── log/                        # 日志输出目录

```
---

## 🚀 快速开始

### 1. 系统要求

| 项目 | 要求 |
|------|------|
| **操作系统** | Ubuntu 22.04 LTS |
| **ROS 版本** | ROS 2 Humble |
| **内存** | 最低 8GB，推荐 16GB |
| **存储空间** | 至少 20GB |

### 2. 环境配置

```bash
# 1. 安装 ROS 2 Humble（如果尚未安装）
sudo apt update
sudo apt install -y ros-humble-desktop

# 2. 安装基础依赖
sudo apt install -y cmake build-essential git \
    libeigen3-dev libyaml-cpp-dev libspdlog-dev libfmt-dev \
    ros-humble-eigen3-cmake-module ros-humble-pluginlib \
    ros-humble-ament-cmake ros-humble-ament-index-cpp \
    python3-colcon-common-extensions python3-rosdep

# 3. 安装 OpenVINO（神经网络加速）
wget -O- https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB | \
    gpg --dearmor | sudo tee /usr/share/keyrings/intel-sw-products.gpg > /dev/null
echo "deb [signed-by=/usr/share/keyrings/intel-sw-products.gpg] \
    https://apt.repos.intel.com/openvino/2023 ubuntu22 main" | \
    sudo tee /etc/apt/sources.list.d/intel-openvino-2023.list
sudo apt update && sudo apt install -y openvino

# 4. 仿真环境额外依赖（可选）
sudo apt install -y libglfw3-dev libgl1-mesa-dev python3-tk
pip3 install inputs pynput

# 5. 真机环境额外依赖（可选）
sudo apt install -y ros-humble-joy
```

### 3. 编译项目

```bash
# 解压并进入工作空间
cd ros_deploy/

# 加载 ROS 2 环境（确保已退出 conda 虚拟环境）
conda deactivate
source /opt/ros/humble/setup.bash

# 编译所有包
colcon build --symlink-install

# 加载工作空间
source install/setup.bash
```

### 4. 运行仿真

```bash
# 启动 MuJoCo 仿真 + 控制器 + GUI
ros2 launch mujoco_node run_simulation.launch.py

# 或使用启动脚本（如果提供）
./run_sim.sh
```

**操作步骤**：
1. 等待仿真窗口和 GUI 界面启动（约 5 秒）
2. 点击 GUI 中的 **[D]** 按钮进入归零状态
3. 再次点击 **[D]** 按钮取消归零
4. 点击 **[A]** 按钮激活站立策略
5. 使用滑块控制机器人移动（Y1：前后，Y2：转向）
6. 点击 **[C]** 按钮停止控制

### 5. 真机部署

```bash
# SSH 登录到机器人工控机
ssh ubuntu@192.168.41.1

# 进入工作空间
cd ~/ros2ws/ros_deploy
source install/setup.bash

# 启动控制栈
ros2 launch rl_control_new rl.launch.py config_file:="config/config.yaml" model_package:="tienkung2_pro"

# 或使用启动脚本（如果提供）
./run_real.sh
```

**手柄操作**：
- **D 键**：归零（ZERO）
- **A + G 中位**：激活策略（MLP）
- **C 键**：停止（STOP）
- **H 键**：切换策略模式（站立/行走/跑步）
- **左摇杆**：前后/左右移动
- **右摇杆**：原地转向

---

## 📚 文档说明

### 核心文档

1. **README.md**（本文件）
   - 项目概述和快速开始指南
   - 适合首次接触项目的用户

2. **UserGuide.md**
   - 用户快速入门指南
   - 包含基本操作流程和常见问题

3. **DeveloperGuide.md**
   - 完整的开发者文档（约 2000 行）
   - 包含详细的系统架构、模块说明、配置参数、开发指南等

### 推荐阅读顺序

1. **新手用户**：README.md → UserGuide.md
2. **开发者**：README.md → DeveloperGuide.md → 模块源码
3. **系统集成**：DeveloperGuide.md（第 7-8 章：真机部署与配置）

---

## 🛠️ 核心模块

### 1. bodyctrl_msgs
定义天工机器人的标准 ROS 2 消息和服务类型（电机状态、控制指令、IMU 数据等）。

### 2. mujoco_node
基于 MuJoCo 3.3.7 的物理仿真节点，负责场景渲染和传感器模拟。

### 3. rl_control_new
强化学习控制主程序，实现状态机管理、策略推理和关节控制。

### 4. sim_joy
仿真遥控工具，提供 GUI 虚拟控制器和手柄/键盘输入映射。

### 5. x_humanoid_rl_sdk
强化学习控制 SDK，提供状态机（FSM）和机器人接口抽象。

### 6. tienkung2_pro/plus/lite
机器人模型资源包，包含 MJCF 场景、URDF 模型、配置文件和策略模型。

---

## ⚙️ 配置文件

### 主要配置文件

- **config_sim.yaml**：仿真环境配置（PD 增益、策略路径、IMU 校准等）
- **config.yaml**：真机环境配置
- **policy.xml + policy.bin**：OpenVINO 格式的神经网络策略模型

### 策略模型路径

```
tienkung2_pro/config/
├── stand/              # 站立策略
│   ├── policy.xml
│   └── policy.bin
├── walk/               # 行走策略
│   ├── policy.xml
│   └── policy.bin
└── run/                # 跑步策略
    ├── policy.xml
    └── policy.bin
```

---

## 🔧 常见问题

### Q1: 编译时找不到 Eigen3
```bash
sudo apt install libeigen3-dev ros-humble-eigen3-cmake-module
```

### Q2: 找不到策略模型文件
```bash
# 检查文件是否存在
ls -la install/tienkung2_pro/share/tienkung2_pro/config/walk/

# 重新编译模型包
colcon build --packages-select tienkung2_pro --symlink-install
```

### Q3: 仿真运行缓慢
- 降低 MJCF 文件中的视觉质量设置
- 简化碰撞网格为简单几何体
- 减少仿真精度参数（timestep、iterations）

### Q4: 机器人倒地或抖动
- 确保按照标准流程操作：STOP → ZERO → MLP
- 检查 IMU 数据是否正常：`ros2 topic echo /imu`
- 检查 PD 增益是否合理（真机可能需要降低 Kp）

---

## 📞 技术支持

- **详细文档**：参见 `DeveloperGuide.md`（系统架构、API 文档、故障排查）
- **用户指南**：参见 `UserGuide.md`（快速入门、操作流程）
- **源码结构**：参见各模块 `README.md`（如 `src/x_humanoid_rl_sdk/README.md`）

---

## ⚠️ 安全注意事项

- ⚠️ 操作真机时保持至少 **2 米安全距离**
- ⚠️ 确保机器人周围 **3 米内无障碍物**
- ⚠️ 紧急情况下立即按 **C 键**并关闭电源
- ⚠️ 电池电量低于 **20%** 时停止运行并充电
- ⚠️ 禁止触碰运行中的机器人（关节力矩可达 50Nm）

---

## 📄 许可证

本项目遵循相应的开源许可证，详见 `DISCLAIMER.md`。

---

## 🎯 下一步

1. **新手用户**：阅读 `UserGuide.md` 并尝试仿真环境
2. **开发者**：深入学习 `DeveloperGuide.md` 并探索源码
3. **系统集成**：配置真机网络并参考第 7 章真机部署流程

**祝您使用愉快！🚀**

---

<div align="center">
  <b>🚀 开始您的人形机器人强化学习之旅!</b>
  <br><br>
  Made with ❤️ by ECBG Humanoid Team
</div>