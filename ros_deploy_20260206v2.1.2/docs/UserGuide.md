# 天工行者人形机器人 MuJoCo 仿真与真机部署文档

## 项目概述

`ros_deploy` 是天工人形机器人ROS2仿真与控制软件包集合，用于实现基于强化学习的人形机器人控制。该项目支持MuJoCo仿真环境和真实机器人硬件，提供完整的强化学习控制管道。

## 核心特性

- 🤖 **强化学习控制** - 基于神经网络策略的实时运动控制
- 🎮 **多模态运动** - 支持站立、行走、跑步三种运动模式
- 🔄 **仿真与真机统一** - MuJoCo 高精度仿真 + 真机硬件部署，使用相同控制接口
- ⚡ **OpenVINO 加速** - 神经网络推理优化，降低控制延迟
- 🎯 **安全状态机** - 多状态切换管理（STOP/ZERO/MLP），确保操作安全
- 🕹️ **多种控制方式** - 支持 GUI、手柄、键盘、控制台输入
- 🔧 **模块化架构** - 基于 ROS 2 插件系统，易于扩展和维护


## 项目结构

```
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


## 核心软件包说明

### 1. bodyctrl_msgs

天工机器人的基础消息定义包。

### 2. mujoco_node

基于MuJoCo 3.x的仿真主节点。

- 负责加载MJCF场景文件 (`tienkung2_pro/assets/mjcf`)
- 执行物理仿真步进
- 发布传感器数据，订阅控制指令
- 包含仿真启动文件 `run_simulation.launch.py`

### 3. rl_control_new

基于强化学习的机器人控制主程序，实现：

- 加载训练好的神经网络策略（支持OpenVINO加速）
- 实时状态观测与动作推理
- 关节控制指令发布
- 插件化架构（pluginlib）

**关键特性**：

- 策略模型文件：`tienkung2_pro/config/policy/policy.xml`
- 机器人配置1：`tienkung2_pro/config/config_sim.yaml`
- 机器人配置2：`tienkung2_pro/config/config.yaml`
- 控制频率：可配置（默认与策略训练一致）
- 支持OpenVINO神经网络推理加速

### 4. sim_joy

提供仿真环境的遥控与可视化工具。

- **Teleop**: 支持手柄、键盘、控制台输入转换为控制指令
- **GUI**: 图形化界面显示遥控状态，提供虚拟滑块与按键
- 自动随仿真启动，无需单独运行

### 5. tienkung2_pro

天工Pro机器人的资产与配置包，包含：

- **Assets**：URDF模型、STL网格、MJCF仿真场景
- **Config**：强化学习策略文件、PID参数、机器人配置YAML
- 不再包含源码，仿真逻辑已移至 `mujoco_node`

### 6. x_humanoid_rl_sdk

强化学习控制的C++ SDK库，提供：

- **状态机管理（FSM）**：STOP、ZERO（归零）、MLP（RL控制）等状态
- **机器人接口抽象**：统一的关节读写接口
- **数据结构**：`RobotData` 包含关节位置、速度、力矩等
- **安全逻辑**：状态切换检查与保护机制

## 系统环境准备

本章节分为 **通用环境**、**仿真环境** 和 **真机部署** 三部分。

### 1. 通用环境配置（仿真环境+真机环境）

推荐系统：**Ubuntu 22.04 LTS** + **ROS 2 Humble**

注意：软件安装及使用建议不在conda环境下（conda deactivate）

#### 安装基础依赖

```bash
# 1. 设置ROS2源地址
conda deactivate
sudo apt install curl gnupg2
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 2. 更新系统，获取ROS 2 Humble基础包
sudo apt update
sudo apt install -y ros-humble-desktop

# 3. 编译工具
sudo apt install -y cmake build-essential git

# 4. C++核心依赖库 (Eigen3, Yaml-cpp, Spdlog, Fmt)
sudo apt install -y libeigen3-dev libyaml-cpp-dev libspdlog-dev libfmt-dev

# 5. ROS 2 构建依赖包 (必须安装，否则cmake会报错)
sudo apt install -y ros-humble-eigen3-cmake-module \
                    ros-humble-pluginlib \
                    ros-humble-ament-cmake \
                    ros-humble-ament-index-cpp

# 6. ROS 2 开发工具 (colcon, rosdep)
sudo apt install -y python3-colcon-common-extensions python3-rosdep
```

#### 安装 OpenVINO

用于神经网络推理加速，显著降低控制延迟。

**安装步骤 (Ubuntu 22.04 LTS):**

1. 下载并添加 Intel OpenVINO GPG 密钥：
   ```bash
   wget -O- https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB | gpg --dearmor | sudo tee /usr/share/keyrings/intel-sw-products.gpg > /dev/null
   ```

2. 添加 OpenVINO APT 源：
   ```bash
   echo "deb [signed-by=/usr/share/keyrings/intel-sw-products.gpg] https://apt.repos.intel.com/openvino/2023 ubuntu22 main" | sudo tee /etc/apt/sources.list.d/intel-openvino-2023.list
   ```

3. 更新源并安装 OpenVINO：
   ```bash
   sudo apt update
   sudo apt install -y openvino
   ```

### 2. 仿真环境准备（MuJoCo）

如需运行仿真，需安装以下依赖：

#### 安装仿真依赖

```bash
# MuJoCo图形依赖
sudo apt install -y libglfw3-dev libgl1-mesa-dev

# sim_joy 工具依赖 (用于GUI和遥控)
sudo apt install -y python3-tk
pip3 install inputs pynput
```

### 3. 真机部署准备

如需部署到真实机器人，需安装以下依赖：

#### 安装真机依赖

```bash
# 手柄驱动
sudo apt install -y ros-humble-joy
```

## 编译项目

### 1. 克隆或进入工作空间

```bash
cd ~/ros_deploy
conda deactivate
```

### 2. 编译所有包

```bash
# 加载ROS2环境
source /opt/ros/humble/setup.bash

# 编译
colcon build --symlink-install
```

### 3. 设置环境变量

```bash
source install/setup.bash
```

## 使用指南

### Part 1: 仿真执行 (Simulation)

在无需物理机器人的情况下，验证控制策略和系统逻辑。

#### 启动仿真与控制

```bash
source install/setup.bash

# 方式1
ros2 launch mujoco_node run_simulation.launch.py

# 方式2
./run_sim.sh
```

**系统将自动启动以下模块**：

1. **MuJoCo Simulation**: 物理仿真环境。
2. **Controller**: `rl_control_new` 节点。
3. **Sim Joy GUI**: 仿真遥控界面（虚拟遥控器）。

#### 操作说明

仿真环境使用 **仿真遥控器 (Sim Joy)** 模拟真机手柄的信号输出 (`/sbus_data`)，因此**控制逻辑与真机完全一致**。

- 提供虚拟滑块和按钮，直观模拟手柄摇杆和按键状态。

| 按钮/滑块 | 功能 | 说明 |
|----------|------|------|
| **D** | ZERO (归零) | 机器人回到初始站立姿态 |
| **A** | MLP (动作) | 激活强化学习策略，开始动作，当前动作有【站立/行走/跑步】 |
| **C** | STOP (停止) | 进入阻尼保护/停止状态 |
| **H** | SWITCH (切换) | 切换动作【站立/行走/跑步】 |
| **滑块Y1 / X1** | 移动控制 | 前后/左右平移 |
| **滑块Y2** | 转向控制 | 原地旋转 |

**操作流程**：启动 -> 按 **D** 归零，再次按D取消 -> 按 **A** 执行站立 -> 按 **C** 停止。

### Part 2: 真机部署 (Real Robot)

部署到机器人机载计算机（运控板x86工控机 192.168.41.1）。

#### 启动控制栈

```bash
source install/setup.bash

# 方式1
ros2 launch rl_control_new rl.launch.py

# 方式2
./run_real.sh
```

#### 手柄控制操作指南

| 按键/拨杆 | 功能 | 说明 |
|----------|------|------|
| **D** | ZERO (归零) | 机器人回到初始站立姿态 |
| **A** | MLP (行走) | 激活强化学习策略，开始行走 |
| **C** | STOP (停止) | 进入阻尼保护/停止状态 |
| **左摇杆** | 移动控制 | 前后/左右平移 |
| **右摇杆** | 转向控制 | 原地旋转 |

**操作流程**：启动 -> 按 **D** 归零 -> 按 **A** 开始行走 -> 按 **C** 停止。

#### 注意事项

- 确保 body_control 已启动并正确发布话题。
  - 关闭自启动：`sudo systemctl stop proc_manager.service`
  - 重启机器
  - 手动启动 body_control：
    ```bash
    sudo su
    cd /home/ubuntu/ros2ws
    source install/setup.bash
    ros2 launch body_control body.launch.py
    ```
- 确保遥控器已经正常连接

## 相关资源

- [ROS 2官方文档](https://docs.ros.org/en/humble/)
- [MuJoCo文档](https://github.com/google-deepmind/mujoco)
- [OpenVINO工具套件](https://docs.openvino.ai/)

---

<div align="center">
  <b>🚀 开始您的人形机器人强化学习之旅!</b>
  <br><br>
  Made with ❤️ by ECBG Humanoid Team
</div>