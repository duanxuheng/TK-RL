# 天工行者人形机器人 MuJoCo 仿真与真机部署文档

> **版本**: v2.0  
> **最后更新**: 2026-02-01  
> **适用系统**: Ubuntu 22.04 LTS + ROS 2 Humble

---

## 📑 目录

- [1. 项目概述](#1-项目概述)
- [2. 系统架构](#2-系统架构)
- [3. 软件包详解](#3-软件包详解)
- [4. 环境配置](#4-环境配置)
- [5. 编译与安装](#5-编译与安装)
- [6. 仿真使用指南](#6-仿真使用指南)
- [7. 真机部署指南](#7-真机部署指南)
- [8. 配置文件说明](#8-配置文件说明)
- [9. 开发指南](#9-开发指南)
- [10. 故障排查](#10-故障排查)
- [11. 附录](#11-附录)

---

## 1. 项目概述

### 1.1 项目简介

`ros_deploy` 是天工人形机器人ROS2仿真与控制软件包集合，用于实现基于强化学习的人形机器人控制。该项目支持MuJoCo仿真环境和真实机器人硬件，提供完整的强化学习控制管道。

### 1.2 核心特性

**核心特性**：

#### 控制技术
- **强化学习控制** - 基于神经网络策略的实时运动控制
- **OpenVINO 加速** - 使用 Intel OpenVINO 进行神经网络推理加速，降低控制延迟

#### 运行环境
- **MuJoCo 物理仿真** - 高精度仿真环境，用于算法验证和闭环测试
- **真机硬件部署** - 支持直接部署到机器人机载计算机（x86 工控机）
- **统一控制接口** - 仿真与真机使用相同的控制逻辑和消息接口

#### 功能特性
- **多模态策略** - 支持站立（Stand）、行走（Walk）、跑步（Run）三种运动模式
- **有限状态机** - 安全的状态切换管理（STOP/ZERO/MLP），保障操作安全
- **多种控制方式** - 支持 GUI 图形界面、手柄、键盘、控制台多种输入方式

#### 系统架构
- **模块化设计** - 基于 ROS 2 插件系统的可扩展架构
- **硬件抽象层** - 统一的机器人接口，支持仿真和真机无缝切换
- **标准化通信** - ROS 2 消息接口和服务类型定义

- 
### 1.3 技术栈

- **操作系统**: Ubuntu 22.04 LTS
- **中间件**: ROS 2 Humble
- **仿真引擎**: MuJoCo 3.3.7
- **编程语言**: C++17, Python 3
- **推理框架**: OpenVINO 2023
- **核心库**: Eigen3, yaml-cpp, spdlog, fmt

---

## 2. 系统架构

### 2.1 整体架构图

```
┌─────────────────────────────────────────────────────────────────┐
│                        用户控制层                                 │
│  ┌──────────┐  ┌──────────┐   ┌──────────┐  ┌──────────┐       │
│  │GUI控制   │  │手柄控制   │   │键盘控制   │  │控制台输入 │       │
│  └────┬─────┘  └────┬─────┘   └────┬─────┘  └────┬─────┘       │
│       └─────────────┴──────────────┴─────────────┘             │
└───────────────────────────┬─────────────────────────────────────┘
                            │ /sbus_data (Joy/SbusData)
┌───────────────────────────┴─────────────────────────────────────┐
│                   强化学习控制层 (rl_control_new)                 │
│  ┌──────────────────────────────────────────────────────────┐  │
│  │  RLControlNewPlugin (主控制节点)                          │  │
│  │  ├─ 状态订阅: motor_state, imu, sbus_data               │  │
│  │  ├─ 状态机管理: RobotFSM                                 │  │
│  │  ├─ RL策略推理: OpenVINO (MLP)                           │  │
│  │  └─ 控制指令发布: motor_ctrl                             │  │
│  └──────────────────────────────────────────────────────────┘  │
└───────────────────────────┬─────────────────────────────────────┘
                            │
        ┌───────────────────┴───────────────────┐
        │                                       │
┌───────┴────────────┐              ┌───────────┴─────────────┐
│   仿真环境          │              │     真机环境             │
│  (mujoco_node)     │              │  (body_control)         │
│                    │              │                         │
│ ┌────────────────┐ │              │ ┌─────────────────────┐ │
│ │ MuJoCo 仿真器  │ │              │ │  硬件驱动接口        │ │
│ │ ├─物理引擎     │ │              │ │  ├─电机驱动          │ │
│ │ ├─碰撞检测     │ │              │ │  ├─IMU驱动           │ │
│ │ └─传感器模拟   │ │              │ │  └─手柄接收          │ │
│ └────────────────┘ │              │ └─────────────────────┘ │
└────────────────────┘              └─────────────────────────┘
```

### 2.2 数据流图

```
┌─────────────┐     /sbus_data      ┌──────────────────┐
│  输入设备    ├────────────────────►│  rl_control_new  │
│ (手柄/GUI)   │                     │                  │
└─────────────┘                     │  ┌────────────┐  │
                                    │  │ RobotFSM   │  │
┌─────────────┐    /motor_state     │  │ (状态机)    │  │
│ body_control├────────────────────►│  └─────┬──────┘  │
│  or mujoco  │                     │        │         │
└──────┬──────┘      /imu           │  ┌─────▼──────┐  │
       │    ────────────────────────┤  │ MLP Policy │  │
       │                            │  │ (OpenVINO) │  │
       │        /motor_ctrl         │  └─────┬──────┘  │
       │    ◄───────────────────────┤        │         │
       │                            └────────┼─────────┘
       │                                     │
       └─────────────────────────────────────┘
                    控制指令反馈
```

### 2.3 核心模块关系

```
x_humanoid_rl_sdk (核心SDK)
├── RobotFSM (状态机管理)
│   ├── StateStop  (停止状态)
│   ├── StateZero  (归零状态)
│   └── StateMLP   (RL控制状态)
└── RobotInterface (机器人接口抽象)
    ├── SimInterface  (仿真接口实现)
    └── RealInterface (真机接口实现)

rl_control_new (控制主程序)
├── RLControlNewPlugin (主控制逻辑)
├── JoyStick (手柄输入处理)
└── p2s (串并联转换库)

bodyctrl_msgs (消息接口)
├── MotorStatusMsg (电机状态消息)
├── CmdMotorCtrl (电机控制指令)
├── Imu (IMU数据)
└── SbusData (手柄/遥控数据)
```

---

## 3. 软件包详解

### 3.1 bodyctrl_msgs

**功能**：定义天工机器人的标准ROS 2消息和服务类型。

**关键消息类型**：

| 消息类型          | 说明            | 主要字段                                                     |
|------------------|-----------------|-------------------------------------------------------------|
| `MotorStatusMsg` | 电机状态信息     | `motor_id`, `position`, `velocity`, `torque`, `temperature` |
| `CmdMotorCtrl`   | 力位混合控制指令 | `motor_id`, `position`, `velocity`, `kp`, `kd`, `torque`    |
| `Imu`            | IMU传感器数据    | `euler` (RPY), `gyro` (角速度), `acc` (加速度), `quaternion` |
| `SbusData`       | 手柄遥控数据     | `axes[12]` (12通道摇杆值) |

**服务类型**：

| 服务类型          | 说明          |
|------------------|---------------|
| `MotorInit`      | 电机初始化服务 |
| `MotorStart/Stop`| 电机启停控制   |
| `JointSetZero`   | 关节归零服务   |

**目录结构**：
```
bodyctrl_msgs/
├── msg/              # 消息定义
│   ├── MotorStatusMsg.msg
│   ├── CmdMotorCtrl.msg
│   ├── Imu.msg
│   └── SbusData.msg
├── srv/              # 服务定义
│   ├── MotorInit.srv
│   └── JointSetZero.srv
├── doc/              # 文档
│   └── BodyControlNode.md
├── CMakeLists.txt
└── package.xml
```

---

### 3.2 mujoco_node

**功能**：基于 MuJoCo 3.3.7 的物理仿真节点，负责加载机器人模型、执行物理仿真、模拟传感器数据。

**核心功能**：
- 加载 MJCF 场景文件（机器人模型 + 环境）
- 实时物理仿真步进（默认频率：50Hz，dt=0.02s）
- 发布传感器数据：
  - `/motor_state` (电机状态)
  - `/imu` (IMU数据)
- 订阅控制指令：
  - `/motor_ctrl` (电机控制指令)
- 图形化渲染：支持 GLFW 窗口显示仿真场景

**启动文件**：

| 文件 | 说明 |
|------|------|
| `simulation.launch.py` | 仅启动 MuJoCo 仿真节点 |
| `run_simulation.launch.py` | 一键启动仿真 + 控制 + GUI |

**主要参数**：
```yaml
model_package: tienkung2_pro        # 模型资源包
model_file: assets/mjcf/tienkung.xml  # MJCF模型文件路径
config_file: config/config_sim.yaml   # 仿真配置文件
```

**目录结构**：
```
mujoco_node/
├── src/
│   └── mujoco_node.cpp    # 仿真主程序
├── launch/
│   ├── simulation.launch.py
│   └── run_simulation.launch.py
├── mujoco-3.3.7/          # MuJoCo库文件
├── CMakeLists.txt
└── package.xml
```

---

### 3.3 rl_control_new

**功能**：基于强化学习的机器人控制主程序，核心控制逻辑实现。

**核心组件**：

#### 3.3.1 RLControlNewPlugin（主控制插件）

**职责**：
- 实时读取机器人状态（关节位置、速度、IMU数据）
- 调用强化学习策略网络推理动作
- 计算PD控制指令并发布
- 管理状态机切换
- 处理手柄输入信号

**订阅话题**：
```cpp
/motor_state      (bodyctrl_msgs::MotorStatusMsg)  // 电机状态
/imu              (bodyctrl_msgs::Imu)             // IMU数据
/sbus_data        (sensor_msgs::Joy)               // 手柄输入
```

**发布话题**：
```cpp
/motor_ctrl       (bodyctrl_msgs::CmdMotorCtrl)    // 电机控制指令
```

**控制流程**：
```
1. 初始化阶段
   ├─ 加载配置文件 (config_sim.yaml / config.yaml)
   ├─ 初始化状态机 (RobotFSM)
   ├─ 加载RL策略模型 (OpenVINO .xml/.bin)
   └─ 创建ROS 2订阅/发布

2. 控制循环 (50Hz)
   ├─ 读取传感器数据
   │   ├─ 关节位置/速度
   │   ├─ IMU数据（姿态、角速度）
   │   └─ 手柄输入
   ├─ 状态机更新
   │   ├─ 检查状态切换条件
   │   └─ 执行状态转换逻辑
   ├─ 策略推理 (MLP状态)
   │   ├─ 构建观测向量 (750维)
   │   ├─ OpenVINO推理
   │   └─ 解析动作输出 (20维)
   ├─ PD控制计算
   │   ├─ 目标位置 = 默认位置 + RL动作 * scale
   │   ├─ 力矩 = Kp*(q_d - q) + Kd*(q_dot_d - q_dot)
   │   └─ 串并联转换 (p2s)
   └─ 发布控制指令
```

#### 3.3.2 插件系统

**JoyStick插件**：
- 处理手柄原始输入（Xbox/云卓遥控器）
- 映射按键到状态机指令
- 解析摇杆通道到速度命令

**p2s插件**：
- 串并联机构运动学转换
- 用于腿部关节的并联机构控制

**目录结构**：
```
rl_control_new/
├── src/
│   ├── plugins/
│   │   ├── rl_control_new/
│   │   │   ├── include/
│   │   │   │   ├── RLControlNewPlugin.h
│   │   │   │   └── bodyIdMap.h
│   │   │   └── src/
│   │   │       └── RLControlNewPlugin.cpp
│   │   ├── JoyStick/
│   │   ├── p2s/
│   │   └── x_humanoid_rl_sdk/  # SDK集成
│   └── common/
│       └── util/
├── launch/
│   └── rl.launch.py
├── rlctrlnew_plugin.xml  # pluginlib声明
├── CMakeLists.txt
└── package.xml
```

---

### 3.4 x_humanoid_rl_sdk

**功能**：强化学习控制的C++ SDK库，提供状态机管理和机器人接口抽象。

#### 3.4.1 有限状态机（FSM）

**状态类型**：

| 状态名称 | 功能描述 | 典型行为 |
|---------|---------|---------|
| **STOP** | 停止状态 | 所有关节保持阻尼模式，低刚度控制 |
| **ZERO** | 归零状态 | 关节平滑过渡到初始姿态（站立预备） |
| **MLP** | RL控制状态 | 执行强化学习策略，实现站立/行走/跑步 |

**状态转换规则**：
```
STOP ──[D键/D按钮]──► ZERO
ZERO ──[A键/A+G按钮]──► MLP
MLP  ──[C键/C按钮]──► STOP
任意状态 ──[急停]──► STOP
```

**状态机实现**：
```cpp
class RobotFSM {
public:
    virtual void RunFSM(xbox_flag &flag) = 0;
    virtual FSMStateName getCurrentState() = 0;
};

class FSMState {
public:
    virtual void OnEnter() = 0;        // 状态进入时执行
    virtual void Run(xbox_flag &flag) = 0;  // 状态运行逻辑
    virtual void OnExit() = 0;         // 状态退出时执行
    virtual FSMStateName CheckTransition(xbox_flag &flag) = 0;  // 检查转换条件
};
```

#### 3.4.2 机器人接口（RobotInterface）

**数据结构**：
```cpp
struct RobotData {
    // 状态变量 (26维 = 6浮动基 + 20关节)
    Eigen::VectorXd q_a_;         // 实际关节位置
    Eigen::VectorXd q_dot_a_;     // 实际关节速度
    Eigen::VectorXd tau_a_;       // 实际关节力矩
    
    // 控制指令 (26维)
    Eigen::VectorXd q_d_;         // 期望关节位置
    Eigen::VectorXd q_dot_d_;     // 期望关节速度
    Eigen::VectorXd tau_d_;       // 期望关节力矩
    
    // PD控制参数 (20维)
    Eigen::VectorXd joint_kp_p_;  // 位置控制P增益
    Eigen::VectorXd joint_kd_p_;  // 位置控制D增益
    
    // 传感器数据
    Eigen::VectorXd imu_data_;    // IMU数据(13维: 3 RPY + 3 角速度 + 3 加速度 + 4 四元数)
    double time_now_;             // 当前时间戳
    
    // 配置信息
    std::string config_file_;     // 配置文件路径
    std::string model_package_;   // 模型包名
    bool pos_mode_;               // 位置控制模式标志
};
```

**接口定义**：
```cpp
class RobotInterface {
public:
    virtual void Init() = 0;  // 初始化硬件接口
    virtual void GetState(double t, RobotData &robot_data) = 0;  // 读取状态
    virtual void SetCommand(RobotData &robot_data) = 0;  // 发送控制指令
    virtual void DisableAllJoints() = 0;  // 禁用所有关节
};
```

**目录结构**：
```
x_humanoid_rl_sdk/
├── include/
│   ├── robot_FSM/
│   │   ├── RobotFSM.h
│   │   ├── FSMState.h
│   │   ├── StateStop.h
│   │   ├── StateZero.h
│   │   ├── StateMLP.h
│   │   └── BasicFunction.h
│   └── robot_interface/
│       └── RobotInterface.h
├── src/
│   ├── robot_FSM/
│   │   ├── RobotFSM.cpp
│   │   ├── StateStop.cpp
│   │   ├── StateZero.cpp
│   │   ├── StateMLP.cpp
│   │   └── BasicFunction.cpp
│   └── robot_interface/
│       └── RobotInterface.cpp
├── lib/              # 第三方库（如需要）
├── CMakeLists.txt
└── package.xml
```

---

### 3.5 sim_joy

**功能**：仿真环境的遥控与可视化工具。

**核心节点**：

#### 3.5.1 teleop_joy（遥控节点）

**输入源**：
- **手柄输入**：支持通过 `inputs` 库读取USB游戏手柄
- **键盘输入**：通过 `pynput` 库捕获键盘事件
- **控制台输入**：命令行输入控制指令
- **GUI输入**：图形界面虚拟控制器

**输出话题**：
```python
/sbus_data         (sensor_msgs::Joy)           # 通用Joy消息
/sbus_data/event   (bodyctrl_msgs::SbusData)    # 天工专用格式
```

#### 3.5.2 gui_monitor（GUI界面）

**界面元素**：
- **虚拟摇杆滑块**：X1/Y1（移动）、Y2（转向）
- **虚拟按钮**：D（ZERO）、A（MLP）、C（STOP）、H（切换模式）
- **状态显示**：实时显示当前控制指令值
- **时间戳显示**：显示最后更新时间

**使用方式**：
```bash
# 独立启动GUI
ros2 run sim_joy teleop_gui

# 或在仿真启动时自动拉起
ros2 launch mujoco_node run_simulation.launch.py
```

**目录结构**：
```
sim_joy/
├── sim_joy/
│   ├── __init__.py
│   ├── teleop_joy.py      # 遥控逻辑
│   └── gui_monitor.py     # GUI界面
├── setup.py
├── package.xml
└── README.md
```

---

### 3.6 tienkung2_pro/plus/lite

**功能**：天工系列机器人的模型资源和配置文件包（不含源码）。

**包含内容**：

#### 3.6.1 Assets（资产文件）
```
assets/
├── mjcf/
│   └── tienkung.xml        # MuJoCo场景描述文件
├── meshes/
│   ├── visual/             # 视觉网格（高精度）
│   └── collision/          # 碰撞网格（简化）
└── urdf/
    └── tienkung.urdf       # URDF机器人描述
```

#### 3.6.2 Config（配置文件）
```
config/
├── config.yaml            # 真机配置
├── config_sim.yaml        # 仿真配置
├── stand/                 # 站立策略
│   ├── policy.xml         # OpenVINO模型（IR格式）
│   ├── policy.bin         # 权重文件
│   ├── policy.onnx        # ONNX格式（可选）
│   └── policy.pt          # PyTorch格式（可选）
├── walk/                  # 行走策略
│   └── ...
└── run/                   # 跑步策略
    └── ...
```

**策略文件说明**：
- **policy.xml + policy.bin**：OpenVINO IR格式，用于生产环境
- **policy.onnx**：ONNX格式，便于跨平台验证
- **policy.pt**：PyTorch格式，用于训练和调试

---

## 4. 环境配置

### 4.1 通用环境（仿真 + 真机共用）

#### 4.1.1 系统要求

| 项目 | 要求 |
|------|------|
| **操作系统** | Ubuntu 22.04 LTS (Jammy Jellyfish) |
| **ROS版本** | ROS 2 Humble Hawksbill |
| **CPU架构** | x86_64 (推荐 Intel/AMD 多核处理器) |
| **内存** | 最低 8GB，推荐 16GB |
| **存储空间** | 至少 20GB 可用空间 |

**注意**：
- ⚠️ **不要在 conda 虚拟环境中编译和运行**，请先执行 `conda deactivate`
- 仿真环境需要支持 OpenGL 3.3+ 的显卡

#### 4.1.2 安装 ROS 2 Humble

```bash
# 1. 设置 ROS 2 源地址（使用清华镜像加速）
sudo apt install curl gnupg2
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu jammy main" | \
  sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 2. 更新软件源并安装 ROS 2 Humble 桌面版
sudo apt update
sudo apt install -y ros-humble-desktop

# 3. 设置环境变量（建议添加到 ~/.bashrc）
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc

# 4. 验证安装
ros2 --version
# 预期输出: ros2 cli version: 0.18.x
```

#### 4.1.3 安装编译工具链

```bash
# 安装 CMake、GCC 和 Git
sudo apt install -y cmake build-essential git

# 安装 C++ 核心依赖库
sudo apt install -y \
  libeigen3-dev \      # Eigen3 线性代数库
  libyaml-cpp-dev \    # YAML 配置解析
  libspdlog-dev \      # 日志库
  libfmt-dev           # 格式化库
```

#### 4.1.4 安装 ROS 2 构建依赖

```bash
# 必须安装，否则 colcon build 会报错
sudo apt install -y \
  ros-humble-eigen3-cmake-module \
  ros-humble-pluginlib \
  ros-humble-ament-cmake \
  ros-humble-ament-index-cpp

# 安装 colcon 构建工具和 rosdep
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep

# 初始化 rosdep（首次使用需要）
sudo rosdep init
rosdep update
```

#### 4.1.5 安装 OpenVINO（神经网络推理加速）

OpenVINO 可以显著降低神经网络推理延迟，**强烈推荐安装**。

```bash
# 1. 添加 Intel GPG 密钥
wget -O- https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB | \
  gpg --dearmor | sudo tee /usr/share/keyrings/intel-sw-products.gpg > /dev/null

# 2. 添加 OpenVINO APT 源
echo "deb [signed-by=/usr/share/keyrings/intel-sw-products.gpg] \
  https://apt.repos.intel.com/openvino/2023 ubuntu22 main" | \
  sudo tee /etc/apt/sources.list.d/intel-openvino-2023.list

# 3. 安装 OpenVINO
sudo apt update
sudo apt install -y openvino

# 4. 验证安装
dpkg -l | grep openvino
# 预期输出: ii  openvino  2023.x.x  ...
```

---

### 4.2 仿真环境专用配置

如需运行 MuJoCo 仿真，需要额外安装以下依赖。

#### 4.2.1 安装 MuJoCo 依赖

```bash
# 安装 OpenGL 和 GLFW 图形库
sudo apt install -y libglfw3-dev libgl1-mesa-dev

# 安装 GUI 工具依赖
sudo apt install -y python3-tk

# 安装 Python 输入库
pip3 install inputs pynput
```

**说明**：
- `libglfw3-dev`：用于 MuJoCo 图形渲染窗口
- `python3-tk`：sim_joy GUI 界面所需
- `inputs`：手柄输入支持
- `pynput`：键盘输入捕获

#### 4.2.2 验证图形环境

```bash
# 检查 OpenGL 版本
glxinfo | grep "OpenGL version"
# 预期输出: OpenGL version string: 3.3+ 或更高

# 如果没有 glxinfo，先安装
sudo apt install mesa-utils
```

---

### 4.3 真机环境专用配置

#### 4.3.1 安装真机驱动

```bash
# 安装 ROS 2 手柄驱动
sudo apt install -y ros-humble-joy
```

### 4.3.2 配置硬件访问权限（可选）

#### 仅在使用 Xbox 手柄时需要

如果你打算使用 USB 连接的 Xbox 手柄进行调试，需要配置权限：

```bash
# 将用户添加到 input 组（访问游戏手柄设备）
sudo usermod -aG input $USER

# 使权限生效（二选一）
newgrp input           # 方式1：刷新当前终端的组
# 或注销并重新登录    # 方式2：彻底生效

# 验证权限
groups  # 应该看到 input 在列表中

#### 4.3.3 配置网络

真机部署需要确保开发机与机器人工控机网络互通。

**网络拓扑**：
```
开发机 ──[以太网/WiFi]── 机器人工控机 (192.168.41.1)
```

**配置步骤**：
```bash
# 1. 测试网络连通性
ping -c 3 192.168.41.1

# 2. 配置 ROS 2 域 ID（确保与机器人在同一域）
echo "export ROS_DOMAIN_ID=42" >> ~/.bashrc
source ~/.bashrc

# 3. 配置 DDS 发现（如需跨子网通信）
export ROS_LOCALHOST_ONLY=0
```

---

## 5. 编译与安装

### 5.1 获取代码

```bash
# 方式1：从压缩包解压
unzip ros_deploy_20260131v2.0.zip
cd ros_deploy
```

### 5.2 检查依赖

```bash
# 进入工作空间
cd ~/ros_deploy

# 使用 rosdep 自动安装依赖
rosdep install --from-paths src --ignore-src -r -y

# 退出 conda 环境（重要！）
conda deactivate
```

### 5.3 编译项目

#### 5.3.1 完整编译

```bash
# 1. 加载 ROS 2 环境
source /opt/ros/humble/setup.bash

# 2. 编译所有包
colcon build --symlink-install

# 编译选项说明:
# --symlink-install: 使用符号链接，避免重复复制Python文件
# --packages-select <pkg>: 仅编译指定包
# --cmake-args -DCMAKE_BUILD_TYPE=Release: 发布版本编译（优化性能）
```

**编译时间估计**：
- 首次编译：约 1-5 分钟（取决于CPU性能）
- 增量编译：约 30 秒 - 2 分钟

#### 5.3.2 选择性编译

```bash
# 仅编译仿真相关包
colcon build --packages-select \
  bodyctrl_msgs \
  mujoco_node \
  rl_control_new \
  x_humanoid_rl_sdk \
  tienkung2_pro \
  sim_joy

# 仅编译真机相关包
colcon build --packages-select \
  bodyctrl_msgs \
  rl_control_new \
  x_humanoid_rl_sdk \
  tienkung2_pro
```

#### 5.3.3 清理编译产物

```bash
# 清理所有编译产物
rm -rf build install log

# 清理特定包
colcon build --packages-select <package_name> --cmake-clean-cache
```

### 5.4 设置环境变量

```bash
# 加载工作空间
source install/setup.bash

# 建议添加到 ~/.bashrc（仿真开发环境）
echo "source ~/ros_deploy/install/setup.bash" >> ~/.bashrc

# 验证环境
ros2 pkg list | grep tienkung2
# 预期输出: tienkung2_pro, tienkung2_plus, tienkung2_lite
```

---

## 6. 仿真使用指南

### 6.1 快速启动

#### 6.1.1 一键启动仿真

```bash
# 加载环境变量
source install/setup.bash

# 方式1：使用 launch 文件
ros2 launch mujoco_node run_simulation.launch.py

# 方式2：使用启动脚本
./run_sim.sh
```

**自动启动的模块**：
1. **MuJoCo Simulation** - 物理仿真引擎
2. **rl_control_new** - RL控制节点
3. **sim_joy GUI** - 虚拟遥控器界面

#### 6.1.2 分步启动（调试用）

```bash
# 终端1：启动仿真器
ros2 launch mujoco_node simulation.launch.py

# 终端2：启动控制器
ros2 launch rl_control_new rl.launch.py \
  model_package:=tienkung2_pro \
  config_file:=config/config_sim.yaml

# 终端3：启动 GUI 控制器
ros2 run sim_joy teleop_gui
```

### 6.2 GUI 控制界面使用

#### 6.2.1 界面布局

```
┌────────────────────────────────────────────────────────────────────┐
│               Walker-TienKong SIM GUI                              │
├────────────────────────────────────────────────────────────────────┤
│  Teleop Input (publishes /sbus_data)                               │
│                                                                    │
│┌─────┐┌─────┐┌─────┐┌─────┐┌────────────────────┐                  │
││ (Y1)││ (X1)││ (Y2)││ (X2)││  Buttons Switches  │                  │
││  ▓  ││  ▓  ││  ▓  ││  ▓  ││  ☐ A    E [mid ▼]  │ [Center Axes]    │
││  ▓  ││  ▓  ││  ▓  ││  ▓  ││  ☐ B    F [mid ▼]  │ [Release Buttons]│
││  ▓  ││  ▓  ││  ▓  ││  ▓  ││  ☐ C    G [mid ▼]  │ [Switches Mid]   │
││  ▓  ││  ▓  ││  ▓  ││  ▓  ││  ☐ D    H [mid ▼]  │                  │
│└─────┘└─────┘└─────┘└─────┘└────────────────────┘                  |
├────────────────────────────────────────────────────────────────────┤
│  Telemetry Monitor                                                 │
│  Axis 0: +0.00    Axis 1: +0.00    Axis 2: +0.00    Axis 3: +0.00  │
│  Axis 4: +0.00    Axis 5: +0.00    Axis 6: +0.00    Axis 7: +0.00  │
│  Axis 8: +0.00    Axis 9: +0.00    Axis 10: +0.00   Axis 11: +0.00 │
├────────────────────────────────────────────────────────────────────┤
│  Last joy stamp: 1769830637.063947733                              │
│  SBUS message received                                             │
│  x1: +0.00  y1: +0.00  x2: +0.00  y2: +0.00                        │
│  Buttons A-D: a:-1  b:-1  c:-1  d:-1                               │
│  Switches E-H: e:+0  f:+0  g:+0  h:+0                              │
│  Key Event new=1 old=2                                             │
└────────────────────────────────────────────────────────────────────┘
```

#### 6.2.2 控制按钮

| 按钮 | 功能 | 说明 |
|------|------|------|
| **D** | ZERO (归零) | 机器人平滑过渡到初始站立姿态 |
| **A** | MLP (启动) | 激活当前策略（站立/行走/跑步） |
| **C** | STOP (停止) | 进入阻尼保护状态，关节低刚度 |
| **H** | SWITCH (切换) | 循环切换策略模式（站立→行走→跑步） |

#### 6.2.3 控制滑块

| 滑块 | 功能 | 范围 | 说明 |
|------|------|------|------|
| **X1** | 左右平移 | [-1.0, 1.0] | 负值左移，正值右移 |
| **Y1** | 前后移动 | [-1.0, 1.0] | 负值后退，正值前进 |
| **Y2** | 原地转向 | [-1.0, 1.0] | 负值左转，正值右转 |

### 6.3 键盘控制（sim_joy 支持）

**重要**：MuJoCo 仿真窗口本身**不支持键盘控制**，但可以通过 `sim_joy` 节点使用键盘控制。

#### 使用方法

确保 `sim_joy` 节点正在运行（GUI 或独立节点）：
注意：因为GUI控制界面修改了较多机器人控制逻辑，键盘控制代码需要开发者检视修改。
```bash
# 如果只需要键盘控制，无需 GUI
ros2 run sim_joy teleop_joy
```

### 6.4 标准操作流程

#### 6.4.1 站立测试

```
1. 启动仿真
   └─ ros2 launch mujoco_node run_simulation.launch.py

2. 等待所有模块加载完成（约 5 秒）
   └─ 观察终端输出: 无报错

3. 点击 GUI 中的 [D] 按钮
   └─ 机器人从初始姿态过渡到站立预备姿态
   └─ 过渡时间: 约 2-3 秒

4. 再次点击 [D] 按钮取消归零
   └─ 退出 ZERO 状态，进入 STOP 状态

5. 点击 GUI 中的 [A] 按钮
   └─ 激活 MLP 状态，开始执行站立策略
   └─ 机器人应保持稳定站立，轻微姿态调整

6. 停止测试: 点击 [C] 按钮
   └─ 进入 STOP 状态，关节阻尼保护
```

#### 6.4.2 行走测试

```
1. 执行站立测试步骤 1-5

2. 点击 [H] 按钮切换到left（行走模式）
   └─ 终端输出: 切换信息

3. 使用滑块控制移动:
   ├─ Y1 滑块向上推: 前进
   ├─ Y1 滑块向下拉: 后退
   └─ Y2 滑块左右移动: 原地转向

4. 观察机器人步态:
   ├─ 步频: 约 1.2 Hz (config_sim.yaml: gait_cycle=0.85)
   ├─ 步长: 根据 Y1 输入动态调整
   └─ 稳定性: 观察机器人是否保持平衡

5. 停止行走: 将所有滑块回中 + 点击 [C]
```

#### 6.4.3 跑步测试

```
1. 执行站立测试步骤 1-5

2. 点击 [H] 按钮切换到right（跑步模式）
   └─ 终端输出: 切换信息

3. 使用滑块控制移动:
   ├─ Y1 滑块向上推: 前进
   ├─ Y1 滑块向下拉: 后退
   └─ Y2 滑块左右移动: 原地转向

4. 观察高动态运动:
   ├─ 步频: 约 2.0 Hz (config_sim.yaml: gait_cycle=0.5)
   ├─ 腾空相: 双脚同时离地的飞行阶段
   └─ 着地冲击: 观察关节力矩峰值

5. 停止跑步: 先将滑块回中，待机器人稳定后点击 [C]
```

### 6.5 仿真参数调整

#### 6.5.1 修改仿真配置

编辑配置文件：
```bash
vim src/tienkung2_pro/config/config_sim.yaml
```

**常用参数，强烈建议初学者不要更改**：
```yaml
# 控制频率（影响响应速度和稳定性）
dt: 0.02  # 50Hz，减小可提高精度但降低速度

# PD控制增益（影响关节刚度）
joint_kp_p: [700.0, 700.0, ...]  # P增益，增大提高刚度
joint_kd_p: [20.0, 20.0, ...]    # D增益，增大提高阻尼

# 策略选择
mlp:
  walk:
    path: "/config/walk/policy"  # 切换不同策略模型
```

**修改后重新编译**：
```bash
colcon build --packages-select tienkung2_pro --symlink-install
source install/setup.bash
```

#### 6.5.2 切换机器人模型

前提：参考deploy/src/tienkung2_pro/config构造，把强化学习训练得到的策略文件及配置信息放置到对应位置
```bash
# 启动时指定不同型号
ros2 launch mujoco_node run_simulation.launch.py \
  model_package:=tienkung2_lite  # 或 tienkung2_plus
```
### 6.6 故障处理

#### 6.6.1 仿真窗口无响应

**现象**：MuJoCo 窗口打开但画面静止。

**排查**：
```bash
# 检查进程状态
ps aux | grep mujoco_node

# 查看日志
ros2 topic echo /motor_state --once
# 如果无输出，说明仿真器未运行

# 重启仿真
pkill -9 mujoco_node
ros2 launch mujoco_node run_simulation.launch.py
```

#### 6.6.2 机器人倒地

**现象**：机器人启动后立即倒地或不受控制。

**可能原因**：
1. 未执行 ZERO 状态直接进入 MLP
2. 策略模型与配置文件不匹配
3. PD 增益设置不当

**解决**：
```bash
# 1. 按标准流程: STOP → ZERO → MLP
# 2. 检查策略文件路径
ls -la src/tienkung2_pro/config/walk/policy.*
# 3. 重置配置文件到默认值
git checkout src/tienkung2_pro/config/config_sim.yaml
```

---

## 7. 真机部署指南

### 7.1 硬件准备

#### 7.1.1 机器人硬件清单

| 组件 | 规格 | 说明 |
|------|------|------|
| **机载计算机** | x86 工控机 | IP: 192.168.41.1 |
| **运控板** | 自研电机驱动板 | CAN总线通信 |
| **电机** | 控制20个关节电机 | 支持位置、速度、力矩控制 |
| **IMU** | 9轴 | 输出姿态、角速度、加速度 |
| **遥控器** | 手柄 | SBUS协议，12通道 |
| **电源** | 48V 锂电池 | 续航约 3 小时 |

#### 7.1.2 网络连接

**连接方式1：直连（推荐调试）**
```
开发机 ──[以太网直连]── 机器人工控机 (192.168.41.1)
```

配置开发机网络：
```bash
# 配置静态 IP（与机器人同一网段）
sudo ip addr add 192.168.41.100/24 dev eth0

# 测试连通性
ping 192.168.41.1
```

**连接方式2：局域网**

```
开发机 ──[WiFi/以太网]── 路由器 ──[以太网]── 机器人工控机
```

### 7.2 软件部署

#### 7.2.1 上传代码到机器人

```bash
# 方式1：使用 rsync 同步（推荐）
rsync -avz --exclude='build' --exclude='install' --exclude='log' \
  ~/ros_deploy/ ubuntu@192.168.41.1:~/ros2ws/

# 方式2：使用 scp 打包上传
cd ~/
tar czf ros_deploy.tar.gz ros_deploy/ --exclude='build' --exclude='install'
scp ros_deploy.tar.gz ubuntu@192.168.41.1:~/
ssh ubuntu@192.168.41.1 "cd ~/ && tar xzf ros_deploy.tar.gz"
```

#### 7.2.2 远程编译

```bash
# SSH 登录到机器人
ssh ubuntu@192.168.41.1

# 在机器人上编译（首次部署）
cd ~/ros2ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-ignore mujoco_node sim_joy

# 增量编译（代码更新后）
colcon build --packages-select rl_control_new x_humanoid_rl_sdk
```

### 7.3 启动真机控制栈

#### 7.3.1 检查底层驱动

```bash
# SSH 登录到机器人
ssh ubuntu@192.168.41.1

# 方式1：关闭自启动服务（调试用）
sudo systemctl stop proc_manager.service
sudo systemctl disable proc_manager.service

# 重启机器人以应用更改
sudo reboot

# 等待重启后重新登录，手动启动底层驱动
sudo su
cd /home/ubuntu/ros2ws/ros_deploy/
source install/setup.bash
ros2 launch body_control body.launch.py
```

**验证底层驱动**：
```bash
# 新开一个终端，检查话题
ros2 topic list | grep -E "(joint_states|imu|sbus_data)"
# 预期输出:
# /joint_states
# /imu
# /sbus_data

# 查看电机状态
ros2 topic echo /joint_states --once
# 应能看到 20 个电机的位置、速度、力矩数据
```

#### 7.3.2 启动 RL 控制节点

```bash
# 在机器人上新开终端
ssh ubuntu@192.168.41.1
cd ~/ros2ws/ros_deploy
source install/setup.bash

# 方式1：使用 launch 文件
ros2 launch rl_control_new rl.launch.py config_file:="config/config.yaml" model_package:="tienkung2_pro"

# 方式2：使用启动脚本（如提供）
./run_real.sh
```

**启动日志检查**：
```
[INFO] [rl_control_new_plugin]: Loading config from package: tienkung2_pro
[INFO] [rl_control_new_plugin]: Load config file success: /path/to/config.yaml
[INFO] [rl_control_new_plugin]: OpenVINO model loaded: /path/to/policy.xml
[INFO] [rl_control_new_plugin]: Robot interface initialized
[INFO] [rl_control_new_plugin]: State machine ready, current state: STOP
```

### 7.4 手柄控制操作

#### 7.4.1 云卓手柄按键映射

```
        ┌─────────────────────────────┐
        │      云卓遥控器布局           │
        ├─────────────────────────────┤
        │   [D]          [H]           │  ← 按钮区
        │        [A]  [C]              │
        │                              │
        │  ┌──┐              ┌──┐     │
        │  │Y1│              │Y2│     │  ← 摇杆区
        │  │X1│              │  │     │
        │  └──┘              └──┘     │
        │                              │
        │        [G]                   │  ← 拨杆
        │     ┌──┴──┐                 │
        │     │ ↑│↓ │                 │
        │     └─────┘                 │
        └─────────────────────────────┘
```

| 按键/拨杆 | 功能 | 状态切换 |
|---------|------|---------|
| **D** | ZERO (归零) | 任意状态 → ZERO |
| **A + G中位** | MLP (启动) | ZERO → MLP |
| **C** | STOP (停止) | 任意状态 → STOP |
| **H** | 切换策略模式 | 在 MLP 状态内切换 Stand/Walk/Run |
| **左摇杆 Y1** | 前后移动 | 控制线速度 X |
| **左摇杆 X1** | 左右平移 | 控制线速度 Y |
| **右摇杆 Y2** | 原地转向 | 控制角速度 Yaw |

#### 7.4.2 Xbox 手柄（有线模式）

如需使用 Xbox 手柄（仅调试用），需额外启动 joy 节点：

```bash
# 在开发机或机器人上运行
ros2 run joy joy_node --ros-args --remap joy:=sbus_data

# Xbox 按键映射
# A 键 → MLP
# X 键 → ZERO
# Y 键 → STOP
# 左摇杆 → 移动控制
# 右摇杆 → 转向控制
```

**注意**：Xbox 手柄和云卓手柄**不能同时使用**，会产生指令冲突。

### 7.5 标准操作流程

#### 7.5.1 机器人启动流程

```
【启动前检查】
1. ✅ 检查电池电量 > 30%
2. ✅ 检查所有电机线缆连接牢固
3. ✅ 检查 IMU 固定螺丝
4. ✅ 确保周围 3 米内无障碍物
5. ✅ 遥控器电池充足，信号正常

【启动步骤】
1. 打开机器人电源开关
   └─ 等待工控机启动（约 30 秒）

2. SSH 登录机器人，启动底层驱动
   └─ ros2 launch body_control body.launch.py

3. 新终端启动 RL 控制栈
   └─ ros2 launch rl_control_new rl.launch.py config_file:="config/config.yaml" model_package:="tienkung2_pro"

4. 等待系统就绪（约 5 秒）
   └─ 观察日志: "State machine ready, current state: STOP"

5. 按遥控器 [D] 键进入 ZERO 状态
   └─ 机器人关节缓慢移动到站立预备姿态
   └─ 持续时间: 2-3 秒
   └─ ⚠️ 保持机器人周围清空

6. 下放机器人置地面，保持竖直状态

7. 长按 [A] 键
   └─ 进入 MLP 状态，激活站立策略
   └─ 机器人应稳定站立，轻微摆动

【行走操作】
8. [H] 拨杆向左拨动，切换到行走模式
   └─ 观察机器人步态启动

9. 缓慢推动左摇杆前进
   └─ ⚠️ 初次测试建议小幅输入（< 50%）

10. 控制转向: 右摇杆左右移动
    └─ 观察机器人原地转向

【停止流程】
11. 将所有摇杆回中（释放），长按 [A] 回到站立状态

12. 按 [C] 键进入 僵停 状态
    └─ 关节进入低刚度阻尼模式
    └─ 吊起机器人，可正常关机

```

### 7.6 安全注意事项

#### 7.6.1 操作安全

| 安全规则 | 说明 |
|---------|------|
| ⚠️ **保持安全距离** | 操作时至少保持 2 米距离 |
| ⚠️ **清空工作区域** | 机器人周围 3 米内无障碍物 |
| ⚠️ **禁止触碰运行中的机器人** | 关节力矩可达 50Nm，存在夹伤风险 |
| ⚠️ **紧急停止** | 任何异常立即按 [C] 键 + 关闭电源 |
| ⚠️ **电池管理** | 电量 < 20% 立即停止运行并充电 |
| ⚠️ **温度监控** | 电机温度 > 70°C 应停机冷却 |

#### 7.6.2 异常处理

**现象1：机器人抖动剧烈**
```
1. 立即按 [C] 键进入 STOP 状态
2. 检查 IMU 数据是否正常:
   ros2 topic echo /imu --once
3. 检查关节位置是否在合理范围:
   ros2 topic echo /motor_state --once
4. 如持续抖动，关闭电源并检查硬件
```

**现象2：机器人失去平衡**
```
1. 松开所有摇杆，按 [C] 键
2. 等待机器人倒地后关闭电源
3. 检查日志中的错误信息
4. 检查地面是否平整、摩擦力是否足够
```

**现象3：遥控器失控**
```
1. 按机器人机身急停按钮（红色蘑菇按钮）
2. 或直接关闭电源
3. 检查遥控器电量和信号强度
4. 确认 /sbus_data 话题是否正常:
   ros2 topic hz /sbus_data  # 应 > 10Hz
```

---

## 8. 配置文件说明

### 8.1 机器人配置文件

#### 8.1.1 config_sim.yaml（仿真配置）

**文件路径**：`src/tienkung2_pro/config/config_sim.yaml`

```yaml
# ==================== 基本参数 ====================
motor_num: 20        # 电机数量（不含浮动基）
actions_size: 20     # RL 动作空间维度
dt: 0.02             # 控制周期（秒），对应 50Hz

# ==================== IMU 校准 ====================
xsense_data_roll_offset: 0.0  # Roll 轴零点偏移（弧度）

# ==================== 零位配置 ====================
# 关节归零位置（弧度），20 维
zero_pos: [
  0.0, -0.5, 0.0, 1.0, -0.5, 0.0,   # 左腿: 髋横滚、髋俯仰、髋外展、膝、踝俯仰、踝横滚
  0.0, -0.5, 0.0, 1.0, -0.5, 0.0,   # 右腿: 同上
  0.0, 0.1, 0.0, -0.3,              # 左臂: 肩俯仰、肩横滚、肘、腕
  0.0, -0.1, 0.0, -0.3              # 右臂: 同上
]

# 零位微调偏移（通常为 0）
zero_pos_offset: [0.0, 0.0, ...]  # 20 维，全零表示无偏移

# ==================== 控制缩放系数 ====================
# 电机力矩缩放系数（与电机减速比相关）
ct_scale: [
  2.1, 2.1, 3.207, 2.673, 2.6, 2.6,    # 左腿
  2.1, 2.1, 3.207, 2.673, 2.6, 2.6,    # 右腿
  3.207, 3.207, 3.207, 3.207,          # 左臂
  3.207, 3.207, 3.207, 3.207           # 右臂
]

# ==================== PD 控制增益 ====================
# 位置控制 P 增益（N·m/rad）
joint_kp_p: [
  700.0, 700.0, 500.0, 700.0, 30.0, 16.8,   # 左腿（髋部高刚度，踝部低刚度）
  700.0, 700.0, 500.0, 700.0, 30.0, 16.8,   # 右腿
  60.0, 20.0, 10.0, 10.0,                   # 左臂（较低刚度）
  60.0, 20.0, 10.0, 10.0                    # 右臂
]

# 速度控制 D 增益（N·m·s/rad）
joint_kd_p: [
  20.0, 20.0, 15.0, 10.0, 1.25, 1.25,  # 左腿
  20.0, 20.0, 15.0, 10.0, 1.25, 1.25,  # 右腿
  3.0, 1.5, 1.0, 1.0,                  # 左臂
  3.0, 1.5, 1.0, 1.0                   # 右臂
]

# ==================== 手柄偏移校准 ====================
joystick:
  forward_command_offset: 0.0    # 前进指令零点偏移
  lateral_command_offset: 0.0    # 侧移指令零点偏移
  rotation_command_offset: 0.0   # 转向指令零点偏移

# ==================== 运行环境标志 ====================
simulation: true  # true: 仿真环境, false: 真机环境

# ==================== 策略模型配置 ====================
mlp:
  stand:  # 站立策略
    path: "/config/stand/policy"       # 模型文件路径（相对于包路径）
    # gait_cycle 时间相位完成一个周期后，会导致网络输出异常
    # 工程方案：设置为100000秒
    # 代码方案：站立模式禁用相位计算
    # 根本方案：重新训练策略，增强时间泛化能力
    gait_cycle: 100000                 # 步态周期（秒），1000 表示静态站立
    left_phase_ratio: 0                # 左脚相位比例
    right_phase_ratio: 0               # 右脚相位比例
    left_theta_offset: 0               # 左脚相位偏移
    right_theta_offset: 0              # 右脚相位偏移
  
  walk:  # 行走策略
    path: "/config/walk/policy"
    gait_cycle: 0.85                   # 步态周期 0.85 秒（约 1.2 Hz）
    left_phase_ratio: 0.38             # 左脚摆动相占比 38%
    right_phase_ratio: 0.38            # 右脚摆动相占比 38%
    left_theta_offset: 0.38            # 左脚初始相位 38%
    right_theta_offset: 0.88           # 右脚初始相位 88%（相位差 50%）
  
  run:  # 跑步策略
    path: "/config/run/policy"
    gait_cycle: 0.5                    # 步态周期 0.5 秒（2.0 Hz）
    left_phase_ratio: 0.5              # 左脚摆动相占比 50%
    right_phase_ratio: 0.5             # 右脚摆动相占比 50%
    left_theta_offset: 0.6             # 左脚初始相位
    right_theta_offset: 0.1            # 右脚初始相位
```

#### 8.1.2 config.yaml（真机配置）

真机配置文件与仿真配置基本相同，主要差异：

```yaml
simulation: false  # 标识为真机环境

# PD 增益可能需要调整（真机摩擦、惯性与仿真不同）
joint_kp_p: [...]  # 可能需要降低以减少震荡
joint_kd_p: [...]  # 可能需要增加以提高阻尼

# IMU 校准偏移（根据实际硬件标定）
xsense_data_roll_offset: 0.05  # 示例值
```

### 8.2 策略模型文件

#### 8.2.1 文件格式

每个策略目录包含 4 种格式的模型文件：

```
config/walk/
├── policy.xml     # OpenVINO IR 格式（生产环境）
├── policy.bin     # OpenVINO 权重文件（必须与 .xml 配套）
├── policy.onnx    # ONNX 格式（跨平台验证）
└── policy.pt      # PyTorch 格式（训练和调试）
```

**使用优先级**：
1. **OpenVINO (.xml + .bin)**：实际运行时使用，性能最优
2. **ONNX (.onnx)**：用于模型验证和转换
3. **PyTorch (.pt)**：用于训练和离线测试

#### 8.2.2 模型输入输出

**输入**（观测向量）：
```
Shape: [1, 750]
Content:
  - 历史动作序列: 15 帧 × 20 维 = 300 维
  - 关节位置: 20 维
  - 关节速度: 20 维
  - IMU 数据: 13 维 (RPY + 角速度 + 加速度 + 四元数)
  - 手柄指令: 3 维 (前后、左右、转向)
  - 相位信息: 4 维 (左右脚相位 sin/cos)
  - ... (具体维度根据训练配置)
```

**输出**（动作向量）：
```
Shape: [1, 20]
Content: 20 个关节的归一化动作值 [-1, 1]
```

**后处理**：
```cpp
// 将 RL 输出映射到关节目标位置
for (int i = 0; i < 20; i++) {
    q_d[i] = zero_pos[i] + action[i] * ct_scale[i];
}
```

### 8.3 MJCF 场景文件

**文件路径**：`src/tienkung2_pro/assets/mjcf/tienkung.xml`

MJCF (MuJoCo XML) 文件定义了机器人的物理模型和仿真场景。

**主要内容**：
```xml
<mujoco model="tienkung">
  <!-- 编译选项 -->
  <compiler angle="radian" meshdir="../../meshes/visual" autolimits="true"/>
  
  <!-- 物理引擎选项 -->
  <option timestep="0.002" iterations="50" solver="Newton" gravity="0 0 -9.81"/>
  
  <!-- 视觉资源 -->
  <asset>
    <mesh name="torso" file="torso.stl"/>
    <mesh name="left_hip" file="left_hip.stl"/>
    ...
  </asset>
  
  <!-- 机器人结构树 -->
  <worldbody>
    <body name="base_link" pos="0 0 0.9">  <!-- 浮动基座 -->
      <freejoint/>  <!-- 6 自由度浮动关节 -->
      <inertial pos="0 0 0" mass="5.0" diaginertia="0.1 0.1 0.1"/>
      <geom type="mesh" mesh="torso"/>
      
      <!-- 左腿 -->
      <body name="left_hip_yaw" pos="0 0.1 0">
        <joint name="left_hip_yaw" type="hinge" axis="0 0 1" 
               range="-0.5 0.5" damping="1.0"/>
        <geom type="mesh" mesh="left_hip"/>
        
        <body name="left_hip_roll" pos="0 0 -0.05">
          <joint name="left_hip_roll" type="hinge" axis="1 0 0"/>
          ...
        </body>
      </body>
      
      <!-- 右腿、左臂、右臂 -->
      ...
    </body>
    
    <!-- 地面 -->
    <geom name="floor" type="plane" size="10 10 0.1" rgba="0.8 0.8 0.8 1"/>
  </worldbody>
  
  <!-- 执行器 -->
  <actuator>
    <motor name="left_hip_yaw_motor" joint="left_hip_yaw" 
           gear="100" ctrllimited="true" ctrlrange="-50 50"/>
    ...
  </actuator>
  
  <!-- 传感器 -->
  <sensor>
    <framequat name="imu_quat" objtype="site" objname="imu_site"/>
    <gyro name="imu_gyro" site="imu_site"/>
    <accelerometer name="imu_acc" site="imu_site"/>
  </sensor>
</mujoco>
```

**关键参数说明**：

| 参数 | 说明 | 影响 |
|------|------|------|
| `timestep` | 仿真时间步长 | 越小越精确，但计算量越大 |
| `iterations` | 求解器迭代次数 | 影响接触求解精度 |
| `solver` | 求解器类型 | Newton（精确）, CG（快速） |
| `gear` | 电机减速比 | 影响力矩输出能力 |
| `damping` | 关节阻尼系数 | 影响关节摩擦和稳定性 |

---

## 9. 开发指南

### 9.1 添加新的策略模型

#### 9.1.1 准备模型文件

```bash
# 1. 训练完成后导出 ONNX 模型
# 假设训练脚本输出: my_policy.onnx

# 2. 转换为 OpenVINO IR 格式
mo --input_model my_policy.onnx \
   --output_dir ./my_policy \
   --input_shape [1,750] \
   --data_type FP32

# 输出文件:
# ./my_policy/my_policy.xml
# ./my_policy/my_policy.bin

# 3. 重命名为标准名称
mv ./my_policy/my_policy.xml ./my_policy/policy.xml
mv ./my_policy/my_policy.bin ./my_policy/policy.bin
```

#### 9.1.2 集成到配置

```bash
# 1. 创建策略目录
mkdir -p src/tienkung2_pro/config/my_gait

# 2. 复制模型文件
cp policy.xml policy.bin src/tienkung2_pro/config/my_gait/

# 3. 编辑配置文件
vim src/tienkung2_pro/config/config_sim.yaml
```

添加新策略配置：
```yaml
mlp:
  my_gait:  # 新增策略名称
    path: "/config/my_gait/policy"
    gait_cycle: 0.7           # 根据训练参数调整
    left_phase_ratio: 0.4
    right_phase_ratio: 0.4
    left_theta_offset: 0.4
    right_theta_offset: 0.9
```

#### 9.1.3 修改策略切换逻辑

编辑 `src/x_humanoid_rl_sdk/src/robot_FSM/StateMLP.cpp`：

```cpp
// 在策略枚举中添加新策略
enum class PolicyType {
    STAND,
    WALK,
    RUN,
    MY_GAIT  // 新增
};

// 在 SwitchPolicy() 函数中添加切换逻辑
void StateMLP::SwitchPolicy() {
    switch (current_policy_) {
        case PolicyType::STAND:
            current_policy_ = PolicyType::WALK;
            break;
        case PolicyType::WALK:
            current_policy_ = PolicyType::RUN;
            break;
        case PolicyType::RUN:
            current_policy_ = PolicyType::MY_GAIT;  // 新增
            break;
        case PolicyType::MY_GAIT:
            current_policy_ = PolicyType::STAND;
            break;
    }
    LoadPolicy(current_policy_);
}
```

#### 9.1.4 重新编译测试

```bash
colcon build --packages-select x_humanoid_rl_sdk tienkung2_pro
source install/setup.bash
ros2 launch mujoco_node run_simulation.launch.py

# 测试策略切换: 连续按 [H] 键
```

### 9.2 自定义机器人模型

#### 9.2.1 创建新模型包

```bash
# 1. 复制现有模型包
cd src/
cp -r tienkung2_pro tienkung2_custom

# 2. 修改包名
vim tienkung2_custom/package.xml
# 修改: <name>tienkung2_custom</name>

vim tienkung2_custom/CMakeLists.txt
# 修改: project(tienkung2_custom)
```

#### 9.2.2 修改 MJCF 模型

```bash
# 编辑机器人模型文件
vim src/tienkung2_custom/assets/mjcf/tienkung.xml
```

**常见修改**：

1. **调整关节数量**：
```xml
<!-- 添加新关节 -->
<body name="new_joint" pos="0 0 0.1">
  <joint name="new_joint_motor" type="hinge" axis="0 0 1" 
         range="-1.57 1.57" damping="0.5"/>
  <geom type="mesh" mesh="new_part"/>
</body>
```

2. **修改惯性参数**：
```xml
<inertial pos="0 0 0" mass="2.5" diaginertia="0.01 0.01 0.02"/>
```

3. **更换网格模型**：
```xml
<asset>
  <mesh name="custom_mesh" file="custom_part.stl"/>
</asset>
<geom type="mesh" mesh="custom_mesh"/>
```

#### 9.2.3 更新配置文件

```bash
vim src/tienkung2_custom/config/config_sim.yaml
```

根据新模型调整参数：
```yaml
motor_num: 22  # 如果增加了 2 个关节
actions_size: 22

zero_pos: [...]  # 22 维
joint_kp_p: [...]  # 22 维
joint_kd_p: [...]  # 22 维
```

#### 9.2.4 重新训练策略

新模型需要重新训练 RL 策略（观测和动作维度已变化）：

```bash
# 使用你的 RL 训练框架（如 Isaac Gym, MuJoCo MJX）
# 训练完成后导出模型到 config/walk/policy.xml
```

### 9.3 扩展传感器接口

#### 9.3.1 添加力传感器

**修改 MJCF**：
```xml
<sensor>
  <!-- 左脚力传感器 -->
  <force name="left_foot_force" site="left_foot_site"/>
  <torque name="left_foot_torque" site="left_foot_site"/>
</sensor>
```

**修改 RobotInterface**：
```cpp
// include/robot_interface/RobotInterface.h
struct RobotData {
    // 新增力传感器数据
    Eigen::VectorXd foot_force_;  // 6 维: 左脚 xyz + 右脚 xyz
    Eigen::VectorXd foot_torque_; // 6 维
};

// src/robot_interface/RobotInterface.cpp
void SimInterface::GetState(double t, RobotData &robot_data) {
    // 读取 MuJoCo 传感器数据
    int force_sensor_id = mj_name2id(model_, mjOBJ_SENSOR, "left_foot_force");
    for (int i = 0; i < 3; i++) {
        robot_data.foot_force_(i) = data_->sensordata[force_sensor_id + i];
    }
}
```

#### 9.3.2 添加视觉传感器（相机）

**修改 MJCF**：
```xml
<worldbody>
  <body name="head">
    <camera name="head_camera" pos="0 0 0.1" quat="1 0 0 0" 
            fovy="60" resolution="640 480"/>
  </body>
</worldbody>
```

**创建图像发布节点**：
```cpp
// src/mujoco_node/src/camera_publisher.cpp
class CameraPublisher : public rclcpp::Node {
public:
    CameraPublisher() : Node("camera_publisher") {
        publisher_ = this->create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", 10);
        
        // 创建 OpenGL 离屏渲染上下文
        mjr_makeContext(model_, &context_, 200);
    }
    
    void PublishImage() {
        // 渲染相机图像
        mjrRect viewport = {0, 0, 640, 480};
        mjr_render(viewport, &scene_, &context_);
        
        // 读取像素数据
        unsigned char* rgb = new unsigned char[640 * 480 * 3];
        mjr_readPixels(rgb, nullptr, viewport, &context_);
        
        // 转换为 ROS 消息并发布
        auto msg = sensor_msgs::msg::Image();
        msg.width = 640;
        msg.height = 480;
        msg.encoding = "rgb8";
        msg.data.assign(rgb, rgb + 640 * 480 * 3);
        publisher_->publish(msg);
        
        delete[] rgb;
    }
};
```

### 9.4 优化控制性能

#### 9.4.1 降低推理延迟

**方法1：使用 FP16 模型**（需硬件支持）
```bash
# 转换模型为 FP16
mo --input_model policy.onnx \
   --output_dir ./policy_fp16 \
   --input_shape [1,750] \
   --data_type FP16  # 半精度浮点

# 修改配置文件指向 FP16 模型
mlp:
  walk:
    path: "/config/walk_fp16/policy"
```

**方法2：量化为 INT8**（精度略降）
```bash
# 需要校准数据集
pot --input-model policy.xml \
    --output-dir ./policy_int8 \
    --data-source calibration_data.npy
```

**方法3：启用 OpenVINO 缓存**
```cpp
// src/x_humanoid_rl_sdk/src/robot_FSM/StateMLP.cpp
ov::Core core;
core.set_property(ov::cache_dir("/tmp/ov_cache"));  // 启用模型缓存
```

#### 9.4.2 调整控制频率

**降低频率（提高稳定性）**：
```yaml
# config_sim.yaml
dt: 0.025  # 从 50Hz (0.02) 降低到 40Hz (0.025)
```

**提高频率（降低延迟）**：
```yaml
dt: 0.01  # 提高到 100Hz
# 注意: 需确保策略训练时使用相同频率
```

**修改 MuJoCo 仿真频率**（与控制频率解耦）：
```xml
<!-- tienkung.xml -->
<option timestep="0.001" .../>  <!-- 1kHz 仿真，控制仍为 50Hz -->
```

---

## 10. 故障排查

### 10.1 编译错误

#### 10.1.1 找不到 Eigen3

**错误信息**：
```
CMake Error: Could not find Eigen3
```

**解决方法**：
```bash
# 安装 Eigen3
sudo apt install libeigen3-dev

# 如果仍失败，手动指定路径
export Eigen3_DIR=/usr/share/eigen3/cmake
colcon build
```

#### 10.1.2 找不到 bodyctrl_msgs

**错误信息**：
```
CMake Error: Could not find package 'bodyctrl_msgs'
```

**解决方法**：
```bash
# 先编译 bodyctrl_msgs
colcon build --packages-select bodyctrl_msgs
source install/setup.bash

# 再编译其他包
colcon build
```

#### 10.1.3 OpenVINO 链接错误

**错误信息**：
```
undefined reference to `ov::Core::Core()'
```

**解决方法**：
```bash
# 检查 OpenVINO 是否正确安装
dpkg -l | grep openvino

# 如果未安装，参考 4.1.5 节安装
# 如果已安装但仍报错，检查 CMakeLists.txt:
find_package(OpenVINO REQUIRED)
target_link_libraries(${PROJECT_NAME} openvino::runtime)
```

### 10.2 运行时错误

#### 10.2.1 找不到策略模型文件

**错误信息**：
```
[ERROR] Failed to load policy model: /path/to/policy.xml
```

**排查步骤**：
```bash
# 1. 检查文件是否存在
ls -la install/tienkung2_pro/share/tienkung2_pro/config/walk/

# 2. 检查路径配置
cat install/tienkung2_pro/share/tienkung2_pro/config/config_sim.yaml | grep path

# 3. 如果文件不存在，重新编译
colcon build --packages-select tienkung2_pro --symlink-install
```

#### 10.2.2 IMU 数据异常

**现象**：机器人倒地或姿态错误。

**排查**：
```bash
# 查看 IMU 数据
ros2 topic echo /imu

# 检查欧拉角是否合理（单位：弧度）
euler:
  roll: 0.05   # 应接近 0（站立时）
  pitch: -0.02
  yaw: 1.57

# 如果数据全零或异常，检查：
# 1. 仿真环境：MJCF 文件中是否定义了 IMU 传感器
# 2. 真机环境：IMU 驱动是否正常启动
```

#### 10.2.3 电机不响应

**现象**：发布了控制指令但机器人不动。

**排查**：
```bash
# 1. 检查状态机状态
ros2 topic echo /robot_state
# 确认是否在 MLP 状态

# 2. 检查控制指令是否发布
ros2 topic hz /motor_ctrl
# 应显示 50Hz 左右

# 3. 检查电机状态订阅
ros2 topic hz /motor_state
# 仿真环境应显示 50Hz，真机环境应显示 > 100Hz

# 4. 真机环境检查硬件连接
ros2 service call /motor_init bodyctrl_msgs/srv/MotorInit
# 应返回识别到的电机数量
```

### 10.3 性能问题

#### 10.3.1 仿真运行缓慢

**现象**：仿真窗口卡顿，帧率 < 10 FPS。

**优化方法**：

1. **降低视觉质量**：
```xml
<!-- tienkung.xml -->
<visual>
  <quality shadowsize="512" offsamples="1"/>  <!-- 降低阴影质量 -->
</visual>
```

2. **简化碰撞网格**：
```xml
<geom type="box" size="0.1 0.05 0.2"/>  <!-- 用简单几何体替代复杂网格 -->
```

3. **减少仿真精度**（牺牲物理精度）：
```xml
<option timestep="0.005" iterations="20" solver="CG"/>
```

#### 10.3.2 控制延迟过高

**现象**：从手柄输入到机器人响应延迟 > 200ms。

**优化方法**：

1. **检查网络延迟**（真机环境）：
```bash
ping -c 10 192.168.41.1
# RTT 应 < 5ms
```

2. **检查 CPU 占用**：
```bash
top -p $(pgrep -f rl_control_new)
# CPU 占用应 < 80%
```

3. **启用实时优先级**：
```bash
sudo chrt -f 99 ros2 launch rl_control_new rl.launch.py
```

4. **减少日志输出**：
```cpp
// RLControlNewPlugin.cpp
// 注释掉频繁的日志输出
// RCLCPP_INFO(this->get_logger(), "Control command: ...");
```

---

## 11. 附录

### 11.1 ROS 2 话题列表

#### 11.1.1 仿真环境话题

| 话题名称 | 消息类型 | 频率 | 方向 | 说明 |
|---------|---------|------|------|------|
| `/motor_state` | `bodyctrl_msgs/MotorStatusMsg` | 50Hz | Pub | 电机状态（位置、速度、力矩） |
| `/imu` | `bodyctrl_msgs/Imu` | 50Hz | Pub | IMU数据（姿态、角速度、加速度） |
| `/motor_ctrl` | `bodyctrl_msgs/CmdMotorCtrl` | 50Hz | Sub | 电机控制指令（PD控制） |
| `/sbus_data` | `sensor_msgs/Joy` | 20Hz | Sub | 手柄输入数据 |
| `/sbus_data/event` | `bodyctrl_msgs/SbusData` | 20Hz | Pub | 天工专用手柄格式 |

#### 11.1.2 真机环境话题

| 话题名称 | 消息类型 | 频率 | 方向 | 说明 |
|---------|---------|------|------|------|
| `/motor_state` | `bodyctrl_msgs/MotorStatusMsg` | 200Hz | Pub | 真实电机反馈 |
| `/imu` | `bodyctrl_msgs/Imu` | 200Hz | Pub | Xsens IMU 数据 |
| `/motor_ctrl` | `bodyctrl_msgs/CmdMotorCtrl` | 50Hz | Sub | 控制指令 |
| `/sbus_data` | `sensor_msgs/Joy` | 20Hz | Pub | 云卓手柄接收器输出 |
| `/power_status` | `bodyctrl_msgs/PowerStatus` | 1Hz | Pub | 电池状态 |

### 11.2 常用命令速查

#### 11.2.1 编译相关

```bash
# 完整编译
colcon build --symlink-install

# 仅编译特定包
colcon build --packages-select rl_control_new

# 编译并显示详细输出
colcon build --event-handlers console_direct+

# 清理编译产物
rm -rf build install log

# 仅清理特定包
colcon build --packages-select <pkg> --cmake-clean-cache
```

#### 11.2.2 调试相关

```bash
# 查看话题列表
ros2 topic list

# 查看话题频率
ros2 topic hz /motor_state

# 查看话题内容
ros2 topic echo /imu --once

# 查看节点列表
ros2 node list

# 查看节点信息
ros2 node info /rl_control_new_plugin

# 记录数据包
ros2 bag record -a -o my_bag

# 回放数据包
ros2 bag play my_bag
```

#### 11.2.3 网络配置

```bash
# 检查 ROS 2 域 ID
echo $ROS_DOMAIN_ID

# 设置域 ID
export ROS_DOMAIN_ID=42

# 允许跨子网通信
export ROS_LOCALHOST_ONLY=0

# 查看节点发现情况
ros2 daemon stop && ros2 daemon start
ros2 doctor
```

### 11.3 关节命名规范

#### 11.3.1 腿部关节（12个）

| 序号 | 关节名称 | 英文名称 | 活动范围 (rad) |
|------|---------|---------|---------------|
| 0 | 左髋横滚 | left_hip_roll | [-0.5, 0.5] |
| 1 | 左髋俯仰 | left_hip_pitch | [-1.57, 1.57] |
| 2 | 左髋外展 | left_hip_yaw | [-0.5, 0.5] |
| 3 | 左膝 | left_knee | [0, 2.5] |
| 4 | 左踝俯仰 | left_ankle_pitch | [-1.0, 1.0] |
| 5 | 左踝横滚 | left_ankle_roll | [-0.5, 0.5] |
| 6-11 | 右腿关节 | right_* | 同左侧 |

#### 11.3.2 臂部关节（8个）

| 序号 | 关节名称 | 英文名称 | 活动范围 (rad) |
|------|---------|---------|---------------|
| 12 | 左肩俯仰 | left_shoulder_pitch | [-1.57, 1.57] |
| 13 | 左肩横滚 | left_shoulder_roll | [-0.5, 0.5] |
| 14 | 左肘 | left_elbow | [0, 2.0] |
| 15 | 左腕 | left_wrist | [-1.0, 1.0] |
| 16-19 | 右臂关节 | right_* | 同左侧 |

### 11.4 参考资料

#### 11.4.1 官方文档

- [ROS 2 Humble 官方文档](https://docs.ros.org/en/humble/)
- [MuJoCo 官方文档](https://mujoco.readthedocs.io/)
- [OpenVINO 工具包](https://docs.openvino.ai/)

#### 11.4.2 相关论文

- **Learning Agile and Dynamic Motor Skills for Legged Robots** (RSS 2019)
- **Learning Quadrupedal Locomotion over Challenging Terrain** (Science Robotics 2020)
- **DeepWalk: Learning to Walk in the Wild** (ICRA 2022)

#### 11.4.3 开源项目

- [Isaac Gym](https://github.com/NVIDIA-Omniverse/IsaacGymEnvs) - NVIDIA GPU加速仿真
- [MuJoCo MJX](https://github.com/google-deepmind/mujoco) - MuJoCo JAX 后端
- [Legged Gym](https://github.com/leggedrobotics/legged_gym) - ETH Zurich 腿部机器人训练框架

---

**文档版本**: v2.0.6  
**生成日期**: 2026-02-04  
**适用版本**: ros_deploy_20260202v2.0.6

---

<div align="center">
  <b>🚀 开始您的人形机器人强化学习之旅!</b>
  <br><br>
  Made with ❤️ by ECBG Humanoid Team
</div>