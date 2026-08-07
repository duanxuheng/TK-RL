# TienKung-Lab v3.0.1 用户操作手册

**版本**: v3.0.1  
**更新日期**: 2026-08-07  
**适用框架**: 
1. 【IsaacSim 4.5.0 + IsaacLab 2.1.0 + Python 3.10 + RSL-RL 2.3.1】
2. 【IsaacSim 5.1.0 + IsaacLab 2.3.0 + Python 3.11 + RSL-RL 2.3.1】  
**适配机型**: 天工行者(Lite)、天工无界(Plus)及天工无疆(Pro)

---

## 📖 目录

1. [项目简介](#1-项目简介)
2. [系统要求](#2-系统要求)
3. [环境安装](#3-环境安装)
4. [快速开始](#4-快速开始)
5. [训练指南](#5-训练指南)
6. [测试与评估](#6-测试与评估)
7. [Sim2Sim验证](#7-sim2sim验证)
8. [运动重定向](#8-运动重定向)
9. [常见问题](#9-常见问题)
10. [参考资源](#10-参考资源)

---

## 1. 项目简介

### 1.1 项目概述

**TienKung-Lab** 是一个基于强化学习的全尺寸人形机器人运动控制系统,专为天工行者(TienKung)系列人形机器人设计。该框架将 **AMP(Adversarial Motion Priors)风格奖励** 与 **周期性步态奖励** 相结合,实现了自然、稳定且高效的行走和奔跑行为。

**核心特性**:

- ✅ 基于 IsaacLab 2.1.0/2.3.0 构建的模块化架构
- ✅ 支持 AMP 专家数据驱动的模仿学习
- ✅ 支持 Sim2Sim 跨仿真器验证(MuJoCo)
- ✅ 支持站走一体控制，行走策略在零速度指令下保持静止站立
- ✅ 已在真实天工行者机器人上成功部署验证
- ✅ 支持三款机型: Lite(行者)、Plus(无界)、Pro(无疆)
- ✅ **内置版本兼容层**: 自动适配 IsaacLab 2.1.0 和 2.3.0

**应用场景**:

- 人形机器人步态训练
- 自然运动模仿学习研究
- 强化学习与模仿学习结合研究
- Sim2Real 真机部署验证

---

## 2. 系统要求

### 2.1 硬件要求

| 配置类型     | 最低要求                               | 推荐配置                      |
| ------------ | -------------------------------------- | ----------------------------- |
| **操作系统** | Ubuntu 22.04 LTS                       | Ubuntu 22.04 LTS              |
| **系统架构** | x86_64                                 | x86_64                        |
| **GPU**      | NVIDIA RTX 30系列及以上,显存16G及以上  | NVIDIA RTX 3090 / 4090 (24GB) |
| **显存**     | 16GB                                   | 24GB 或更高                   |
| **内存**     | 16GB                                   | 32GB 或更高                   |
| **磁盘空间** | 512GB                                  | 1TB SSD                       |
| **CPU**      | Intel i5 / AMD Ryzen 5                 | Intel i7 / AMD Ryzen 7 以上   |

**说明**:

- 训练大规模并行环境(如 4096 个环境)需要高性能 GPU
- 推荐使用 RTX 30 系列或更新的 GPU,支持更快的物理仿真
- 强烈建议在整个过程中都使用VPN以提高使用过程中下载速度

### 2.2 软件依赖

| 软件              | 版本要求 | 说明                        |
| ----------------- | -------- | --------------------------- |
| **NVIDIA Driver** | ≥ 535.x  | 支持 CUDA 12.x              |
| **CUDA**          | 12.1+    | 由 Isaac Sim 安装           |
| **Python**        | 3.10/3.11| 由 Isaac Lab 环境提供       |
| **Isaac Sim**     | 4.5.0/5.1.0 | NVIDIA Omniverse 物理仿真器 |
| **Isaac Lab**     | 2.1.0/2.3.0 | Isaac Sim 的机器人学习扩展  |
| **PyTorch**       | 2.x      | 由 Isaac Lab 依赖安装       |

---

## 3. 环境安装

### 3.1 安装基础软件

#### 3.1.1 安装CUDA
建议正确安装最新Nvidia驱动后,使用 `nvidia-smi` 查看驱动配套的CUDA版本,在 https://developer.nvidia.com/cuda-toolkit-archive 中选择对应的CUDA Toolkit下载。这里以12.8版本CUDA为例。

```bash
cd ~/GTM/soft
wget https://developer.download.nvidia.com/compute/cuda/12.8.0/local_installers/cuda_12.8.0_570.86.10_linux.run
sudo sh cuda_12.8.0_570.86.10_linux.run

# 设置环境变量 ~/.bashrc
echo 'export PATH=/usr/local/cuda/bin:$PATH' >> ~/.bashrc
echo 'export LD_LIBRARY_PATH=/usr/local/cuda/lib64:$LD_LIBRARY_PATH' >> ~/.bashrc
# 立即生效
source ~/.bashrc
```

#### 3.1.2 安装Conda
安装miniconda,一直选择yes完成安装。

```bash
cd ~/GTM/soft
wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh
bash ./Miniconda3-latest-Linux-x86_64.sh
```

安装完毕后检查 `.bashrc` 文件内有无设置conda环境变量。
```bash
cat ~/.bashrc
```

#### 3.1.3 安装 IsaacSim

##### IsaacSim 4.5.0 (推荐)
安装isaacsim 4.5.0。下载并解压软件包后,创建env_isaacsim环境,进入env_isaacsim环境后安装。  
参考链接: https://docs.isaacsim.omniverse.nvidia.com/4.5.0/installation/install_workstation.html

```bash
mkdir ~/GTM/soft/isaacsimdir
cd ~/GTM/soft/isaacsimdir
wget https://download.isaacsim.omniverse.nvidia.com/isaac-sim-standalone-4.5.0-linux-x86_64.zip
unzip "isaac-sim-standalone-4.5.0-linux-x86_64.zip" -d ~/GTM/soft/isaacsimdir
conda create -n env_isaacsim python=3.10
conda activate env_isaacsim
./python.sh -m pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128
./post_install.sh
./isaac-sim.selector.sh
conda deactivate
```

##### IsaacSim 5.1.0 (最新版)
安装isaacsim 5.1.0。下载并解压软件包后,创建env_isaacsim环境,进入env_isaacsim环境后安装。  
参考链接: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_workstation.html

```bash
mkdir ~/GTM/soft/isaacsimdir
cd ~/GTM/soft/isaacsimdir
wget https://download.isaacsim.omniverse.nvidia.com/isaac-sim-standalone-5.1.0-linux-x86_64.zip
unzip "isaac-sim-standalone-5.1.0-linux-x86_64.zip" -d ~/GTM/soft/isaacsimdir
conda create -n env_isaacsim python=3.11
conda activate env_isaacsim
./python.sh -m pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128
./post_install.sh
./isaac-sim.selector.sh
conda deactivate
```

#### 3.1.4 安装 IsaacLab

##### IsaacLab 2.1.0 (推荐)
安装IsaacLab 2.1.0。下载并解压软件包后,创建env_isaaclab环境,进入env_isaaclab环境后安装。  
参考链接: https://isaac-sim.github.io/IsaacLab/release/2.1.0/source/setup/installation/binaries_installation.html

```bash
sudo apt install git
mkdir ~/GTM/soft/isaaclabdir
cd ~/GTM/soft/isaaclabdir
wget https://github.com/isaac-sim/IsaacLab/archive/refs/heads/release/2.1.0.zip
unzip "2.1.0.zip" -d ~/GTM/soft/isaaclabdir
cd IsaacLab-release-2.1.0
ln -s ~/GTM/soft/isaacsimdir ~/GTM/soft/isaaclabdir/IsaacLab-release-2.1.0/_isaac_sim
~/GTM/soft/isaaclabdir/IsaacLab-release-2.1.0/isaaclab.sh --conda env_isaaclab
conda activate env_isaaclab
sudo apt install cmake build-essential
~/GTM/soft/isaaclabdir/IsaacLab-release-2.1.0/isaaclab.sh --install
conda deactivate
```

**对于Nvidia 50系列GPU**,请使用最新的PyTorch nightly版本，注意链接中的cu128要与自己的CUDA配套:
```bash
~/GTM/soft/isaaclabdir/IsaacLab-release-2.1.0/isaaclab.sh -p -m pip install --upgrade --pre torch --index-url https://download.pytorch.org/whl/nightly/cu128
```

##### IsaacLab 2.3.0 (最新版)
安装IsaacLab 2.3.0。下载并解压软件包后,创建env_isaaclab环境,进入env_isaaclab环境后安装。  
参考链接: https://isaac-sim.github.io/IsaacLab/release/2.3.0/source/setup/installation/binaries_installation.html

```bash
sudo apt install git
mkdir ~/GTM/soft/isaaclabdir
cd ~/GTM/soft/isaaclabdir
wget https://github.com/isaac-sim/IsaacLab/archive/refs/heads/release/2.3.0.zip
unzip "2.3.0.zip" -d ~/GTM/soft/isaaclabdir
cd IsaacLab-release-2.3.0
ln -s ~/GTM/soft/isaacsimdir ~/GTM/soft/isaaclabdir/IsaacLab-release-2.3.0/_isaac_sim
~/GTM/soft/isaaclabdir/IsaacLab-release-2.3.0/isaaclab.sh --conda env_isaaclab
conda activate env_isaaclab
sudo apt install cmake build-essential
~/GTM/soft/isaaclabdir/IsaacLab-release-2.3.0/isaaclab.sh --install
conda deactivate
```

**如果遇到 rl_games 安装问题**,需要手动安装:
```bash
conda activate env_isaaclab
mkdir ~/GTM/soft/isaaclabdir/isaaclab-deps
cd ~/GTM/soft/isaaclabdir/isaaclab-deps
wget https://github.com/isaac-sim/rl_games/archive/refs/heads/master.zip -O rl_games.zip
unzip rl_games.zip
cd rl_games-master
# 修改 pyproject.toml: python = "<3.11,>=3.7.1" 改为 ">=3.7.1"
pip install -e . --no-deps
export RL_GAMES_PATH=~/GTM/soft/isaaclabdir/isaaclab-deps/rl_games-master
cd ~/GTM/soft/isaaclabdir/IsaacLab-release-2.3.0
./isaaclab.sh --install
```
**对于Nvidia 50系列GPU**,请使用最新的PyTorch nightly版本，注意链接中的cu128要与自己的CUDA配套:
```bash
~/GTM/soft/isaaclabdir/IsaacLab-release-2.1.0/isaaclab.sh -p -m pip install --upgrade --pre torch --index-url https://download.pytorch.org/whl/nightly/cu128
```

### 3.2 步态训练及部署

**安装 TienKung-Lab**

**⚠️ 重要说明**:
- TienKung-Lab 必须安装在 `IsaacLab` 目录之外
- 不要放在 `IsaacLab/source/extensions/` 中
- TienKung-Lab 作为独立扩展项目存在

#### 3.2.1 解压代码
```bash
cd ~/GTM/soft/
unzip TienKung-Lab.zip
```

#### 3.2.2 安装环境
**注意事项**:
- ① 安装与CUDA配套的pytorch版本。例如可以到 https://mirrors.nju.edu.cn/pytorch/whl/ 查看对应版本，然后更新到对应pip指令中。注意链接中的【cu128】要与自己的CUDA版本配套。
- ② 后续命令都需要进入 `conda activate env_isaaclab` 环境才能正常运行

```bash
conda activate env_isaaclab
cd ~/GTM/soft/TienKung-Lab
pip install -e .
pip install -U --index-url https://mirrors.nju.edu.cn/pytorch/whl/cu128/ torchvision==0.22.0 torch==2.7.0
pip uninstall -y rsl-rl-lib || true
cd ~/GTM/soft/TienKung-Lab/rsl_rl
pip install -e .
pip install onnxscript
```

#### 3.2.3 验证安装

```bash
# 返回 TienKung-Lab 目录
cd ~/GTM/soft/TienKung-Lab

# 运行测试训练(64 个环境,无界面模式)
python legged_lab/scripts/train.py --robot=pro --task=walk --headless --logger=tensorboard --num_envs=64
```

**预期结果**:

- 看到训练开始的日志输出
- TensorBoard 日志写入 `logs/walk/` 目录
- 如果出现错误,请参考 [常见问题](#9-常见问题) 部分

---

## 4. 快速开始

### 4.1 可视化专家动作

在训练之前,您可以先可视化预定义的专家动作数据,了解机器人的运动模式。

#### 4.1.1 行走动作可视化

```bash
cd ~/GTM/soft/TienKung-Lab

# 可视化行走动作(1 个环境)
python legged_lab/scripts/play_amp_animation.py --task=walk --num_envs=1
```

**操作说明**:

- 运行后会打开 Isaac Sim 窗口
- 机器人将按照预设的行走专家数据进行动作回放
- 专家数据位于 `legged_lab/envs/tienkung/datasets/motion_visualization/walk.txt`

#### 4.1.2 奔跑动作可视化

```bash
# 可视化奔跑动作
python legged_lab/scripts/play_amp_animation.py --task=run --num_envs=1
```

#### 4.1.3 带传感器的可视化

```bash
# 可视化行走(带光线投射传感器)
python legged_lab/scripts/play_amp_animation.py --task=walk_with_sensor --num_envs=1

# 可视化奔跑(带光线投射传感器)
python legged_lab/scripts/play_amp_animation.py --task=run_with_sensor --num_envs=1
```

**传感器说明**:

- 带 `_with_sensor` 后缀的任务会显示光线投射传感器的可视化
- 传感器用于感知环境障碍物,支持避障行为。此类型未经验证调试。

### 4.2 选择机器人型号

TienKung-Lab 支持三款天工行者机器人型号:

| 机型         | 参数名称 | 说明             |
| ------------ | -------- | ---------------- |
| **天工行者** | `lite`   | 泛娱乐展示版本   |
| **天工无界** | `plus`   | 导览迎宾版本     |
| **天工无疆** | `pro`    | 具身操作版本     |

**使用方法**:

```bash
# 使用天工行者(Lite)
python legged_lab/scripts/train.py --robot=lite --task=walk --headless --logger=tensorboard --num_envs=2048

# 使用天工无界(Plus)
python legged_lab/scripts/train.py --robot=plus --task=walk --headless --logger=tensorboard --num_envs=2048

# 使用天工无疆(Pro)
python legged_lab/scripts/train.py --robot=pro --task=walk --headless --logger=tensorboard --num_envs=2048
```

**说明**:
- 不同机型的 URDF 模型位于 `legged_lab/assets/tienkung2_{lite|plus|pro}/`
- 每个机型都包含完整的 meshes/urdf/usd/mjcf 文件

---

## 5. 训练指南

### 5.1 可用任务列表

TienKung-Lab 提供 **7种预配置任务**，其中walk、run、stand可训练，其他4个需自行验证:

| 任务名称            | 说明                 | 地形类型     | 传感器  |
| ------------------- | -------------------- | ------------ | ------- |
| `walk`              | 站走一体           | 崎岖    | 无      |
| `run`               | 奔跑                 | 平面    | 无      |
| `stand`             | 站立保持             | 平面    | 无      |
| `walk_robust`       | 鲁棒行走(强随机化)   | 平面    | 无      |
| `stairs_down`       | 下楼梯               | 楼梯         | 无      |
| `walk_with_sensor`  | 带传感器行走         | 砾石         | Lidar+Camera |
| `run_with_sensor`   | 带传感器奔跑         | 砾石         | Lidar+Camera |

**任务特点说明**:

- **walk**: 站走一体任务，支持运动与零速度指令下的静止站立
- **run**: 奔跑任务,速度更快,需要更强的平衡控制
- **stand**: 站立保持任务,训练静态平衡能力
- **walk_robust**: 行走任务的增强版,包含更多领域随机化,提升鲁棒性
- **stairs_down**: 下楼梯任务,训练复杂地形适应能力
- **walk_with_sensor**: 带 Lidar 和深度相机的行走,用于避障研究(实验性)
- **run_with_sensor**: 带传感器的奔跑(实验性)

### 5.2 基础训练

#### 5.2.1 训练行走策略

```bash
cd ~/GTM/soft/TienKung-Lab

# 使用 4096 个并行环境训练行走策略(无界面模式)
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=walk \
    --headless \
    --logger=tensorboard \
    --num_envs=4096
```

**参数说明**:

- `--robot=pro`: 机器人设定为pro(天工无疆)
- `--task=walk`: 训练行走任务
- `--headless`: 无界面模式(提升训练速度)
- `--logger=tensorboard`: 使用 TensorBoard 记录日志
- `--num_envs=4096`: 并行环境数量(根据 GPU 显存调整)

#### 5.2.2 训练奔跑策略

```bash
# 训练奔跑策略
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=run \
    --headless \
    --logger=tensorboard \
    --num_envs=4096
```

#### 5.2.3 训练站立策略

```bash
# 训练站立策略
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=stand \
    --headless \
    --logger=tensorboard \
    --num_envs=4096
```

**站立任务说明**:
- 目标: 训练机器人保持静止站立的能力
- 步态参数: `gait_air_ratio` 设为 0.0(双脚始终着地)
- 奖励: 侧重于最小化速度和保持直立姿态

#### 5.2.4 训练鲁棒行走策略

```bash
# 训练鲁棒行走策略(增强领域随机化)
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=walk_robust \
    --headless \
    --logger=tensorboard \
    --num_envs=4096
```

**鲁棒行走特点**:
- 更强的领域随机化(质量、摩擦力、初始状态)
- 更好的 Sim2Real 迁移性能
- 训练时间可能稍长

#### 5.2.5 训练下楼梯策略

```bash
# 训练下楼梯策略
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=stairs_down \
    --headless \
    --logger=tensorboard \
    --num_envs=4096
```

**下楼梯任务说明**:
- 使用楼梯地形生成器
- 需要精确的脚步控制
- 适合研究复杂地形适应

### 5.3 训练参数调整

#### 5.3.1 调整环境数量

根据您的 GPU 使用率及显存大小选择合适的环境数量:

```bash
# 在一个终端中,使用 2048 个环境
python legged_lab/scripts/train.py --robot=pro --task=walk --num_envs=2048 --headless
```

```bash
# 在另一个终端中查看GPU使用率及显存使用率,调整num_envs数量,直到使用率无法再提升而报错
nvidia-smi -l 1
```

#### 5.3.2 设置随机种子

```bash
# 设置随机种子为 42(保证可复现性)
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=walk \
    --seed=42 \
    --num_envs=4096 \
    --headless
```

#### 5.3.3 有界面训练(调试用)

```bash
# 带 GUI 界面训练(观察训练过程,速度较慢)
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=walk \
    --num_envs=256
```

**说明**:

- 去掉 `--headless` 参数会启动图形界面
- 适合调试和观察训练过程,但会显著降低训练速度
- 建议使用较少的环境数(64-256)

### 5.4 多GPU训练

如果您有多张 GPU,可以使用分布式训练加速:

```bash
# 使用多节点多GPU
torchrun --standalone --nnodes=1 --nproc_per_node=2 \
    legged_lab/scripts/train.py \
    --task=run \
    --logger=tensorboard \
    --num_envs=1024 \
    --headless \
    --robot=pro \
    --distributed
```

**说明**:

- 使用 `--distributed` 参数启用多 GPU 训练
- 环境会自动在多个 GPU 上分配
- 需要确保所有 GPU 具有足够的显存

### 5.5 监控训练过程

#### 5.5.1 使用 TensorBoard

```bash
# 在新终端中启动 TensorBoard
cd ~/GTM/soft/TienKung-Lab
tensorboard --logdir=logs/walk
```

然后在浏览器中访问 `http://localhost:6006` 查看:

- 奖励曲线
- Episode 长度
- 策略损失
- 值函数损失
- AMP 判别器损失

#### 5.5.2 训练日志位置

训练日志保存在以下目录:

```
logs/
├── walk/                          # 任务名称
│   ├── 2026-02-06_10-30-45/      # 时间戳
│   │   ├── model_100.pt          # 模型检查点(每 100 次迭代保存)
│   │   ├── ...
│   │   ├── model_15000.pt
│   │   └── events.out.tfevents.xxx  # TensorBoard 日志
```

### 5.6 训练时长估算

以下是典型训练任务的时间估算(RTX 4090 GPU):
| 任务   | 环境数 | 训练迭代    |  预计时间  |  效果  |
| ------ | ------ | ------ | ------ | ------ |
| walk  | 10000  | 2,000   | 2.5 小时   | 基本能走 |
| run   | 10000  | 2,000   | 2.5 小时   | 基本能跑 |

**建议**:

- 可以先用少量迭代(如 100)测试配置是否正确
- 然后再进行完整训练

---

## 6. 测试与评估

### 6.1 运行训练好的策略

训练完成后,可以使用 `play.py` 脚本加载训练好的策略并在仿真中运行。

#### 6.1.1 基础测试

```bash
cd ~/GTM/soft/TienKung-Lab

# 测试最新训练的行走策略(1 个环境,有界面)
python legged_lab/scripts/play.py --robot=pro --task=walk --num_envs=1
```

**说明**:

- 默认加载最新的训练检查点(从 `logs/walk/` 目录)
- 会自动导出策略为 JIT 和 ONNX 格式(保存在 `exported/` 目录)
- 行走策略默认从 `0.0 m/s` 开始；按方向键 `↑`/`↓` 可以 `0.2 m/s` 为步长增减前进速度

#### 6.1.2 多环境并行测试

```bash
# 同时运行 50 个环境(观察策略的稳定性)
python legged_lab/scripts/play.py --robot=pro --task=walk --num_envs=50
```

**用途**:

- 观察策略在多个环境中的表现
- 评估策略的鲁棒性和成功率

#### 6.1.3 测试其他任务策略

```bash
# 测试奔跑策略
python legged_lab/scripts/play.py --robot=pro --task=run --num_envs=1

# 测试站立策略
python legged_lab/scripts/play.py --robot=pro --task=stand --num_envs=1

```

### 6.2 加载指定检查点

#### 6.2.1 加载指定运行的模型

```bash
# 加载特定时间戳的运行结果
python legged_lab/scripts/play.py \
    --robot=pro \
    --task=walk \
    --load_run=2026-02-06_10-30-45 \
    --num_envs=1
```

#### 6.2.2 加载指定迭代的模型

```bash
# 加载第 10000 次迭代的检查点
python legged_lab/scripts/play.py \
    --robot=pro \
    --task=walk \
    --load_run=2026-02-06_10-30-45 \
    --checkpoint=model_10000 \
    --num_envs=1
```

**说明**:

- `--load_run`: 指定训练运行的时间戳目录
- `--checkpoint`: 指定检查点文件名

### 6.3 导出策略文件

运行 `play.py` 脚本时,策略会自动导出为以下格式:

```
logs/walk/2026-02-06_10-30-45/exported/
├── policy.pt         # TorchScript (JIT) 格式
└── policy.onnx       # ONNX 格式
```

**用途**:

- **policy.pt**: 用于 Sim2Sim(MuJoCo)和真机部署
- **policy.onnx**: 用于跨平台推理和硬件加速

### 6.4 性能评估指标

在测试过程中,可以从 TensorBoard 或日志中观察以下指标:

| 核心指标             | 说明             | 期望值            |
| ------------------ | ---------------- | -------------------- |
| **Mean Episode Length** | 回合持续时间步数 | > 800             |
| **Mean Reward**      | 平均奖励      | 曲线与Mean Episode Length同构 |
| **Value Function Loss** | 价值函数损失    | 大幅上升后稳定下降    |
---

## 7. Sim2Sim验证

### 7.1 什么是 Sim2Sim

**Sim2Sim** 是指将在一个仿真器(Isaac Sim)中训练的策略,迁移到另一个仿真器(MuJoCo)中进行验证。这可以:

- 验证策略的跨平台迁移能力
- 测试策略对不同物理引擎的适应性
- 作为 Sim2Real(仿真到真机)的前置验证步骤

### 7.2 使用预训练策略

项目提供了预训练的策略文件,位于 `Exported_policy/` 目录:

```
Exported_policy/
├── walk.pt         # 原行走策略
├── walk_stand.pt   # v3.0.1 站走一体策略
├── run.pt          # 奔跑策略（如果发布包包含）
└── ...
```

#### 7.2.1 测试行走策略

```bash
cd ~/GTM/soft/TienKung-Lab

# 在 MuJoCo 中运行预训练的行走策略(100 秒)
python legged_lab/scripts/sim2sim.py \
    --task walk \
    --policy Exported_policy/walk_stand.pt \
    --duration 100
```

**预期结果**:

- 打开 MuJoCo 可视化窗口
- 机器人初始保持静止站立，调高前进速度后开始行走
- 可以按下扰动按键测试鲁棒性

**v2.1.2 与 v3.0.1 效果对比**:

| v2.1.2：零速度指令下原地踏步 | v3.0.1：零速度指令下静止站立 |
| --- | --- |
| ![旧版行走策略原地踏步](../TienKung-Lab/docs/walk_marktime_mujoco.gif) | ![新版站走一体策略静止站立](../TienKung-Lab/docs/walk_stand_mujoco.gif) |

#### 7.2.2 测试奔跑策略

```bash
# 在 MuJoCo 中运行预训练的奔跑策略
python legged_lab/scripts/sim2sim.py \
    --task run \
    --policy Exported_policy/run.pt \
    --duration 100
```

### 7.3 使用自己训练的策略

```bash
# 使用自己训练的策略进行 Sim2Sim
python legged_lab/scripts/sim2sim.py \
    --task walk \
    --policy logs/walk/2026-02-06_10-30-45/exported/policy.pt \
    --duration 100
```

**说明**:

- 需要先运行 `play.py` 导出策略文件
- 或直接使用训练过程中自动保存的模型检查点

### 7.4 Sim2Sim 交互控制

在 MuJoCo 窗口中,您可以依据界面左上角提示调整机器人的前进速度或重置仿真:

| 按键          | 功能                     |
| ------------- | ------------------------ |
| **↑**         | 前进速度增加 `0.2 m/s` |
| **↓**         | 前进速度减少 `0.2 m/s` |
| **Backspace** | 重置机器人和速度指令   |

扰动按键及当前指令速度会显示在 MuJoCo 窗口的提示面板中。

### 7.5 Sim2Sim 注意事项

1. **物理参数差异**:

   - Isaac Sim 使用 PhysX 引擎
   - MuJoCo 使用自己的物理引擎
   - 可能存在接触力、摩擦力等差异

2. **领域随机化的重要性**:

   - 训练时使用领域随机化可以提升 Sim2Sim 的成功率
   - `walk_robust` 任务已经包含了更多的随机化

3. **调试建议**:

   - 如果在 MuJoCo 中表现不佳,检查关节限位、PD 增益等参数
   - 查看 `sim2sim.py` 中的 `SimToSimCfg` 配置类

---

## 8. 运动重定向介绍

**运动重定向(Motion Retargeting)** 是指将人类运动数据(如 SMPLX 模型)转换为机器人关节轨迹的过程。这使得机器人可以模仿真实人类的自然运动。

**数据流程**:

```
AMASS/OMOMO 数据集 (SMPLX) 
    ↓
GMR 重定向工具
    ↓
机器人关节数据 (.pkl)
    ↓
TienKung-Lab 数据转换
    ↓
专家数据 (.txt) → AMP 训练
```

**现有专家数据**:

TienKung-Lab 已包含处理好的专家数据:

| 文件                                                      |  用途           |
| --------------------------------------------------------- | -------------- |
| `legged_lab/envs/tienkung/datasets/motion_amp_expert/walk.txt` |  行走AMP训练    |
| `legged_lab/envs/tienkung/datasets/motion_amp_expert/run.txt`  |  奔跑AMP训练    |
| `legged_lab/envs/tienkung/datasets/motion_visualization/walk.txt` |  行走动作可视化 |
| `legged_lab/envs/tienkung/datasets/motion_visualization/run.txt` |  奔跑动作可视化 |

**自定义专家数据**:

如需创建自定义专家数据,请参考:
- GMR 重定向工具: https://github.com/YanjieZe/GMR
- 数据转换脚本: `legged_lab/scripts/gmr_data_conversion.py`

---

## 9. 常见问题

### 9.1 安装问题

#### Q1: Isaac Lab 安装失败

**问题**: 运行 `./isaaclab.sh --install` 时出错

**解决方案**:

1. 确保 NVIDIA 驱动版本 ≥ 535.x
2. 检查 CUDA 版本是否与驱动兼容
3. 确保网络连接正常(或使用代理)
4. 查看官方 [Troubleshooting 页面](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html#troubleshooting)

#### Q2: TienKung-Lab 导入错误

**问题**: `ModuleNotFoundError: No module named 'legged_lab'`

**解决方案**:

```bash
# 确保在正确的 conda 环境中
conda activate env_isaaclab

# 重新安装 TienKung-Lab
cd ~/GTM/soft/TienKung-Lab
pip install -e .

# 重新安装 RSL-RL
cd ~/GTM/soft/TienKung-Lab/rsl_rl
pip install -e .
```

#### Q3: Isaac Lab 版本兼容性

**问题**: 代码在 IsaacLab 2.3.0 上运行出错

**解决方案**:

TienKung-Lab v3.0.1 已包含自动兼容层:

```python
# 代码会自动检测并适配API变更
try:
    from isaaclab.utils.math import quat_apply
except ImportError:
    from isaaclab.utils.math import quat_rotate as quat_apply
```

无需手动修改代码,如仍有问题请检查:
1. 是否正确安装了依赖
2. Python版本是否匹配(2.1.0用3.10, 2.3.0用3.11)

### 9.2 训练问题

#### Q4: 显存不足(CUDA Out of Memory)

**问题**: 训练时报错 `CUDA out of memory`

**解决方案**:

1. 减少并行环境数量:
   ```bash
   python legged_lab/scripts/train.py --robot=pro --task=walk --num_envs=1024 --headless
   ```
2. 使用较小的机器人模型(Lite)
3. 降低观测历史长度(修改配置文件)

#### Q5: 训练速度慢

**问题**: 训练速度远低于预期

**解决方案**:

1. 使用 `--headless` 模式(无界面)
2. 检查 GPU 利用率(使用 `nvidia-smi`)
3. 确保使用正确的 CUDA 设备
4. 增加并行环境数量以提高 GPU 利用率

#### Q6: 训练不收敛

**问题**: 奖励曲线不增长或机器人摔倒

**解决方案**:

1. 检查专家数据是否正确加载
2. 尝试调整学习率(修改配置文件)
3. 增加训练迭代次数
4. 检查奖励权重是否合理
5. 对于新任务,可以从预训练权重开始微调

### 9.3 测试问题

#### Q7: play.py 找不到检查点

**问题**: `FileNotFoundError: No checkpoint found`

**解决方案**:

```bash
# 手动指定训练运行目录
python legged_lab/scripts/play.py \
    --robot=pro \
    --task=walk \
    --load_run=2026-02-06_10-30-45 \
    --checkpoint=model_10000 \
    --num_envs=1
```

或检查 `logs/walk/` 目录是否存在训练日志。

#### Q8: Sim2Sim 表现差

**问题**: 策略在 MuJoCo 中表现不佳

**解决方案**:

使用AI进行策略分析及推荐。

---

## 10. 参考资源

### 10.1 官方文档

- **TienKung-Lab GitHub**: [https://github.com/Open-X-Humanoid/TienKung-Lab](https://github.com/Open-X-Humanoid/TienKung-Lab)
- **Isaac Lab 文档**: [https://isaac-sim.github.io/IsaacLab](https://isaac-sim.github.io/IsaacLab)
- **Isaac Sim 文档**: [https://docs.omniverse.nvidia.com/isaacsim](https://docs.omniverse.nvidia.com/isaacsim)
- **RSL-RL GitHub**: [https://github.com/leggedrobotics/rsl_rl](https://github.com/leggedrobotics/rsl_rl)

### 10.2 相关项目

- **Deploy_Tienkung**: [真机部署仓库](https://github.com/Open-X-Humanoid/Deploy_Tienkung.git)
- **GMR**: [通用运动重定向](https://github.com/YanjieZe/GMR)
- **Humanoid-Gym**: [人形机器人强化学习框架](https://github.com/roboterax/humanoid-gym)
- **AMP for Hardware**: [AMP 硬件实现](https://github.com/Alescontrela/AMP_for_hardware)

### 10.3 学术论文

- **AMP**: *Learning Robust Locomotion from Motion Priors* (Peng et al., SIGGRAPH 2021)
- **PPO**: *Proximal Policy Optimization* (Schulman et al., 2017)
- **Isaac Sim**: *Orbit: A Unified Simulation Framework for Interactive Robot Learning* (Mittal et al., 2023)

### 10.4 社区支持

- **微信交流群**: 请扫描项目 README 中的二维码加入
- **GitHub Issues**: [报告问题或请求功能](https://github.com/Open-X-Humanoid/TienKung-Lab/issues)

---

## 附录 A: 目录结构
```
TienKung-Lab/
│
├── legged_lab/                          # 主框架包 
│   ├── envs/                            # 环境定义
│   │   ├── base/                        # 基础环境类
│   │   │   ├── base_env.py              # BaseEnv(环境抽象)
│   │   │   └── base_config.py           # BaseEnvConfig(配置基类)
│   │   └── tienkung/                    # 天工机器人环境
│   │       ├── tienkung_env.py          # TienKungEnv(核心环境)
│   │       ├── walk_cfg.py              # 行走配置
│   │       ├── run_cfg.py               # 跑步配置
│   │       ├── stand_cfg.py             # 站立配置
│   │       ├── walk_with_sensor_cfg.py  # 带传感器行走，未测试
│   │       ├── run_with_sensor_cfg.py   # 带传感器跑步，未测试
│   │       ├── stairs_down_cfg.py       # 下楼梯配置，未测试
│   │       ├── walk_robust_cfg.py       # 鲁棒行走配置，未测试
│   │       └── datasets/                # 专家数据集
│   │           ├── motion_visualization/   # 可视化数据
│   │           │   ├── walk.txt         # 行走可视化
│   │           │   └── run.txt          # 跑步可视化
│   │           └── motion_amp_expert/   # AMP训练专家数据
│   │               ├── walk.txt         # 行走专家轨迹
│   │               └── run.txt          # 跑步专家轨迹
│   │
│   ├── mdp/                             # MDP组件
│   │   └── rewards.py                   # 奖励函数库
│   │
│   ├── assets/                          # 机器人模型
│   │   ├── tienkung2_lite/              # Lite版本
│   │   │   ├── tienkung.py              # 模型配置
│   │   │   ├── meshes/                  # 网格文件
│   │   │   ├── urdf/                    # URDF源文件
│   │   │   ├── usd/                     # USD文件(IsaacSim)
│   │   │   └── mjcf/                    # MuJoCo格式(Sim2Sim)
│   │   ├── tienkung2_plus/              # Plus版本
│   │   └── tienkung2_pro/               # Pro版本
│   │
│   ├── sensors/                         # 传感器模块，未测试
│   │   ├── camera/                      # 深度相机
│   │   │   ├── camera.py
│   │   │   ├── tiled_camera.py
│   │   │   └── camera_cfgs/
│   │   │       ├── d455_depth_config.py # D455深度相机
│   │   │       └── luxonis_oak_d_config.py
│   │   └── lidar/                       # 激光雷达
│   │       └── lidat_cfg.py
│   │
│   ├── terrains/                        # 地形生成
│   │   ├── terrain_generator_cfg.py     # 地形生成器
│   │   │   ├── GRAVEL_TERRAINS_CFG      # 砾石地形
│   │   │   └── ROUGH_TERRAINS_CFG       # 崎岖地形
│   │   └── ray_caster.py                # 射线投射
│   │
│   ├── scripts/                         # 执行脚本
│   │   ├── train.py                     # 训练脚本
│   │   ├── play.py                      # 推理脚本
│   │   ├── sim2sim.py                   # MuJoCo验证
│   │   ├── play_amp_animation.py        # 动画回放
│   │   └── gmr_data_conversion.py       # GMR数据转换
│   │
│   └── utils/                           # 工具函数
│       ├── task_registry.py             # 任务注册
│       └── cli_args.py                  # 命令行参数
│
└── rsl_rl/                              # RSL-RL 强化学习库
    ├── algorithms/                      # 算法实现
    │   ├── ppo.py                       # PPO算法
    │   ├── amp_ppo.py                   # AMP-PPO算法(核心)
    │   └── distillation.py              # 知识蒸馏
    ├── modules/                         # 神经网络模块
    │   ├── actor_critic.py              # Actor-Critic网络
    │   ├── discriminator.py             # AMP判别器网络
    │   └── rnd.py                       # RND模块
    ├── storage/                         # 数据存储
    │   ├── rollout_storage.py           # 经验回放
    │   └── replay_buffer.py             # AMP数据缓冲区
    ├── runners/                         # 训练管理
    │   ├── on_policy_runner.py          # PPO训练器
    │   └── amp_on_policy_runner.py      # AMP训练器
    └── utils/                           # 工具函数
        ├── motion_loader.py             # 运动数据加载器
        └── motion_loader_for_display.py # 可视化加载器
```

---

## 附录 B: 奖励函数列表

TienKung-Lab 在 `legged_lab/mdp/rewards.py` 中实现了以下奖励与步态辅助函数:

### 速度跟踪奖励
1. `track_lin_vel_xy_yaw_frame_exp` - 线速度跟踪(指数型)
2. `track_ang_vel_z_world_exp` - 角速度跟踪(指数型)
3. `recovery_tracking_lin_vel_xy_yaw_frame_exp` - 恢复线速度跟踪
4. `recovery_tracking_ang_vel_z_world_exp` - 恢复角速度跟踪

### 平衡与姿态奖励
5. `lin_vel_z_l2` - Z轴线速度惩罚
6. `lin_vel_y_l2` - Y轴线速度惩罚
7. `ang_vel_xy_l2` - XY平面角速度惩罚
8. `flat_orientation_l2` - 平面姿态惩罚
9. `body_orientation_l2` - 身体姿态惩罚

### 关节与动作奖励
10. `joint_pos_limits` - 关节位置限位惩罚
11. `joint_acc_l2` - 关节加速度惩罚
12. `joint_deviation_l1` - 关节偏差惩罚(L1)
13. `action_rate_l2` - 动作变化率惩罚
14. `ankle_action` - 踝关节动作惩罚
15. `ankle_torque` - 踝关节力矩惩罚
16. `hip_roll_action` - 髋滚转动作惩罚
17. `hip_yaw_action` - 髋偏航动作惩罚

### 接触与步态奖励
18. `undesired_contacts` - 非期望接触惩罚
19. `feet_slide` - 脚部滑动惩罚
20. `feet_stumble` - 脚部绊倒惩罚
21. `feet_air_time_positive_biped` - 双足腾空时间奖励
22. `feet_too_near_humanoid` - 双脚过近惩罚
23. `feet_y_distance` - 双脚Y轴距离惩罚
24. `body_force` - 身体接触力惩罚

### 步态周期奖励
25. `gait_feet_frc_perio` - 步态脚部力周期奖励
26. `gait_feet_spd_perio` - 步态脚部速度周期奖励
27. `gait_feet_frc_support_perio` - 步态支撑力周期奖励

### 其他奖励
28. `energy` - 能量消耗惩罚
29. `is_terminated` - 终止惩罚
30. `fly` - 腾空检测
31. `survival_reward` - 存活奖励

### v3.0.1 新增的静止站立奖励

32. `alive_reward` - 未提前终止奖励
33. `body_ang_vel_xy_l2` - 躯干 XY 平面角速度惩罚
34. `hip_roll_vel` - 髋滚转关节速度惩罚
35. `stand_still` - 静止站立关节偏差惩罚
36. `stand_still_exp` - 默认站立姿态指数奖励
37. `stand_still_vel` - 静止站立关节速度惩罚
38. `stand_still_feet_motion_penalty` - 静止站立脚部运动惩罚
39. `stand_still_double_support` - 静止站立双脚支撑奖励

每个奖励函数都可以在任务配置文件中灵活组合和调整权重。

---

<div align="center">
  <b>🚀 开始您的人形机器人强化学习之旅!</b>
  <br><br>
  Made with ❤️ by Loong
</div>
