# TienKung-Lab v3.0.1 README

**版本**: v3.0.1  
**更新日期**: 2026-08-07  

[![IsaacSim](https://img.shields.io/badge/IsaacSim-4.5.0-silver.svg)](https://docs.omniverse.nvidia.com/isaacsim/latest/overview.html)
[![Isaac Lab](https://img.shields.io/badge/IsaacLab-2.1.0-silver)](https://isaac-sim.github.io/IsaacLab)
[![RSL_RL](https://img.shields.io/badge/RSL_RL-2.3.1-silver)](https://github.com/leggedrobotics/rsl_rl)
[![Python](https://img.shields.io/badge/python-3.10-blue.svg)](https://docs.python.org/3/whatsnew/3.10.html)
[![Linux](https://img.shields.io/badge/platform-linux--64-orange.svg)](https://releases.ubuntu.com/22.04/)
[![License](https://img.shields.io/badge/license-BSD--3-yellow.svg)](https://opensource.org/licenses/BSD-3-Clause)

---

## 🚀 项目简介

**TienKung-Lab** 是一个基于强化学习的全尺寸人形机器人运动控制框架,专为天工行者(Walker-TienKung)系列机器人设计。该框架结合了 **AMP(Adversarial Motion Priors)** 模仿学习与 **周期性步态奖励**,实现了自然、稳定、高效的行走和奔跑行为。

### ✨ 核心特性

- ✅ **自然运动模仿**: 基于 AMP 算法,从人类运动数据中学习自然步态
- ✅ **鲁棒控制**: 通过大规模并行仿真和领域随机化,提升真机部署性能
- ✅ **模块化设计**: 清晰的代码架构,易于扩展和定制
- ✅ **跨仿真验证**: 支持 Sim2Sim(MuJoCo)和 Sim2Real 部署
- ✅ **站走一体**: 行走策略在零速度指令下可保持静止站立，不再原地踏步
- ✅ **三款机型**: 支持天工行者(Lite)、天工无界(Plus)、天工无疆(Pro)
- ✅ **版本兼容**: 同时支持 IsaacSim 4.5.0/IsaacLab 2.1.0 和 IsaacSim 5.1.0/IsaacLab 2.3.0

### 🎯 应用场景

| 场景             | 说明                                   |
| ---------------- | -------------------------------------- |
| **步态训练**     | 行走、奔跑等多种运动模式         |
| **模仿学习研究** | 从人类运动数据学习机器人控制策略       |
| **真机部署**     | 已在真实天工机器人上成功验证行走、奔跑 |
| **教学科研**     | 适合高校强化学习与机器人课程实践       |

---

## 📊 运动效果展示

| v2.1.2：零速度指令下原地踏步 | v3.0.1：零速度指令下静止站立 |
| --- | --- |
| ![旧版行走策略原地踏步](../TienKung-Lab/docs/walk_marktime_mujoco.gif) | ![新版站走一体策略静止站立](../TienKung-Lab/docs/walk_stand_mujoco.gif) |

---

## 🛠️ 系统要求

### 推荐配置

| 项目         | 要求                                   |
| ------------ | -------------------------------------- |
| **操作系统** | Ubuntu 22.04 LTS                       |
| **GPU**      | NVIDIA RTX 30系列及以上,显存16G及以上  |
| **内存**     | 16GB+                                  |
| **磁盘**     | 512GB+ SSD                             |

---

## 📦 版本支持

**TienKung-Lab v3.0.1** 支持两种环境配置:

**配置1 (推荐)**:
- IsaacSim 4.5.0
- IsaacLab 2.1.0
- Python 3.10
- RSL-RL 2.3.1

**配置2 (最新)**:
- IsaacSim 5.1.0
- IsaacLab 2.3.0
- Python 3.11
- RSL-RL 2.3.1

代码包含自动兼容层,无需手动修改即可在两种配置下运行。
安装流程见 UserGuide.md文件内安装部分。
---

## 📚 文档资源

| 文档                                 | 内容                                                | 适用对象         |
| ------------------------------------ | --------------------------------------------------- | ---------------- |
| **[UserGuide.md](UserGuide.md)**     | 完整操作手册:安装、训练、测试、Sim2Sim、运动重定向  | 所有用户         |
| **[DeveloperGuide.md](DeveloperGuide.md)** | 深度技术文档:架构设计、代码解析、算法原理    | 开发者、研究人员 |
| **[官方 README](https://github.com/Open-X-Humanoid/TienKung-Lab)** | 项目概览和快速链接                          | 所有用户         |

---

## 🏗️ 核心模块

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

## 🎓 算法原理

### AMP-PPO 算法

TienKung-Lab 使用 **AMP (Adversarial Motion Priors)** 结合 **PPO (Proximal Policy Optimization)** 进行训练:

```
┌─────────────────┐
│  人类运动数据    │ (AMASS / OMOMO)
└────────┬────────┘
         │ GMR 重定向
         ▼
┌─────────────────┐
│  专家轨迹数据    │ [关节位置、速度、末端位置]
└────────┬────────┘
         │
         ▼
┌─────────────────────────────────┐
│       AMP-PPO 训练流程           │
│                                 │
│  1. 策略收集经验 (PPO)           │
│  2. 判别器评估运动质量 (AMP)     │
│  3. 总奖励 = 任务奖励 + AMP奖励  │
│  4. 更新策略和判别器             │
└─────────────────────────────────┘
         │
         ▼
┌─────────────────┐
│  自然步态策略    │ → 真机部署
└─────────────────┘
```

---

## ⚙️ 可用任务

TienKung-Lab 提供 **7种预配置任务**，其中walk、run、stand可训练，其他4个需自行验证:

| 任务名称            | 说明                 | 地形类型     | 传感器  |
| ------------------- | -------------------- | ------------ | ------- |
| `walk`              | 站走一体           | 崎岖    | 无      |
| `run`               | 奔跑                 | 砾石    | 无      |
| `stand`             | 站立保持             | 砾石    | 无      |
| `walk_robust`       | 鲁棒行走(强随机化)   | 砾石    | 无      |
| `stairs_down`       | 下楼梯               | 楼梯         | 无      |
| `walk_with_sensor`  | 带传感器行走         | 砾石         | Lidar+Camera |
| `run_with_sensor`   | 带传感器奔跑         | 砾石         | Lidar+Camera |

**使用示例**:
```bash
python legged_lab/scripts/train.py --robot=pro --task=walk --headless --num_envs=1024
python legged_lab/scripts/train.py --robot=lite --task=run --headless --num_envs=2048
python legged_lab/scripts/train.py --robot=plus --task=stand --headless --num_envs=4096

#最全的训练示例
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=walk \
    --headless \
    --logger=tensorboard \
    --num_envs=2048 \
    --resume=True \
    --load_run=加载文件夹 \
    --checkpoint=模型文件 
```

---

## 🤖 真机部署

TienKung-Lab 的walk、run、stand策略已在真实天工行者机器人上成功部署验证。

**部署仓库**: [Deploy_Tienkung](https://github.com/Open-X-Humanoid/Deploy_Tienkung.git)

**安全提示**: 真机测试存在风险,请确保仔细查看《机器人运控框架免责声明.pdf》文档，并:
- 已购买意外保险
- 急停按钮正常工作
- 在安全环境中测试

---

## 📈 监控训练

### 启动 TensorBoard

```bash
tensorboard --logdir=logs/walk
```

访问 `http://localhost:6006` 查看训练曲线。

### 关键指标

在测试过程中,可以从 TensorBoard 或日志中观察以下指标:

| 核心指标             | 说明             | 期望值            |
| ------------------ | ---------------- | -------------------- |
| **Mean Episode Length** | 回合持续时间步数 | > 800             |
| **Mean Reward**      | 平均奖励      | 曲线与Mean Episode Length同构 |
| **Value Function Loss** | 价值函数损失    | 大幅上升后稳定下降    |

---

## 多GPU训练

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

---

## 📄 许可证

本项目采用 [BSD-3-Clause License](https://opensource.org/licenses/BSD-3-Clause) 开源。

---

## 📌 引用

如果您在研究中使用了 TienKung-Lab,请引用:

```bibtex
@software{tienkung_lab_2026,
  title={TienKung-Lab: Reinforcement Learning Framework for Humanoid Robots},
  author={Open-X-Humanoid Team},
  year={2026},
  url={https://github.com/Open-X-Humanoid/TienKung-Lab}
}
```

---

<div align="center">
  <b>🚀 开始您的人形机器人强化学习之旅!</b>
  <br><br>
  Made with ❤️ by Loong
</div>
