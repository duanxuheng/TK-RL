# TienKung-Lab v3.0.1 开发者深度指南

**版本**: v3.0.1  
**更新日期**: 2026-08-07  
**适用框架**:  
1. IsaacSim 4.5.0 + IsaacLab 2.1.0 + Python 3.10 + RSL-RL 2.3.1  
2. IsaacSim 5.1.0 + IsaacLab 2.3.0 + Python 3.11 + RSL-RL 2.3.1

---

## 📖 目录

### 第一部分:架构总览
1. [项目架构设计](#1-项目架构设计)
2. [核心技术栈](#2-核心技术栈)
3. [代码组织结构](#3-代码组织结构)
4. [版本兼容性设计](#4-版本兼容性设计)

### 第二部分:环境系统
5. [TienKungEnv 环境类详解](#5-tienkungenv-环境类详解)
6. [观测空间设计](#6-观测空间设计)
7. [动作空间与控制](#7-动作空间与控制)
8. [状态管理与重置机制](#8-状态管理与重置机制)

### 第三部分:奖励系统
9. [奖励函数库完整解析](#9-奖励函数库完整解析)
10. [AMP 风格奖励机制](#10-amp-风格奖励机制)
11. [步态周期奖励](#11-步态周期奖励)

### 第四部分:AMP-PPO 算法
12. [AMP-PPO 算法原理](#12-amp-ppo-算法原理)
13. [判别器网络实现](#13-判别器网络实现)
14. [专家数据系统](#14-专家数据系统)
15. [训练流程详解](#15-训练流程详解)

### 第五部分:配置系统
16. [配置系统架构](#16-配置系统架构)
17. [任务配置解析](#17-任务配置解析)
18. [领域随机化实现](#18-领域随机化实现)

### 第六部分:传感器与地形
19. [传感器系统](#19-传感器系统)
20. [地形生成](#20-地形生成)

### 第七部分:高级主题
21. [自定义任务开发](#21-自定义任务开发)
22. [性能优化指南](#22-性能优化指南)
23. [调试技巧](#23-调试技巧)

---

## 第一部分:架构总览

## 1. 项目架构设计

### 1.1 整体架构

TienKung-Lab 采用**分层模块化架构**,将强化学习训练流程分为清晰的功能模块:

```
┌─────────────────────────────────────────────────────────┐
│                    用户脚本层                            │
│  (train.py, play.py, sim2sim.py, play_amp_animation.py) │
└──────────────────┬──────────────────────────────────────┘
                   │
┌──────────────────▼──────────────────────────────────────┐
│                 任务注册层                               │
│              (task_registry.py)                         │
│  将任务名称映射到环境类和配置                             │
└──────────────────┬──────────────────────────────────────┘
                   │
┌──────────────────▼──────────────────────────────────────┐
│                 环境层 (TienKungEnv)                     │
│  • 场景管理 (InteractiveScene)                          │
│  • 观测计算 (Observations)                              │
│  • 奖励计算 (RewardManager)                             │
│  • 事件管理 (EventManager)                              │
│  • 命令生成 (CommandGenerator)                          │
└──────────────────┬──────────────────────────────────────┘
                   │
┌──────────────────▼──────────────────────────────────────┐
│              IsaacLab 框架层                             │
│  • 机器人模型 (Articulation)                            │
│  • 传感器 (ContactSensor, RayCaster, Camera)            │
│  • 物理仿真 (PhysX)                                     │
│  • 场景实体 (Terrain, Objects)                          │
└──────────────────┬──────────────────────────────────────┘
                   │
┌──────────────────▼──────────────────────────────────────┐
│             RSL-RL 算法层                                │
│  • AMP-PPO 算法 (amp_ppo.py)                            │
│  • 策略网络 (ActorCritic)                               │
│  • 判别器网络 (Discriminator)                           │
│  • 经验回放 (RolloutStorage, ReplayBuffer)              │
│  • 训练运行器 (AmpOnPolicyRunner)                       │
└─────────────────────────────────────────────────────────┘
```

### 1.2 代码规模统计

| 模块          | 代码行数 | 文件数 | 主要功能                           |
| ------------- | -------- | ------ | ---------------------------------- |
| **legged_lab**| ~7,428   | 40+    | 环境、奖励、传感器、地形           |
| **rsl_rl**    | ~3,500   | 25+    | AMP-PPO算法、策略网络、训练器      |
| **配置文件**  | ~3,203   | 8      | 任务配置(walk,run,stand等)         |
| **总计**      | ~14,000+ | 70+    | 完整的人形机器人强化学习训练框架   |

### 1.3 核心设计思想

#### 1.3.1 模块化与可扩展性

- **环境基类 (BaseEnv)**: 定义通用的环境接口
- **任务配置类 (Config)**: 使用 `@configclass` 装饰器定义配置
- **MDP 组件 (mdp/)**: 奖励函数、观测函数独立封装
- **资产管理 (assets/)**: 机器人模型配置与 USD 文件分离

**示例:添加新机器人型号**

```python
# legged_lab/assets/tienkung2_custom/tienkung.py
from isaaclab.actuators import DCMotorCfg
from isaaclab.assets import ArticulationCfg

TIENKUNG2CUSTOM_CFG = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=UsdFileCfg(
        usd_path="legged_lab/assets/tienkung2_custom/tienkung2_custom.usd",
        activate_contact_sensors=True,
    ),
    actuators={"legs": DCMotorCfg(...)},
    # ... 更多配置
)
```

#### 1.3.2 配置驱动开发

所有任务参数通过配置类管理,无需修改核心代码:

```python
@configclass
class CustomTaskCfg:
    class scene:
        num_envs = 4096
        env_spacing = 4.0
        robot = TIENKUNG2CUSTOM_CFG
    
    class rewards:
        track_velocity = RewTerm(func=mdp.track_lin_vel_xy_yaw_frame_exp, weight=1.5)
        # ... 更多奖励项
```

---

## 2. 核心技术栈

### 2.1 依赖库详解

| 库名称 | 版本 | 用途 | 关键功能 |
|-------|------|------|---------|
| **Isaac Sim** | 4.5.0/5.1.0 | 物理仿真引擎 | PhysX GPU 加速、USD 场景管理 |
| **Isaac Lab** | 2.1.0/2.3.0 | 机器人学习框架 | 环境抽象、传感器、地形生成 |
| **Python** | 3.10/3.11 | Python包 | 基础编程语言 |
| **RSL-RL** | 2.3.1 | 强化学习算法 | PPO、AMP、Actor-Critic 网络 |
| **PyTorch** | 2.x | 深度学习框架 | 神经网络、自动微分、GPU 加速 |
| **MuJoCo** | 3.3.2 | 跨仿真验证 | Sim2Sim 物理引擎 |
| **NumPy** | 1.24+ | 数值计算 | 数组操作、数学函数 |

### 2.2 版本组合矩阵

| IsaacSim | IsaacLab | Python | CUDA  | PyTorch | 状态   |
| -------- | -------- | ------ | ----- | ------- | ------ |
| 4.5.0    | 2.1.0    | 3.10   | 12.1+ | 2.x     | ✅推荐 |
| 5.1.0    | 2.3.0    | 3.11   | 12.1+ | 2.x     | ✅最新 |

---

## 3. 代码组织结构

### 3.1 完整目录树

```
TienKung-Lab/
│
├── legged_lab/                          # 主代码库 
│   ├── __init__.py                      # 包初始化
│   │
│   ├── envs/                            # 环境定义
│   │   ├── __init__.py                  # 任务注册
│   │   ├── base/                        # 基础环境类
│   │   │   ├── base_env.py             # BaseEnv 抽象类
│   │   │   ├── base_config.py          # 通用配置类
│   │   │   └── base_env_config.py      # 配置数据类
│   │   │
│   │   └── tienkung/                    # 天工机器人任务
│   │       ├── tienkung_env.py         # TienKungEnv
│   │       ├── walk_cfg.py             # 行走配置 
│   │       ├── run_cfg.py              # 奔跑配置 
│   │       ├── stand_cfg.py            # 站立配置 
│   │       ├── walk_robust_cfg.py      # 鲁棒行走配置 
│   │       ├── stairs_down_cfg.py      # 下楼梯配置 
│   │       ├── walk_with_sensor_cfg.py # 带传感器行走 
│   │       ├── run_with_sensor_cfg.py  # 带传感器奔跑 
│   │       └── datasets/               # 专家数据集
│   │           ├── motion_visualization/   # 可视化数据
│   │           │   ├── walk.txt
│   │           │   └── run.txt
│   │           └── motion_amp_expert/   # AMP训练专家数据
│   │               ├── walk.txt
│   │               └── run.txt
│   │
│   ├── mdp/                             # MDP组件
│   │   ├── __init__.py
│   │   └── rewards.py                   # 奖励与步态辅助函数 
│   │
│   ├── assets/                          # 机器人模型
│   │   ├── tienkung2_lite/              # Lite版本
│   │   │   ├── tienkung.py              # 模型配置
│   │   │   ├── meshes/                  # STL/OBJ 网格文件
│   │   │   ├── urdf/                    # URDF源文件
│   │   │   ├── usd/                     # USD文件(IsaacSim)
│   │   │   └── mjcf/                    # MuJoCo格式(Sim2Sim)
│   │   ├── tienkung2_plus/              # Plus版本
│   │   └── tienkung2_pro/               # Pro版本
│   │
│   ├── sensors/                         # 传感器模块
│   │   ├── camera/                      # 深度相机
│   │   │   ├── camera.py
│   │   │   ├── tiled_camera.py
│   │   │   ├── camera_cfg.py
│   │   │   ├── tiled_camera_cfg.py
│   │   │   └── camera_cfgs/
│   │   │       ├── d455_depth_config.py      # RealSense D455
│   │   │       └── luxonis_oak_d_config.py   # OAK-D
│   │   └── lidar/                       # 激光雷达
│   │       └── lidat_cfg.py             # 光线投射雷达配置
│   │
│   ├── terrains/                        # 地形生成
│   │   ├── __init__.py
│   │   ├── ray_caster.py                # 光线投射
│   │   ├── ray_caster_cfg.py
│   │   └── terrain_generator_cfg.py     # 地形配置
│   │       ├── GRAVEL_TERRAINS_CFG      # 砾石地形
│   │       └── ROUGH_TERRAINS_CFG       # 崎岖地形
│   │
│   ├── scripts/                         # 可执行脚本
│   │   ├── train.py                     # 训练脚本 
│   │   ├── play.py                      # 测试脚本 
│   │   ├── sim2sim.py                   # MuJoCo验证 
│   │   ├── play_amp_animation.py        # 动画回放 
│   │   └── gmr_data_conversion.py       # GMR数据转换 
│   │
│   └── utils/                           # 工具函数
│       ├── task_registry.py             # 任务注册
│       ├── cli_args.py                  # 命令行参数
│       ├── keyboard.py                  # 键盘控制
│       └── env_utils/                   # 环境工具
│           └── scene.py                 # 场景配置
│
├── rsl_rl/                              # RSL-RL 强化学习库
│   ├── setup.py
│   ├── pyproject.toml
│   └── rsl_rl/
│       ├── __init__.py
│       ├── algorithms/                  # 算法实现
│       │   ├── __init__.py
│       │   ├── ppo.py                   # 标准 PPO
│       │   ├── amp_ppo.py               # AMP-PPO (核心)
│       │   └── distillation.py          # 知识蒸馏
│       │
│       ├── modules/                     # 神经网络模块
│       │   ├── __init__.py
│       │   ├── actor_critic.py          # Actor-Critic网络
│       │   ├── actor_critic_recurrent.py # 循环网络版本
│       │   ├── discriminator.py         # AMP判别器网络
│       │   ├── normalizer.py            # 观测归一化
│       │   ├── rnd.py                   # RND模块
│       │   ├── student_teacher.py       # 师生网络
│       │   └── student_teacher_recurrent.py # 循环师生网络
│       │
│       ├── networks/                    # 网络组件
│       │   └── memory.py                # RNN记忆模块
│       │
│       ├── runners/                     # 训练运行器
│       │   ├── __init__.py
│       │   ├── on_policy_runner.py      # 标准训练器
│       │   └── amp_on_policy_runner.py  # AMP训练器
│       │
│       ├── storage/                     # 数据存储
│       │   ├── __init__.py
│       │   ├── rollout_storage.py       # 轨迹存储
│       │   └── replay_buffer.py         # 经验回放
│       │
│       ├── utils/                       # 工具函数
│       │   ├── __init__.py
│       │   ├── motion_loader.py         # 专家数据加载
│       │   ├── motion_loader_for_display.py # 可视化加载
│       │   ├── utils.py                 # 通用工具
│       │   ├── wandb_utils.py           # WandB日志
│       │   └── neptune_utils.py         # Neptune日志
│       │
│       └── env/                         # 环境接口
│           ├── __init__.py
│           └── vec_env.py               # 向量化环境基类
│
├── Exported_policy/                     # 预训练策略
│   ├── walk.pt
│   └── walk_stand.pt                  # v3.0.1 站走一体策略
│
├── logs/                                # 训练日志 (自动生成)
│   └── walk/
│       └── 2026-02-06_10-30-45/
│           ├── model_100.pt
│           ├── model_15000.pt
│           ├── exported/
│           │   ├── policy.pt
│           │   └── policy.onnx
│           ├── params/
│           └── summaries/
│
├── docs/                                # 文档资源
│   ├── walk_amp.gif
│   ├── run_isaaclab.gif
│   ├── walk_marktime_mujoco.gif       # v2.1.2 原地踏步-走路对比
│   ├── walk_stand_mujoco.gif          # v3.0.1 静止站立-走路效果
│   └── ...
│
├── setup.py                             # TienKung-Lab安装脚本
└── README.md                            # 项目说明
```


---

## 4. 版本兼容性设计

### 4.1 兼容层实现

TienKung-Lab v3.0.1 包含**自动版本检测和适配层**,使代码能够在 IsaacLab 2.1.0 和 2.3.0 上无缝运行。

#### 4.1.1 API变更适配

**问题**: Isaac Lab 2.1 → 2.3 重命名了部分数学API
- `quat_rotate` → `quat_apply`
- `quat_rotate_inverse` → `quat_apply_inverse`

**解决方案**: 在 `tienkung_env.py` 和 `rewards.py` 中添加兼容层

```python
# legged_lab/envs/tienkung/tienkung_env.py (Line 33-42)

from isaaclab.utils.math import quat_conjugate

# ===== 兼容性适配开始 =====
# 兼容不同版本的 Isaac Lab
try:
    from isaaclab.utils.math import quat_apply
except ImportError:
    from isaaclab.utils.math import quat_rotate as quat_apply
# 之后所有代码统一使用 quat_apply
# ===== 兼容性适配结束 =====
```

```python
# legged_lab/mdp/rewards.py (Line 29-35)

# ===== 兼容性适配开始 =====
# 自动检测可用的 API,if是isaaclab 2.1
if hasattr(math_utils, 'quat_rotate_inverse') and not hasattr(math_utils, 'quat_apply_inverse'):
    # 旧版本 Isaac Lab:创建别名
    setattr(math_utils, 'quat_apply_inverse', math_utils.quat_rotate_inverse)
# ===== 兼容性适配结束 =====
```

### 4.2 Python版本兼容

| Isaac Lab 版本 | Python版本 | 说明                         |
| -------------- | ---------- | ---------------------------- |
| 2.1.0          | 3.10       | 推荐用于生产环境             |
| 2.3.0          | 3.11       | 最新特性,需手动安装rl_games  |

### 4.3 依赖版本锁定

```python
# setup.py中的依赖声明
setup(
    name="LeggedLab",
    packages=find_packages(),
    version="0.1.0",
    install_requires=[
        "IsaacLab",          # 自动选择对应版本
        "pynput",
        "mujoco==3.3.2",     # 锁定MuJoCo版本
        "mujoco-python-viewer",
        "matplotlib"
    ],
)
```

---

## 第二部分:环境系统

## 5. TienKungEnv 环境类详解

### 5.1 类定义与继承

```python
# legged_lab/envs/tienkung/tienkung_env.py

class TienKungEnv(VecEnv):
    """
    天工人形机器人环境类
    
    继承自 RSL-RL 的 VecEnv,实现向量化环境接口
    
    属性:
        cfg: 环境配置
        robot: Articulation实例(20个关节)
        contact_sensor: 接触传感器
        height_scanner: 高度扫描传感器(可选)
        lidar: 激光雷达(可选)
        depth_camera: 深度相机(可选)
        
    关键方法:
        step(): 执行一步仿真
        reset(): 重置环境
        compute_observations(): 计算观测
        check_reset(): 检查终止条件
    """
```

**继承链**:
```
VecEnv (rsl_rl.env.vec_env)
    ↓
TienKungEnv (legged_lab.envs.tienkung.tienkung_env)
```

### 5.2 初始化流程

```python
def __init__(self, cfg, headless):
    # 1. 基础配置
    self.cfg = cfg
    self.device = cfg.device
    self.num_envs = cfg.scene.num_envs
    self.physics_dt = cfg.sim.dt 
    self.step_dt = cfg.sim.decimation * cfg.sim.dt  # 0.02s (50Hz控制)
    
    # 2. 创建仿真上下文
    sim_cfg = sim_utils.SimulationCfg(
        device=cfg.device,
        dt=cfg.sim.dt,
        render_interval=cfg.sim.decimation,
        physx=PhysxCfg(gpu_max_rigid_patch_count=cfg.sim.physx.gpu_max_rigid_patch_count)
    )
    self.sim = SimulationContext(sim_cfg)
    
    # 3. 创建场景
    scene_cfg = SceneCfg(config=cfg.scene, ...)
    self.scene = InteractiveScene(scene_cfg)
    
    # 4. 获取场景实体
    self.robot: Articulation = self.scene["robot"]
    self.contact_sensor: ContactSensor = self.scene.sensors["contact_sensor"]
    
    # 5. 初始化传感器(如启用)
    if cfg.scene.height_scanner.enable_height_scan:
        self.height_scanner: RayCaster = self.scene.sensors["height_scanner"]
    if cfg.scene.lidar.enable_lidar:
        self.lidar: RayCaster = self.scene.sensors["lidar"]
    if cfg.scene.depth_camera.enable_depth_camera:
        self.depth_camera: TiledCamera = self.scene.sensors["depth_camera"]
    
    # 6. 初始化管理器
    self.command_generator = UniformVelocityCommand(...)
    self.reward_manager = RewardManager(cfg.reward, self)
    self.event_manager = EventManager(cfg.domain_rand.events, self)
    
    # 7. 初始化缓冲区
    self.init_buffers()
    
    # 8. 应用启动事件并重置
    if "startup" in self.event_manager.available_modes:
        self.event_manager.apply(mode="startup")
    self.reset(torch.arange(self.num_envs, device=self.device))
    
    # 9. 加载AMP专家数据显示器
    self.amp_loader_display = AMPLoaderDisplay(
        motion_files=cfg.amp_motion_files_display,
        device=self.device
    )
```

### 5.3 核心方法解析

#### 5.3.1 `step()` 方法

环境的核心方法，执行一个控制步：

```python
def step(self, actions: torch.Tensor):
    """
    执行动作并返回观测、奖励、终止标志
    
    Args:
        actions: (num_envs, num_actions) 动作张量
    
    Returns:
        actor_obs: (num_envs, num_obs) Actor 观测
        reward_buf: (num_envs,) 奖励
        reset_buf: (num_envs,) 是否重置
        extras: dict 额外信息
    """
    # 1. 存储动作到延迟缓冲区并获取延迟后的动作
    delayed_actions = self.action_buffer.compute(actions)
    self.action = torch.clip(delayed_actions, -self.clip_actions, self.clip_actions).to(self.device)
    
    # 2. 计算目标关节位置
    processed_actions = self.action * self.action_scale + self.robot.data.default_joint_pos
    
    # 3. 重置脚部力和速度统计
    self.avg_feet_force_per_step = torch.zeros(...)
    self.avg_feet_speed_per_step = torch.zeros(...)
    
    # 4. 仿真循环 (decimation 次物理步)
    for _ in range(self.cfg.sim.decimation):
        self.sim_step_counter += 1
        self.robot.set_joint_position_target(processed_actions)
        self.scene.write_data_to_sim()
        self.sim.step(render=False)
        self.scene.update(dt=self.physics_dt)
        
        # 累积脚部统计
        self.avg_feet_force_per_step += torch.norm(
            self.contact_sensor.data.net_forces_w[:, self.feet_cfg.body_ids, :3], dim=-1
        )
        self.avg_feet_speed_per_step += torch.norm(
            self.robot.data.body_lin_vel_w[:, self.feet_body_ids, :], dim=-1
        )
    
    # 5. 计算平均统计
    self.avg_feet_force_per_step /= self.cfg.sim.decimation
    self.avg_feet_speed_per_step /= self.cfg.sim.decimation
    
    # 6. 渲染（非 headless 模式）
    if not self.headless:
        self.sim.render()
    
    # 7. 更新内部状态
    self.episode_length_buf += 1
    self._calculate_gait_para()
    
    # 8. 更新命令
    self.command_generator.compute(self.step_dt)
    
    # 9. 应用随机事件
    if "interval" in self.event_manager.available_modes:
        self.event_manager.apply(mode="interval", dt=self.step_dt)
    
    # 10. 检查重置
    self.reset_buf, self.time_out_buf = self.check_reset()
    
    # 11. 计算奖励
    reward_buf = self.reward_manager.compute(self.step_dt)
    
    # 12. 重置已终止的环境
    self.reset_env_ids = self.reset_buf.nonzero(as_tuple=False).flatten()
    self.reset(self.reset_env_ids)
    
    # 13. 计算观测
    actor_obs, critic_obs = self.compute_observations()
    self.extras["observations"] = {"critic": critic_obs}
    
    return actor_obs, reward_buf, self.reset_buf, self.extras
```

**关键点**：
- **Decimation**: 每个控制步包含多个物理步（控制频率约 50Hz）
- **动作延迟**: 模拟真实机器人的通信延迟
- **脚部统计**: 累积每步的力和速度用于步态奖励

#### 5.3.2 `reset()` 方法

```python
def reset(self, env_ids: torch.Tensor):
    """
    重置指定环境
    
    Args:
        env_ids: 需要重置的环境索引
    """
    if len(env_ids) == 0:
        return
    
    # 1. 重置脚部统计缓冲区
    self.avg_feet_force_per_step[env_ids] = 0.0
    self.avg_feet_speed_per_step[env_ids] = 0.0
    
    # 2. 初始化日志
    self.extras["log"] = dict()
    
    # 3. 地形课程更新（如启用）
    if self.cfg.scene.terrain_generator is not None:
        if self.cfg.scene.terrain_generator.curriculum:
            terrain_levels = self.update_terrain_levels(env_ids)
            self.extras["log"].update(terrain_levels)
    
    # 4. 重置场景（包括机器人状态）
    self.scene.reset(env_ids)
    
    # 5. 应用重置事件（随机化等）
    if "reset" in self.event_manager.available_modes:
        self.event_manager.apply(
            mode="reset",
            env_ids=env_ids,
            dt=self.step_dt,
            global_env_step_count=self.sim_step_counter // self.cfg.sim.decimation,
        )
    
    # 6. 重置奖励管理器
    reward_extras = self.reward_manager.reset(env_ids)
    self.extras["log"].update(reward_extras)
    self.extras["time_outs"] = self.time_out_buf
    
    # 7. 重置命令和缓冲区
    self.command_generator.reset(env_ids)
    self.actor_obs_buffer.reset(env_ids)
    self.critic_obs_buffer.reset(env_ids)
    self.action_buffer.reset(env_ids)
    self.episode_length_buf[env_ids] = 0
    
    # 8. 同步仿真状态
    self.scene.write_data_to_sim()
    self.sim.forward()
```

---

## 6. 观测空间设计

### 6.1 观测向量组成

```python
def compute_current_observations(self):
    """
    构建当前时刻观测向量
    
    Returns:
        current_actor_obs: Actor观测 (num_envs, 75)
        current_critic_obs: Critic观测 (num_envs, 80)
    """
    # 获取机器人状态
    ang_vel = self.robot.data.root_ang_vel_b  # (N, 3) 基座角速度
    projected_gravity = self.robot.data.projected_gravity_b  # (N, 3) 投影重力
    command = self.command_generator.command  # (N, 3) 速度命令
    joint_pos = self.robot.data.joint_pos - self.robot.data.default_joint_pos  # (N, 20) 关节位置偏差
    joint_vel = self.robot.data.joint_vel - self.robot.data.default_joint_vel  # (N, 20) 关节速度偏差
    action = self.action_buffer._circular_buffer.buffer[:, -1, :]  # (N, 20) 上一动作
    
    # 步态相位
    sin_phase = torch.sin(2 * torch.pi * self.gait_phase)  # (N, 2) 相位正弦
    cos_phase = torch.cos(2 * torch.pi * self.gait_phase)  # (N, 2) 相位余弦
    phase_ratio = self.phase_ratio  # (N, 2) 腾空比例
    
    # Actor观测: 75维
    current_actor_obs = torch.cat([
        ang_vel * self.obs_scales.ang_vel,                     # 3
        projected_gravity * self.obs_scales.projected_gravity, # 3
        command * self.obs_scales.commands,                    # 3
        joint_pos * self.obs_scales.joint_pos,                 # 20
        joint_vel * self.obs_scales.joint_vel,                 # 20
        action * self.obs_scales.actions,                      # 20
        sin_phase,                                              # 2
        cos_phase,                                              # 2
        phase_ratio,                                            # 2
    ], dim=-1)  # Total: 75
    
    # Critic额外观测: 5维
    root_lin_vel = self.robot.data.root_lin_vel_b  # (N, 3) 基座线速度
    feet_contact = (torch.max(torch.norm(
        self.contact_sensor.data.net_forces_w_history[:, :, self.feet_cfg.body_ids], 
        dim=-1
    ), dim=1)[0] > 0.5).float()  # (N, 2) 脚部接触
    
    current_critic_obs = torch.cat([
        current_actor_obs,                           # 75
        root_lin_vel * self.obs_scales.lin_vel,     # 3
        feet_contact                                 # 2
    ], dim=-1)  # Total: 80
    
    return current_actor_obs, current_critic_obs
```

### 6.2 观测详解

| 观测分量          | 维度 | 坐标系 | 说明                              |
| ----------------- | ---- | ------ | --------------------------------- |
| 基座角速度        | 3    | Body   | 机器人自身坐标系的旋转速度        |
| 投影重力          | 3    | Body   | 重力向量在机器人坐标系的投影      |
| 速度命令          | 3    | -      | (vx, vy, ωz) 期望速度             |
| 关节位置偏差      | 20   | -      | 当前位置 - 默认位置               |
| 关节速度偏差      | 20   | -      | 当前速度 - 默认速度               |
| 上一动作          | 20   | -      | t-1时刻的控制动作                 |
| 步态相位正弦      | 2    | -      | sin(2π·phase_l), sin(2π·phase_r)  |
| 步态相位余弦      | 2    | -      | cos(2π·phase_l), cos(2π·phase_r)  |
| 腾空比例          | 2    | -      | 左右脚的期望腾空时间比例          |
| **Critic额外**    |      |        |                                   |
| 基座线速度        | 3    | Body   | 机器人自身坐标系的平移速度        |
| 脚部接触          | 2    | -      | 左右脚是否接触地面 (0/1)          |

**总维度**:
- Actor观测: **75维**
- Critic观测: **80维**

### 6.3 观测历史

为了捕捉时序信息,使用**观测历史缓冲区**:

```python
# 配置
actor_obs_history_length = 10  # 保留10帧历史

# 使用
self.actor_obs_buffer.append(current_obs)  # 添加当前观测
actor_obs = self.actor_obs_buffer.buffer.reshape(self.num_envs, -1)  # 展平历史

# Shape: (num_envs, history_length * obs_dim)
#      = (num_envs, 10 * 75) = (num_envs, 750)
```

---

## 7. 动作空间与控制

### 7.1 动作定义

```python
# 动作空间
num_actions = 20  # 对应20个关节
action_range = [-1.0, 1.0]  # 归一化动作

# 天工机器人关节列表
joint_names = [
    # 左腿 (6 DOF)
    "hip_roll_l_joint", "hip_pitch_l_joint", "hip_yaw_l_joint",
    "knee_pitch_l_joint", "ankle_pitch_l_joint", "ankle_roll_l_joint",
    
    # 右腿 (6 DOF)
    "hip_roll_r_joint", "hip_pitch_r_joint", "hip_yaw_r_joint",
    "knee_pitch_r_joint", "ankle_pitch_r_joint", "ankle_roll_r_joint",
    
    # 左臂 (4 DOF)
    "shoulder_pitch_l_joint", "shoulder_roll_l_joint",
    "elbow_pitch_l_joint", "elbow_roll_l_joint",
    
    # 右臂 (4 DOF)
    "shoulder_pitch_r_joint", "shoulder_roll_r_joint",
    "elbow_pitch_r_joint", "elbow_roll_r_joint",
]
```

### 7.2 PD 控制器

```python
# 在Articulation配置中定义
actuators = {
    "legs": DCMotorCfg(
        joint_names_expr=[".*_joint"],  # 匹配所有关节
        effort_limit=300.0,              # 最大扭矩 [Nm]
        velocity_limit=10.0,             # 最大速度 [rad/s]
        stiffness=150.0,                 # P 增益
        damping=5.0,                     # D 增益
    )
}
```

**控制方程**:
```
τ = Kp * (q_target - q_current) - Kd * q_vel
```

其中：
- `q_target`：目标关节位置
- `q_current`：当前关节位置
- `q_vel`：当前关节速度
- `Kp`：比例增益（stiffness）
- `Kd`：微分增益（damping）

### 7.3 动作映射

```python
# 策略输出动作 → 关节目标位置
processed_actions = actions * self.action_scale + self.robot.data.default_joint_pos

# 其中:
# actions: (num_envs, 20) ∈ [-1, 1] 策略网络输出
# action_scale: 0.25  限制单步最大变化
# default_joint_pos: (num_envs, 20) 默认关节位置

# 结果:
# processed_actions: (num_envs, 20) 目标关节位置 [rad]
```

---

## 8. 状态管理与重置机制

### 8.1 缓冲区初始化

```python
def init_buffers(self):
    # 基础配置
    self.max_episode_length_s = self.cfg.scene.max_episode_length_s
    self.max_episode_length = np.ceil(self.max_episode_length_s / self.step_dt)
    self.num_actions = self.robot.data.default_joint_pos.shape[1]
    
    # 动作延迟缓冲区
    self.action_buffer = DelayBuffer(
        self.cfg.domain_rand.action_delay.params["max_delay"],
        self.num_envs,
        device=self.device
    )
    
    # 步态相位
    self.gait_phase = torch.zeros(self.num_envs, 2, device=self.device)
    self.gait_cycle = torch.full((self.num_envs,), self.cfg.gait.gait_cycle, device=self.device)
    self.phase_ratio = torch.tensor(
        [self.cfg.gait.gait_air_ratio_l, self.cfg.gait.gait_air_ratio_r],
        device=self.device
    ).repeat(self.num_envs, 1)
    
    # Episode缓冲区
    self.episode_length_buf = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
    self.action = torch.zeros(self.num_envs, self.num_actions, device=self.device)
    
    # 脚部统计
    self.avg_feet_force_per_step = torch.zeros(self.num_envs, len(self.feet_cfg.body_ids), device=self.device)
    self.avg_feet_speed_per_step = torch.zeros(self.num_envs, len(self.feet_cfg.body_ids), device=self.device)
    
    # 观测缓冲区
    self.init_obs_buffer()
```

### 8.2 终止条件检查

```python
def check_reset(self):
    """
    检查环境是否应该重置
    
    Returns:
        reset_buf: 是否重置 (num_envs,)
        time_out_buf: 是否超时 (num_envs,)
    """
    # 1. 超时检查
    time_out = self.episode_length_buf >= self.max_episode_length
    
    # 2. 非期望接触检查
    undesired_contact = torch.any(
        torch.max(
            torch.norm(self.contact_sensor.data.net_forces_w_history[:, :, self.terminate_contacts_cfg.body_ids], dim=-1),
            dim=1
        )[0] > 1.0,
        dim=1
    )
    
    # 3. 倾倒检查(投影重力Z分量)
    has_fallen = self.robot.data.projected_gravity_b[:, 2] < -0.5
    
    # 组合终止条件
    reset_buf = time_out | undesired_contact | has_fallen
    
    return reset_buf, time_out
```

---

## 第三部分:奖励系统

## 9. 奖励函数库完整解析

TienKung-Lab 在 `legged_lab/mdp/rewards.py` 中实现了速度跟踪、平衡、步态和静止站立等奖励与辅助函数:

### 9.1 速度跟踪奖励 (4个)

#### 1. `track_lin_vel_xy_yaw_frame_exp`
```python
def track_lin_vel_xy_yaw_frame_exp(env, std: float):
    """
    线速度跟踪(指数型),在偏航坐标系中
    
    奖励 = exp(-||v_xy - v_cmd||² / std²)
    
    参数:
        std: 标准差参数,控制奖励陡峭度
    
    返回:
        (num_envs,) 范围[0,1],越接近1越好
    """
    vel_yaw = quat_apply_inverse(
        yaw_quat(env.robot.data.root_quat_w), 
        env.robot.data.root_lin_vel_w[:, :3]
    )
    lin_vel_error = torch.sum(
        torch.square(env.command_generator.command[:, :2] - vel_yaw[:, :2]), 
        dim=1
    )
    return torch.exp(-lin_vel_error / std**2)
```

#### 2. `track_ang_vel_z_world_exp`
```python
def track_ang_vel_z_world_exp(env, std: float):
    """
    角速度跟踪(指数型)
    
    奖励 = exp(-(ω_z - ω_cmd)² / std²)
    """
    ang_vel_error = torch.square(
        env.command_generator.command[:, 2] - env.robot.data.root_ang_vel_w[:, 2]
    )
    return torch.exp(-ang_vel_error / std**2)
```

#### 3-4. `recovery_tracking_*` (恢复版本)
- 用于机器人从跌倒状态恢复的特殊任务

### 9.2 平衡与姿态奖励 (5个)

#### 5. `lin_vel_z_l2`
```python
def lin_vel_z_l2(env):
    """
    Z轴线速度惩罚
    
    惩罚 = v_z²
    
    目的: 鼓励机器人保持水平运动,不跳跃
    """
    return torch.square(env.robot.data.root_lin_vel_b[:, 2])
```

#### 6. `lin_vel_y_l2`
```python
def lin_vel_y_l2(env):
    """
    Y轴线速度惩罚
    
    惩罚 = v_y²
    
    目的: 对于前向行走任务,鼓励减少侧向漂移
    """
    return torch.square(env.robot.data.root_lin_vel_b[:, 1])
```

#### 7. `ang_vel_xy_l2`
```python
def ang_vel_xy_l2(env):
    """
    XY平面角速度惩罚
    
    惩罚 = ω_x² + ω_y²
    
    目的: 保持机器人姿态稳定,不侧倾/俯仰
    """
    return torch.sum(torch.square(env.robot.data.root_ang_vel_b[:, :2]), dim=1)
```

#### 8. `flat_orientation_l2`
```python
def flat_orientation_l2(env):
    """
    平面姿态惩罚
    
    惩罚 = g_x² + g_y²
    
    其中g为投影重力向量
    目的: 保持机器人直立(g应接近[0,0,-1])
    """
    return torch.sum(torch.square(env.robot.data.projected_gravity_b[:, :2]), dim=1)
```

#### 9. `body_orientation_l2`
```python
def body_orientation_l2(env, asset_cfg):
    """
    身体特定部位姿态惩罚
    
    惩罚 = ||quat_difference||²
    
    用于约束特定身体部位(如骨盆)的姿态
    """
    ...
```

### 9.3 关节与动作奖励 (9个)

#### 10. `joint_pos_limits`
```python
def joint_pos_limits(env):
    """
    关节位置限位惩罚
    
    如果关节接近限位,给予惩罚
    用于防止关节过度伸展
    """
    ...
```

#### 11-17. 其他关节相关奖励
- `joint_acc_l2`: 关节加速度惩罚(平滑运动)
- `joint_deviation_l1`: 关节偏离默认姿态惩罚
- `action_rate_l2`: 动作变化率惩罚(平滑控制)
- `ankle_action`: 踝关节动作惩罚
- `ankle_torque`: 踝关节力矩惩罚
- `hip_roll_action`: 髋滚转动作惩罚
- `hip_yaw_action`: 髋偏航动作惩罚

### 9.4 接触与步态奖励 (8个)

#### 18. `undesired_contacts`
```python
def undesired_contacts(env, threshold: float, sensor_cfg):
    """
    非期望接触惩罚
    
    检测膝盖、肘部、骨盆等部位的接触
    用于防止机器人摔倒或以不自然姿态行走
    """
    contact_forces = env.contact_sensor.data.net_forces_w_history
    is_contact = torch.max(
        torch.norm(contact_forces[:, :, sensor_cfg.body_ids], dim=-1), 
        dim=1
    )[0] > threshold
    return torch.sum(is_contact, dim=1)
```

#### 19-24. 其他接触奖励
- `feet_slide`: 脚部滑动惩罚
- `feet_stumble`: 脚部绊倒惩罚
- `feet_air_time_positive_biped`: 双足腾空时间奖励
- `feet_too_near_humanoid`: 双脚过近惩罚
- `feet_y_distance`: 双脚Y轴距离惩罚
- `body_force`: 身体接触力惩罚

### 9.5 步态周期奖励 (3个)

#### 25. `gait_feet_frc_perio`
```python
def gait_feet_frc_perio(env, delta_t: float = 0.02):
    """
    步态脚部力周期奖励
    
    根据步态相位,期望在支撑相有接触力,在摆动相无接触力
    
    奖励逻辑:
    - 摆动相(clock=1): 期望接触力小
    - 支撑相(clock=0): 期望接触力大
    """
    # 计算步态时钟
    clock = gait_clock(env.gait_phase, env.phase_ratio, delta_t)
    
    # 获取脚部接触力
    feet_force = env.avg_feet_force_per_step  # (N, 2)
    
    # 期望力 = (1 - clock) * 高值 + clock * 低值
    desired_force = (1 - clock) * 400 + clock * 1
    
    # 奖励 = -|actual_force - desired_force|
    reward = -torch.abs(feet_force - desired_force).sum(dim=1)
    
    return reward
```

#### 26-27. 其他步态奖励
- `gait_feet_spd_perio`: 步态脚部速度周期奖励
- `gait_feet_frc_support_perio`: 步态支撑力周期奖励

v3.0.1 中，上述三项步态周期奖励仅在运动指令幅值大于 `0.1` 时生效，避免零速度指令下的周期奖励继续驱动双脚踏步。

### 9.6 其他奖励 (4个)

#### 28. `energy`
```python
def energy(env):
    """
    能量消耗惩罚
    
    惩罚 = ||τ ⊙ dq/dt||
    
    鼓励机器人以更高效的方式运动
    """
    return torch.norm(
        torch.abs(env.robot.data.applied_torque * env.robot.data.joint_vel), 
        dim=-1
    )
```

#### 29-31. 最终奖励
- `is_terminated`: 终止惩罚(摔倒时大惩罚)
- `fly`: 腾空检测
- `survival_reward`: 存活奖励(鼓励长时间存活)

### 9.7 静止站立奖励

v3.0.1 为行走任务增加了零速度指令下的站立约束:

- `alive_reward`: 奖励未提前终止的状态
- `body_ang_vel_xy_l2`: 惩罚躯干在 XY 平面的角速度
- `hip_roll_vel`: 横向指令接近零时惩罚髋滚转关节速度
- `stand_still`: 惩罚关节偏离默认站立姿态
- `stand_still_exp`: 指数奖励关节保持默认站立姿态
- `stand_still_vel`: 惩罚站立时的关节速度
- `stand_still_feet_motion_penalty`: 惩罚站立时的脚部运动
- `stand_still_double_support`: 奖励站立时双脚同时接触地面

`walk_cfg.py` 将站立指令环境比例设为 `0.4`。`stand_still`、`stand_still_exp` 和 `stand_still_double_support` 的配置阈值为 `0.2`，其余静止站立项使用 `0.1` 阈值。

### 9.8 奖励函数使用示例

```python
# 在任务配置文件中组合奖励
@configclass
class WalkRewardCfg:
    # 速度跟踪(权重1.0)
    track_lin_vel = RewTerm(
        func=mdp.track_lin_vel_xy_yaw_frame_exp, 
        weight=1.0, 
        params={"std": 0.5}
    )
    
    # 平衡(权重-1.0,即惩罚)
    flat_orientation = RewTerm(
        func=mdp.flat_orientation_l2, 
        weight=-1.0
    )
    
    # 能量消耗(小惩罚)
    energy = RewTerm(
        func=mdp.energy, 
        weight=-1e-3
    )
    
    # 步态周期(权重1.0)
    gait_feet_frc = RewTerm(
        func=mdp.gait_feet_frc_perio, 
        weight=1.0
    )
    
    # 终止惩罚(大惩罚)
    termination = RewTerm(
        func=mdp.is_terminated, 
        weight=-200.0
    )
```

---

## 10. AMP 风格奖励机制

### 10.1 AMP 判别器奖励

```python
# 在 AMP-PPO 算法中计算
def compute_amp_reward(self, obs, actions):
    """
    计算AMP判别器奖励
    
    判别器输出:
    - 接近1: 运动类似专家
    - 接近0: 运动不似专家
    
    奖励 = w(D(s,a))
    其中w是奖励转换函数
    """
    discriminator_output = self.discriminator(obs, actions)
    
    # 对数奖励转换
    amp_reward = -torch.log(torch.maximum(
        1 - discriminator_output, 
        torch.tensor(0.0001)
    ))
    
    return amp_reward
```

### 10.2 总奖励组合

```python
# 总奖励 = 任务奖励 + AMP奖励
total_reward = (
    (1 - amp_task_reward_lerp) * task_reward + 
    amp_task_reward_lerp * amp_reward
) * amp_reward_coef

# 典型参数:
# amp_task_reward_lerp = 0.7  (70%任务奖励 + 30%AMP奖励)
# amp_reward_coef = 0.3       (AMP奖励系数)
```

---

## 11. 步态周期奖励

### 11.1 步态时钟计算

```python
def gait_clock(phase, air_ratio, delta_t):
    """
    计算步态时钟信号
    
    参数:
        phase: 当前相位 [0,1)
        air_ratio: 腾空比例
        delta_t: 时间步长
    
    返回:
        clock: 步态时钟 (num_envs, 2)
               1.0 = 摆动相(腾空)
               0.0 = 支撑相(着地)
    """
    # 摆动相: phase < air_ratio
    # 支撑相: phase >= air_ratio
    
    clock = torch.where(
        phase < air_ratio,
        1.0,  # 摆动相
        0.0   # 支撑相
    )
    
    return clock
```

### 11.2 步态参数示例

**行走任务**:
```python
gait_air_ratio_l = 0.38   # 左脚腾空38%时间
gait_air_ratio_r = 0.38   # 右脚腾空38%时间
gait_phase_offset_l = 0.38  # 左脚相位偏移
gait_phase_offset_r = 0.88  # 右脚相位偏移
gait_cycle = 0.85          # 步态周期0.85秒
```

**奔跑任务**:
```python
gait_air_ratio_l = 0.6    # 左脚腾空60%时间
gait_air_ratio_r = 0.6    # 右脚腾空60%时间
gait_phase_offset_l = 0.6   # 左脚相位偏移
gait_phase_offset_r = 0.1   # 右脚相位偏移
gait_cycle = 0.5           # 步态周期0.5秒(更快)
```

**站立任务**:
```python
gait_air_ratio_l = 0.0    # 左脚始终着地
gait_air_ratio_r = 0.0    # 右脚始终着地
gait_phase_offset_l = 0.0   # 无相位偏移
gait_phase_offset_r = 0.0   # 无相位偏移
gait_cycle = 1000.0        # 极长周期(冻结相位)
```

---

## 第四部分:AMP-PPO 算法

## 12. AMP-PPO 算法原理

### 12.1 算法流程

```
┌─────────────────────────────────────────────┐
│  Step 1: 策略收集经验 (PPO Rollout)         │
│  - 策略π与环境交互                          │
│  - 收集轨迹(s,a,r,s')                       │
│  - 存储到RolloutStorage                     │
└──────────────────┬──────────────────────────┘
                   │
┌──────────────────▼──────────────────────────┐
│  Step 2: 加载专家数据                       │
│  - 从motion_amp_expert/加载专家轨迹         │
│  - 存储到ReplayBuffer                       │
└──────────────────┬──────────────────────────┘
                   │
┌──────────────────▼──────────────────────────┐
│  Step 3: 训练判别器网络                     │
│  - 正样本: 专家轨迹                         │
│  - 负样本: 策略轨迹                         │
│  - 优化二分类损失                           │
└──────────────────┬──────────────────────────┘
                   │
┌──────────────────▼──────────────────────────┐
│  Step 4: 计算AMP奖励                        │
│  - r_amp = -log(max(1-D(s,a), ε))          │
│  - r_total = (1-α)*r_task + α*r_amp        │
└──────────────────┬──────────────────────────┘
                   │
┌──────────────────▼──────────────────────────┐
│  Step 5: 更新策略(PPO)                      │
│  - 计算Advantage: A = r_total + γV(s') - V(s) │
│  - 优化PPO目标函数                          │
└─────────────────────────────────────────────┘
```

### 12.2 核心代码

```python
# rsl_rl/algorithms/amp_ppo.py

class AMPPPO:
    def __init__(
        self,
        policy,                      # Actor-Critic网络
        discriminator,               # AMP判别器
        amp_data,                    # 专家数据
        amp_normalizer,              # 数据归一化器
        amp_replay_buffer_size=100000,
        # ... PPO参数
    ):
        self.policy = policy
        self.discriminator = discriminator
        self.amp_data = amp_data
        self.amp_replay_buffer = ReplayBuffer(amp_replay_buffer_size)
        
    def update(self):
        """
        AMP-PPO更新步骤
        """
        # 1. 从策略轨迹采样
        policy_samples = self.storage.sample(batch_size)
        
        # 2. 从专家数据采样
        expert_samples = self.amp_data.sample(batch_size)
        
        # 3. 训练判别器
        disc_loss = self.update_discriminator(policy_samples, expert_samples)
        
        # 4. 计算AMP奖励
        amp_rewards = self.compute_amp_rewards(policy_samples)
        
        # 5. 更新策略(PPO)
        policy_loss = self.update_policy(amp_rewards)
        
        return disc_loss, policy_loss
```

---

## 13. 判别器网络实现

### 13.1 网络结构

```python
# rsl_rl/modules/discriminator.py

class Discriminator(nn.Module):
    def __init__(
        self,
        input_dim,                   # 观测+动作维度
        hidden_dims=[1024, 512, 256],  # 隐藏层
        activation='elu'
    ):
        super().__init__()
        
        # 构建MLP
        layers = []
        prev_dim = input_dim
        for hidden_dim in hidden_dims:
            layers.append(nn.Linear(prev_dim, hidden_dim))
            layers.append(get_activation(activation))
            prev_dim = hidden_dim
        
        layers.append(nn.Linear(prev_dim, 1))  # 输出层
        layers.append(nn.Sigmoid())             # Sigmoid激活
        
        self.net = nn.Sequential(*layers)
    
    def forward(self, obs, actions):
        """
        判别真假
        
        输入:
            obs: 观测 (B, obs_dim)
            actions: 动作 (B, act_dim)
        
        输出:
            prob: 为专家数据的概率 (B, 1) ∈ [0,1]
        """
        x = torch.cat([obs, actions], dim=-1)
        return self.net(x)
```

### 13.2 判别器训练

```python
def update_discriminator(self, policy_samples, expert_samples):
    """
    训练判别器
    
    目标: 区分专家数据(label=1)和策略数据(label=0)
    """
    # 专家数据(正样本)
    expert_obs, expert_act = expert_samples
    expert_pred = self.discriminator(expert_obs, expert_act)
    expert_loss = F.binary_cross_entropy(expert_pred, torch.ones_like(expert_pred))
    
    # 策略数据(负样本)
    policy_obs, policy_act = policy_samples
    policy_pred = self.discriminator(policy_obs, policy_act)
    policy_loss = F.binary_cross_entropy(policy_pred, torch.zeros_like(policy_pred))
    
    # 总损失
    disc_loss = expert_loss + policy_loss
    
    # 优化
    self.discriminator_optimizer.zero_grad()
    disc_loss.backward()
    self.discriminator_optimizer.step()
    
    return disc_loss.item()
```

---

## 14. 专家数据系统

### 14.1 数据格式

专家数据以`.txt`格式存储:

```
legged_lab/envs/tienkung/datasets/motion_amp_expert/
├── walk.txt   # 行走专家轨迹
└── run.txt    # 奔跑专家轨迹
```

**数据结构**(每行一个时间步):
```
[joint_pos(20), joint_vel(20), root_pos(3), root_quat(4), root_lin_vel(3), root_ang_vel(3), ...]
```

### 14.2 数据加载

```python
# rsl_rl/utils/motion_loader.py

class AMPLoader:
    def __init__(self, motion_files, device):
        self.device = device
        self.trajectories = []
        
        for file in motion_files:
            # 加载数据
            data = np.loadtxt(file)
            
            # 转换为tensor
            trajectory = torch.from_numpy(data).float().to(device)
            
            self.trajectories.append(trajectory)
    
    def sample(self, num_samples):
        """
        随机采样专家数据
        
        返回:
            obs: (num_samples, obs_dim)
            actions: (num_samples, act_dim)
        """
        # 随机选择轨迹
        traj_idx = torch.randint(0, len(self.trajectories), (num_samples,))
        
        # 随机选择时间步
        time_idx = torch.randint(0, self.trajectories[0].shape[0], (num_samples,))
        
        # 采样
        samples = torch.stack([
            self.trajectories[traj_idx[i]][time_idx[i]] 
            for i in range(num_samples)
        ])
        
        # 提取观测和动作
        obs = self.extract_obs(samples)
        actions = self.extract_actions(samples)
        
        return obs, actions
```

---

## 15. 训练流程详解

### 15.1 训练循环

```python
# rsl_rl/runners/amp_on_policy_runner.py

class AmpOnPolicyRunner:
    def learn(self, num_iterations):
        """
        主训练循环
        """
        for it in range(num_iterations):
            # 1. 收集经验
            self.collect_rollouts()
            
            # 2. 更新算法
            mean_loss = self.alg.update()
            
            # 3. 记录日志
            self.log(it, mean_loss)
            
            # 4. 保存模型
            if it % self.save_interval == 0:
                self.save_model(it)
    
    def collect_rollouts(self):
        """
        收集rollout数据
        """
        for step in range(self.num_steps_per_env):
            # 策略推理
            actions = self.policy.act(obs)
            
            # 环境交互
            obs, rewards, dones, infos = self.env.step(actions)
            
            # 存储经验
            self.storage.add_transitions(obs, actions, rewards, dones, ...)
```

### 15.2 训练监控

**TensorBoard 日志**:
```python
# 记录奖励
writer.add_scalar('Train/reward_mean', mean_reward, iteration)

# 记录损失
writer.add_scalar('Train/policy_loss', policy_loss, iteration)
writer.add_scalar('Train/value_loss', value_loss, iteration)
writer.add_scalar('Train/disc_loss', disc_loss, iteration)

# 记录Episode统计
writer.add_scalar('Episode/length', mean_length, iteration)
writer.add_scalar('Episode/termination_rate', term_rate, iteration)
```

---

## 第五部分:配置系统

## 16. 配置系统架构

### 16.1 配置类继承关系

```
BaseSceneCfg (base_config.py)
    ├── num_envs
    ├── env_spacing
    ├── robot
    ├── terrain_type
    └── height_scanner
    
BaseEnvCfg
    ├── scene: BaseSceneCfg
    ├── robot: RobotCfg
    ├── reward: RewardCfg
    ├── normalization: NormalizationCfg
    ├── commands: CommandsCfg
    ├── noise: NoiseCfg
    └── domain_rand: DomainRandCfg

TienKungWalkFlatEnvCfg (walk_cfg.py)
    └── 继承并定制所有配置
```

### 16.2 @configclass 装饰器

```python
from isaaclab.utils import configclass

@configclass
class MyTaskCfg:
    """
    使用@configclass装饰器:
    - 支持默认值
    - 类型检查
    - 易于序列化
    """
    num_envs: int = 4096
    action_scale: float = 0.25
```

---

## 17. 任务配置解析

### 17.1 任务配置文件对比

| 配置项          | walk      | run       | stand     | walk_robust | stairs_down |
| --------------- | --------- | --------- | --------- | ----------- | ----------- |
| **地形类型**    | generator | generator | plane     | generator   | stairs      |
| **步态周期**    | 0.85s     | 0.5s      | 1000s     | 0.85s       | 1.0s        |
| **腾空比例**    | 0.38      | 0.6       | 0.0       | 0.38        | 0.4         |
| **速度范围**    | -0.6–1.2m/s | 0.6-1.5m/s| 0m/s      | 0-1.5m/s    | 0-0.8m/s    |
| **领域随机化**  | 标准      | 标准      | 最小      | 增强        | 标准        |
| **Episode长度** | 20s       | 20s       | 20s       | 20s         | 30s         |

v3.0.1 的 `walk` 任务使用 `ROUGH_TERRAINS_CFG`，速度指令每 `8-12s` 重采样，其中 `40%` 的环境采样站立指令。

### 17.2 站立任务特殊配置

```python
# legged_lab/envs/tienkung/stand_cfg.py

@configclass
class GaitCfg:
    # 站立任务特殊步态参数
    gait_air_ratio_l = 0.0       # 双脚始终着地
    gait_air_ratio_r = 0.0
    gait_phase_offset_l = 0.0    # 无相位偏移
    gait_phase_offset_r = 0.0
    gait_cycle = 1000.0          # 极长周期冻结相位

@configclass
class StandRewardCfg:
    # 速度跟踪(目标为0)
    lin_vel_xy_l2 = RewTerm(func=mdp.track_lin_vel_xy_yaw_frame_exp, weight=1.5)
    
    # 强制保持直立
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-5.0)
    
    # 关节偏差分层约束
    joint_deviation_style = RewTerm(    # 强约束(yaw, ankle_roll)
        func=mdp.joint_deviation_l1, weight=-1.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*hip_yaw.*", ".*ankle_roll.*"])}
    )
    joint_deviation_mobility = RewTerm(  # 弱约束(pitch)
        func=mdp.joint_deviation_l1, weight=-0.05,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*pitch.*"])}
    )
```

---

## 18. 领域随机化实现

### 18.1 领域随机化配置

```python
@configclass
class DomainRandCfg:
    events = EventCfg(
        # 物理材质随机化
        physics_material=EventTerm(
            func=mdp.randomize_rigid_body_material,
            mode="startup",
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
                "static_friction_range": (0.6, 1.0),
                "dynamic_friction_range": (0.4, 0.8),
                "restitution_range": (0.0, 0.005),
                "num_buckets": 64,
            },
        ),
        
        # 质量随机化
        add_base_mass=EventTerm(
            func=mdp.randomize_rigid_body_mass,
            mode="startup",
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names="pelvis"),
                "mass_distribution_params": (-5.0, 5.0),
                "operation": "add",
            },
        ),
        
        # 初始状态随机化
        reset_base=EventTerm(
            func=mdp.reset_root_state_uniform,
            mode="reset",
            params={
                "pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "yaw": (-3.14, 3.14)},
                "velocity_range": {
                    "x": (-0.5, 0.5), "y": (-0.5, 0.5), "z": (-0.5, 0.5),
                    "roll": (-0.5, 0.5), "pitch": (-0.5, 0.5), "yaw": (-0.5, 0.5),
                },
            },
        ),
        
        # 关节位置随机化
        reset_robot_joints=EventTerm(
            func=mdp.reset_joints_by_scale,
            mode="reset",
            params={
                "position_range": (0.5, 1.5),
                "velocity_range": (0.0, 0.0),
            },
        ),
        
        # 推力扰动
        push_robot=EventTerm(
            func=mdp.push_by_setting_velocity,
            mode="interval",
            interval_range_s=(10.0, 15.0),
            params={"velocity_range": {"x": (-1.0, 1.0), "y": (-1.0, 1.0)}},
        ),
    )
```

### 18.2 事件触发模式

| 模式       | 触发时机               | 用途                   |
| ---------- | ---------------------- | ---------------------- |
| `startup`  | 环境初始化时           | 物理参数随机化         |
| `reset`    | 环境重置时             | 初始状态随机化         |
| `interval` | 固定时间间隔           | 推力扰动等周期性事件   |

---

## 第六部分:传感器与地形

## 19. 传感器系统

### 19.1 接触传感器

```python
# 在场景配置中定义
contact_sensor = ContactSensorCfg(
    prim_path="{ENV_REGEX_NS}/Robot/.*",
    update_period=0.0,  # 每物理步更新
    history_length=3,   # 保留3帧历史
    track_pose=False,
)
```

**使用示例**:
```python
# 获取接触力
net_forces = env.contact_sensor.data.net_forces_w_history
# Shape: (num_envs, history_length, num_bodies, 3)

# 检测脚部接触
feet_contact = torch.norm(net_forces[:, :, feet_body_ids], dim=-1) > threshold
```

### 19.2 高度扫描传感器

```python
@configclass
class HeightScannerCfg:
    enable_height_scan = True
    prim_body_name = "pelvis"       # 挂载位置
    resolution = 0.1                # 扫描分辨率(米)
    size = (1.6, 1.0)               # 扫描区域(前后,左右)
    debug_vis = False               # 可视化调试
    drift_range = (0.0, 0.0)        # 随机漂移范围
```

**工作原理**:
- 从机器人pelvis位置向下投射光线
- 检测地面高度
- 生成高度图作为观测输入

### 19.3 激光雷达

```python
@configclass
class LidarCfg:
    enable_lidar = True
    prim_body_name = "pelvis"
    offset = (0.15, 0.0, 0.6)       # 相对挂载位置
    debug_vis = True
    max_distance = 20.0             # 最大探测距离
```

**用于**: 障碍物检测、避障任务

### 19.4 深度相机

```python
# legged_lab/sensors/camera/camera_cfgs/d455_depth_config.py

TiledD455CameraCfg = TiledCameraCfg(
    data_types=["distance_to_image_plane"],
    spawn=sim_utils.PinholeCameraCfg(
        focal_length=1.88,
        horizontal_aperture=2.46,
        clipping_range=(0.1, 20.0),
    ),
    width=848,
    height=480,
    offset=TiledCameraCfg.OffsetCfg(
        pos=(0.15, 0.0, 0.6),
        rot=(1.0, 0.0, 0.0, 0.0),
    ),
)
```

**使用场景**: `walk_with_sensor` 和 `run_with_sensor` 任务

---

## 20. 地形生成

### 20.1 地形类型

TienKung-Lab 支持以下地形:

| 地形类型    | 配置变量            | 说明                   |
| ----------- | ------------------- | ---------------------- |
| plane       | `terrain_type="plane"` | 平坦地面               |
| generator   | `GRAVEL_TERRAINS_CFG` | 砾石地形(凹凸不平)     |
| generator   | `ROUGH_TERRAINS_CFG`  | 崎岖地形(更复杂)       |
| stairs      | 自定义楼梯配置      | 楼梯地形               |

### 20.2 地形生成器配置

```python
# legged_lab/terrains/terrain_generator_cfg.py

GRAVEL_TERRAINS_CFG = TerrainGeneratorCfg(
    seed=0,
    curriculum=True,                # 课程学习
    size=(8.0, 8.0),                # 地形块大小
    border_width=20.0,
    num_rows=10,
    num_cols=20,
    horizontal_scale=0.1,
    vertical_scale=0.005,
    slope_threshold=0.75,
    
    # 地形难度分布
    difficulty_range=(0.0, 1.0),
    terrain_proportions={
        "flat": 0.2,
        "pyramid_sloped": 0.2,
        "random_rough": 0.2,
        "hf_pyramid_slope": 0.1,
        "hf_pyramid_slope_inv": 0.1,
        "pyramid_stairs": 0.1,
        "pyramid_stairs_inv": 0.1,
    },
)
```

### 20.3 课程学习

```python
def update_terrain_levels(self, env_ids):
    """
    根据性能更新地形难度
    
    规则:
    - 表现好: 增加难度
    - 表现差: 降低难度
    """
    # 计算性能指标
    distance = torch.norm(self.robot.data.root_pos_w[env_ids, :2] - self.terrain_origins[env_ids, :2], dim=1)
    
    # 成功: 距离 > 某阈值
    move_up = distance > terrain_distance_threshold
    
    # 更新难度等级
    self.terrain_levels[env_ids] += torch.where(move_up, 1, -1)
    self.terrain_levels[env_ids] = torch.clip(self.terrain_levels[env_ids], 0, max_level)
    
    return {"terrain_level": self.terrain_levels.float().mean().item()}
```

---

## 第七部分:高级主题

## 21. 自定义任务开发

### 21.1 创建新任务步骤

**Step 1: 创建配置文件**

```python
# legged_lab/envs/tienkung/my_task_cfg.py

@configclass
class MyTaskGaitCfg:
    gait_air_ratio_l = 0.5
    gait_air_ratio_r = 0.5
    gait_phase_offset_l = 0.5
    gait_phase_offset_r = 0.0
    gait_cycle = 0.7

@configclass
class MyTaskRewardCfg:
    # 自定义奖励组合
    track_velocity = RewTerm(func=mdp.track_lin_vel_xy_yaw_frame_exp, weight=2.0)
    # ...

@configclass
class MyTaskEnvCfg:
    device = "cuda:0"
    scene = BaseSceneCfg(
        num_envs=4096,
        robot=TIENKUNG2PRO_CFG,
        terrain_type="generator",
        terrain_generator=ROUGH_TERRAINS_CFG,
    )
    robot = RobotCfg(...)
    reward = MyTaskRewardCfg()
    gait = MyTaskGaitCfg()
    # ...

@configclass
class MyTaskAgentCfg(RslRlOnPolicyRunnerCfg):
    experiment_name = "my_task"
    # AMP参数
    amp_motion_files = ["legged_lab/envs/tienkung/datasets/motion_amp_expert/my_expert.txt"]
    # ...
```

**Step 2: 注册任务**

```python
# legged_lab/envs/__init__.py

from legged_lab.envs.tienkung.my_task_cfg import MyTaskEnvCfg, MyTaskAgentCfg

task_registry.register(
    "my_task", 
    TienKungEnv, 
    MyTaskEnvCfg(), 
    MyTaskAgentCfg()
)
```

**Step 3: 训练**

```bash
python legged_lab/scripts/train.py --robot=pro --task=my_task --headless --num_envs=4096
```

### 21.2 自定义奖励函数

```python
# legged_lab/mdp/rewards.py

def my_custom_reward(env: TienKungEnv) -> torch.Tensor:
    """
    自定义奖励函数
    
    参数:
        env: TienKungEnv实例
    
    返回:
        reward: (num_envs,) 奖励值
    """
    # 访问环境状态
    robot = env.robot
    lin_vel = robot.data.root_lin_vel_b
    
    # 计算奖励
    reward = torch.exp(-torch.sum(torch.square(lin_vel[:, :2]), dim=1))
    
    return reward
```

---

## 22. 性能优化指南

### 22.1 GPU利用率优化

**策略1: 增加并行环境数**
```bash
# 从4096增加到8192(如显存允许)
python legged_lab/scripts/train.py --task=walk --num_envs=8192 --headless
```

**策略2: 启用TF32加速**
```python
# 在train.py中已启用
torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True
torch.backends.cudnn.benchmark = True
```

**策略3: 使用多GPU**
```bash
torchrun --standalone --nnodes=1 --nproc_per_node=2 \
    legged_lab/scripts/train.py --task=walk --distributed --num_envs=2048
```

### 22.2 训练速度优化

| 优化项                | 加速比 | 说明                           |
| --------------------- | ------ | ------------------------------ |
| Headless模式          | 2-3x   | 关闭GUI渲染                    |
| 增加decimation        | 1.5x   | 减少控制频率(谨慎使用)         |
| 减少观测历史长度      | 1.2x   | 从10降到5(可能影响性能)        |
| 使用混合精度训练      | 1.3x   | 需要代码修改                   |

### 22.3 内存优化

```python
# 减少观测历史
actor_obs_history_length = 5  # 默认10

# 减少episode长度
max_episode_length_s = 10.0  # 默认20.0

# 减少并行环境
num_envs = 2048  # 默认4096
```

---

## 23. 调试技巧

### 23.1 可视化调试

**启用传感器可视化**:
```python
# 在配置文件中
height_scanner = HeightScannerCfg(
    enable_height_scan=True,
    debug_vis=True,  # 启用可视化
)

lidar = LidarCfg(
    enable_lidar=True,
    debug_vis=True,
)
```

**启用命令可视化**:
```python
commands = CommandsCfg(
    debug_vis=True,  # 显示速度命令箭头
)
```

### 23.2 日志调试

```python
# 在TienKungEnv中添加打印
def step(self, actions):
    # ...
    if self.sim_step_counter % 1000 == 0:
        print(f"Step: {self.sim_step_counter}")
        print(f"Reward: {reward_buf.mean().item():.3f}")
        print(f"Episode Length: {self.episode_length_buf.float().mean().item():.1f}")
```

### 23.3 奖励调试

```python
# 检查各项奖励的贡献
reward_terms = self.reward_manager.compute_individual_terms(self.step_dt)

for name, value in reward_terms.items():
    print(f"{name}: {value.mean().item():.4f}")
```

### 23.4 常见问题排查

**问题1: 机器人持续摔倒**
```python
# 检查:
# 1. 初始化是否合理
print("Joint init:", env.robot.data.default_joint_pos)

# 2. 动作尺度是否过大
print("Action scale:", env.action_scale)

# 3. 奖励权重是否合理
print("Reward weights:", env.cfg.reward)
```

**问题2: 训练不收敛**
```python
# 检查:
# 1. 学习率
print("Learning rate:", agent_cfg.algorithm.learning_rate)

# 2. AMP判别器损失
# 应该在0.69附近(随机猜测)
print("Disc loss:", disc_loss)

# 3. 专家数据是否加载
print("Expert samples:", len(amp_loader.trajectories))
```

---

## 附录

### A. 配置参数速查表

| 参数类别       | 关键参数                  | 典型值        |
| -------------- | ------------------------- | ------------- |
| **环境**       | num_envs                  | 4096          |
|                | max_episode_length_s      | 20.0          |
|                | action_scale              | 0.25          |
| **训练**       | learning_rate             | 1e-3          |
|                | num_learning_epochs       | 5             |
|                | num_mini_batches          | 4             |
|                | clip_param                | 0.2           |
| **AMP**        | amp_reward_coef           | 0.3           |
|                | amp_task_reward_lerp      | 0.7           |
|                | amp_discr_hidden_dims     | [1024,512,256]|
| **步态**       | gait_cycle (walk)         | 0.85          |
|                | gait_cycle (run)          | 0.5           |
|                | gait_air_ratio            | 0.38/0.6      |

### B. 文件路径速查表

| 用途               | 路径                                         |
| ------------------ | -------------------------------------------- |
| **训练脚本**       | `legged_lab/scripts/train.py`                |
| **测试脚本**       | `legged_lab/scripts/play.py`                 |
| **Sim2Sim**        | `legged_lab/scripts/sim2sim.py`              |
| **环境实现**       | `legged_lab/envs/tienkung/tienkung_env.py`   |
| **奖励函数**       | `legged_lab/mdp/rewards.py`                  |
| **任务配置**       | `legged_lab/envs/tienkung/*_cfg.py`          |
| **AMP算法**        | `rsl_rl/algorithms/amp_ppo.py`               |
| **专家数据**       | `legged_lab/envs/tienkung/datasets/motion_amp_expert/` |
| **训练日志**       | `logs/{task_name}/{timestamp}/`              |

---

<div align="center">
  <b>🚀 开始您的人形机器人强化学习之旅!</b>
  <br><br>
  Made with ❤️ by Loong
</div>
