# TienKung2Pro_GMR 使用说明

**版本**: v1.3.0
**更新日期**: 2026-02-28
**适配机型**: 天工无疆（Pro）

## 1. 运动重定向

### 1.1 什么是运动重定向

**运动重定向（Motion Retargeting）** 是指将人类运动数据（如 SMPLX 模型）转换为机器人关节轨迹的过程。这使得机器人可以模仿真实人类的自然运动。

**数据流程**：

```
AMASS/OMOMO 等数据集 (SMPLX) 
    ↓
GMR 重定向工具
    ↓
机器人关节数据 (.pkl)
    ↓
TienKung-Lab 数据转换
    ↓
专家数据 (.txt) → AMP 训练
```

### 1.2 准备工作

#### 1.2.1 环境与代码准备（推荐按此顺序）

```bash
# 1) 创建并进入 conda 环境（必须）
source ~/.bashrc
conda create -n env_gmr python=3.10
conda activate env_gmr

# 2) 进入 GMR 工具目录
mkdir GMR
cd GMR

# 3) 解压项目代码 TienKung2Pro_GMR_v1.3.zip 根据具体情况版本号会有变化
unzip TienKung2Pro_GMR_v1.3.zip

# 4) 安装当前工具包
cd TienKung2Pro_GMR
pip install -e .
```
**参考资源**：

- [GMR GitHub](https://github.com/YanjieZe/GMR)

#### 1.2.2 准备 SMPL-X 模型文件

GMR 会默认从 `assets/body_models/smplx` 读取模型，此版本已经内置模型。若本地模型在其他位置（例如 `~/models/smplx`），执行：

```bash
cd ~/GMR/TienKung2Pro_GMR
mkdir -p assets/body_models
ln -s ~/models/smplx assets/body_models/smplx
```
#### 1.2.3 下载动作数据

- 访问 [AMASS 官网](https://amass.is.tue.mpg.de/)
- 注册并下载 SMPLX 格式的运动数据
- 例如：`0007_Walking001_poses.npz`

> 说明：如果你的原始 `.npz` 是 `poses/trans/mocap_framerate` 这种 AMASS/SMPL 风格，需先做一步格式转换（见 1.3.1）。

### 1.3 运动重定向流程

#### 1.3.1 步骤 1：将 `poses` 格式转换为 `smplx_to_robot` 所需格式

当源数据里有 `poses` 字段、没有 `pose_body``root_orient` 时，先执行：

```bash
source ~/.bashrc
conda activate env_gmr
cd ~/GMR/TienKung2Pro_GMR

python scripts/smpl_to_smplx.py \
    --input_file ~/GMR/input/RecoveryStepping_30_0_04_poses.npz \
    --output_file ~/GMR/output/RecoveryStepping_30_0_04_smplx.npz
```

如果你下载的数据本身已经包含 `pose_body``root_orient``trans`，可跳过本步。

#### 1.3.2 步骤 2：SMPL-X → 天工机器人 `.pkl`

使用 GMR 工具将 SMPLX 数据转换为天工行者机器人的关节数据：

```bash
source ~/.bashrc
conda activate env_gmr
cd ~/GMR/TienKung2Pro_GMR

# 运行重定向脚本
python scripts/smplx_to_robot.py \
    --robot tienkung \
    --smplx_file dataset/0007_Walking001_poses.npz \
    --save_path dataset/0007_Walking001_poses.pkl \
    --rate_limit
```

#### 1.3.3 步骤 3：先在 GMR 里直接可视化验证

```bash
source ~/.bashrc
conda activate env_gmr
cd ~/GMR/TienKung2Pro_GMR

python scripts/vis_robot_motion.py \
    --robot tienkung \
    --robot_motion_path dataset/0007_Walking001_poses.pkl
```

确认机器人动作正常后，再进入 TienKung-Lab 后续流程。

#### 1.3.4 步骤 4：转换为 TienKung-Lab 可视化数据
请注意参考TienKung-Lab下docs内文档，进入Lab需要的conda环境。

```bash
cd ~/GTM/soft/TienKung-Lab
conda activate env_isaaclab

# 转换为可视化格式
python legged_lab/scripts/gmr_data_conversion.py \
    --input_pkl ~/GMR/TienKung2Pro_GMR/dataset/0007_Walking001_poses.pkl \
    --output_txt legged_lab/envs/tienkung/datasets/motion_visualization/0007_Walking001_poses.txt
```

**数据字段说明**：

- 可视化数据包含：`[root_pos, root_rot, dof_pos, root_lin_vel, root_ang_vel, dof_vel]`

#### 1.3.5 步骤 5：配置并可视化动作

修改配置文件以使用新的运动数据，以walk举例：

```python
# 在 legged_lab/envs/tienkung/walk_cfg.py 中修改
amp_motion_files_display = [
    "legged_lab/envs/tienkung/datasets/motion_visualization/0007_Walking001_poses.txt"
]
```

然后运行可视化：

```bash
python legged_lab/scripts/play_amp_animation.py --task=walk --num_envs=1
```

#### 1.3.6 步骤 6：生成专家数据

```bash
# 从可视化数据生成专家数据（用于 AMP 训练）
python legged_lab/scripts/play_amp_animation.py \
    --task=walk \
    --num_envs=1 \
	--headless \
    --save_path legged_lab/envs/tienkung/datasets/motion_amp_expert/custom_expert.txt \
    --fps 30.0
```

**数据字段说明**：

- 专家数据包含：`[dof_pos, dof_vel, end-effector pos]`

#### 1.3.7 步骤 7：使用专家数据训练

修改配置文件以使用新的专家数据：

```python
# 在 legged_lab/envs/tienkung/walk_cfg.py 中修改
amp_motion_files = ["legged_lab/envs/tienkung/datasets/motion_amp_expert/custom_expert.txt"]
```

然后开始训练：

```bash
python legged_lab/scripts/train.py \
    --robot=pro \
    --task=walk \
    --headless \
    --num_envs=4096
```

### 1.4 运动重定向注意事项

1. **数据质量**：

   - 确保源运动数据质量良好（无抖动、无异常姿态）
   - 运动速度和机器人的物理能力匹配
2. **关节映射**：

   - 检查 GMR 中天工行者机器人的关节映射是否正确
   - 不同机型（Lite/Plus/Pro）因为腰部以下同构，如果没有精细手部动作，可用同样的映射
3. **数据采样率**：

   - 推荐使用 30 FPS 的专家数据
   - 过高或过低的采样率可能影响训练效果

4. **快速排障**：

   - 推荐使用vscode+Coplit进行debug


