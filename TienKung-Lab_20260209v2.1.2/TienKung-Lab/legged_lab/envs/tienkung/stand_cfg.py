# Copyright (c) 2021-2024, The RSL-RL Project Developers.
# All rights reserved.
# Original code is licensed under the BSD-3-Clause license.

# Copyright (c) 2025-2026, The TienKung-Lab Project Developers.
# All rights reserved.
# Modifications are licensed under the BSD-3-Clause license.

import math

from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import (  # noqa:F401
    RslRlOnPolicyRunnerCfg,
    RslRlPpoActorCriticCfg,
    RslRlPpoAlgorithmCfg,
)

import legged_lab.mdp as mdp
from legged_lab.assets.tienkung2_lite import TIENKUNG2LITE_CFG
from legged_lab.envs.base.base_config import (
    ActionDelayCfg,
    BaseSceneCfg,
    CommandRangesCfg,
    CommandsCfg,
    DomainRandCfg,
    EventCfg,
    HeightScannerCfg,
    NoiseCfg,
    NoiseScalesCfg,
    NormalizationCfg,
    ObsScalesCfg,
    PhysxCfg,
    RobotCfg,
    SimCfg,
)
from legged_lab.terrains import GRAVEL_TERRAINS_CFG

@configclass
class GaitCfg:
    # For standing task, we set gait parameters to represent a static state
    gait_air_ratio_l: float = 0.0         # No swing phase (always stance)
    gait_air_ratio_r: float = 0.0         # No swing phase (always stance)
    # Symmetry is key for standing. No phase offset between legs.
    gait_phase_offset_l: float = 0.0      # Both legs in sync
    gait_phase_offset_r: float = 0.0      # Both legs in sync
    gait_cycle: float = 1000.0            # Very long cycle to freeze the phase inputs

@configclass
class StandRewardCfg:
    # -- Task Options --
    # Track 0 linear velocity (Stop)
    lin_vel_xy_l2 = RewTerm(
        func=mdp.track_lin_vel_xy_yaw_frame_exp,
        weight=1.5,
        params={"std": 0.5}
    )
    # Track 0 angular velocity
    ang_vel_z_l2 = RewTerm(
        func=mdp.track_ang_vel_z_world_exp,
        weight=1.0,
        params={"std": 0.5}
    )
    
    # Stay upright (Penalize tilt)
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-5.0)

    # -- Regulation --
    # 1. 强力纠正：防止内八字(Yaw)和崴脚(Ankle Roll)
    # 稍微降低权重，防止初始时刻为了纠正姿态产生剧烈力矩导致弹跳
    joint_deviation_style = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-1.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*hip_yaw.*", ".*ankle_roll.*"])},
    )

    # 2. 灵活约束：允许屈膝、迈步、调整重心 (Pitch轴)
    # 这些自由度是机器人平衡和耗散动能的主要手段，给予极低惩罚
    joint_deviation_mobility = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.05,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*pitch.*"])},
    )
    
    # 3. 中等约束：上肢与大腿开合 (Hip Roll)
    # 允许一定程度的侧向平衡调节，但平时应保持收拢
    joint_deviation_upper = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.5,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["shoulder.*", "elbow.*", ".*hip_roll.*"])},
    )

    # Smoothness / Energy
    action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.01)
    energy = RewTerm(func=mdp.energy, weight=-0.005)

    # -- Safety / Constraints --
    termination_penalty = RewTerm(func=mdp.is_terminated, weight=-200.0)
    dof_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-5.0)
    undesired_contacts = RewTerm(
        func=mdp.undesired_contacts,
        weight=-1.0,
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_sensor", body_names=["knee_pitch.*", "shoulder_roll.*", "elbow_pitch.*", "pelvis"]
            ),
            "threshold": 1.0,
        },
    )
    # Penalize feet sliding (Encourage stepping instead of sliding to stop)
    feet_slide = RewTerm(
        func=mdp.feet_slide,
        weight=-1.0,
        params={
            "sensor_cfg": SceneEntityCfg("contact_sensor", body_names="ankle_roll.*"),
            "asset_cfg": SceneEntityCfg("robot", body_names="ankle_roll.*"),
        },
    )

@configclass
class TienKungStandFlatEnvCfg:
    # Required by TienKungEnv even if unused for standing
    amp_motion_files_display = ["legged_lab/envs/tienkung/datasets/motion_visualization/walk.txt"]
    
    device: str = "cuda:0"
    scene: BaseSceneCfg = BaseSceneCfg(
        max_episode_length_s=20.0,
        num_envs=4096,
        env_spacing=2.5,
        robot=TIENKUNG2LITE_CFG,
        terrain_type="plane", # Changed to plane for standing task
        terrain_generator=None,
        max_init_terrain_level=5,
        height_scanner=HeightScannerCfg(
            enable_height_scan=False,
            prim_body_name="pelvis",
            resolution=0.1,
            size=(1.6, 1.0),
            debug_vis=False,
            drift_range=(0.0, 0.0),
        ),
    )
    robot: RobotCfg = RobotCfg(
        actor_obs_history_length=10,
        critic_obs_history_length=10,
        action_scale=0.25,
        terminate_contacts_body_names=["knee_pitch.*", "shoulder_roll.*", "elbow_pitch.*", "pelvis"],
        feet_body_names=["ankle_roll.*"],
    )
    reward = StandRewardCfg()
    gait = GaitCfg()
    normalization: NormalizationCfg = NormalizationCfg(
        obs_scales=ObsScalesCfg(
            lin_vel=1.0,
            ang_vel=1.0,
            projected_gravity=1.0,
            commands=1.0,
            joint_pos=1.0,
            joint_vel=1.0,
            actions=1.0,
            height_scan=1.0,
        ),
        clip_observations=100.0,
        clip_actions=100.0,
        height_scan_offset=0.5,
    )
    commands: CommandsCfg = CommandsCfg(
        resampling_time_range=(10.0, 10.0),
        rel_standing_envs=1.0, # All standing
        rel_heading_envs=0.0,
        heading_command=False,
        heading_control_stiffness=0.5,
        debug_vis=True,
        ranges=CommandRangesCfg(
            lin_vel_x=(0.0, 0.0), 
            lin_vel_y=(0.0, 0.0), 
            ang_vel_z=(0.0, 0.0), 
            heading=(0.0, 0.0)
        ),
    )
    noise: NoiseCfg = NoiseCfg(
        add_noise=True,
        noise_scales=NoiseScalesCfg(
            lin_vel=0.1, # Reduced noise for standing
            ang_vel=0.1,
            projected_gravity=0.05,
            joint_pos=0.01,
            joint_vel=1.5,
            height_scan=0.1,
        ),
    )
    domain_rand: DomainRandCfg = DomainRandCfg(
        events=EventCfg(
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
            add_base_mass=EventTerm(
                func=mdp.randomize_rigid_body_mass,
                mode="startup",
                params={
                    "asset_cfg": SceneEntityCfg("robot", body_names="pelvis"),
                    "mass_distribution_params": (-5.0, 5.0),
                    "operation": "add",
                },
            ),
            reset_base=EventTerm(
                func=mdp.reset_root_state_uniform,
                mode="reset",
                params={
                    "pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "z": (0.05, 0.1), "yaw": (-3.14, 3.14)},
                    "velocity_range": {
                        # 降低初始速度范围，先确保机器人能学会站立，再逐步增加难度
                        "x": (-0.5, 0.5),
                        "y": (-0.5, 0.5),
                        "z": (-0.2, 0.2),
                        "roll": (-0.2, 0.2),
                        "pitch": (-0.2, 0.2),
                        "yaw": (-0.2, 0.2),
                    },
                },
            ),
            reset_robot_joints=EventTerm(
                func=mdp.reset_joints_by_scale,
                mode="reset",
                params={
                    "position_range": (0.9, 1.1),
                    # 降低初始关节速度随机性
                    "velocity_range": (-0.5, 0.5),
                },
            ),
            push_robot=EventTerm(
                func=mdp.push_by_setting_velocity,
                mode="interval",
                interval_range_s=(5.0, 10.0), # Frequent pushes for robust standing
                params={"velocity_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5)}}, # Reduced velocity to ensure recovery is physically possible without stepping
            ),
        ),
        action_delay=ActionDelayCfg(enable=False, params={"max_delay": 5, "min_delay": 0}),
    )
    sim: SimCfg = SimCfg(dt=0.005, decimation=4, physx=PhysxCfg(gpu_max_rigid_patch_count=10 * 2**15))
    
    def __post_init__(self):
        # Apply strict standing pose
        self.scene.robot.init_state.joint_pos = {
            "hip_roll_l_joint": 0.0,
            "hip_pitch_l_joint": -0.25,
            "hip_yaw_l_joint": 0.0,
            "knee_pitch_l_joint": 0.6,
            "ankle_pitch_l_joint": -0.2,
            "ankle_roll_l_joint": 0.0,
            "hip_roll_r_joint": 0.0,
            "hip_pitch_r_joint": -0.25,
            "hip_yaw_r_joint": 0.0,
            "knee_pitch_r_joint": 0.6,
            "ankle_pitch_r_joint": -0.2,
            "ankle_roll_r_joint": 0.0,
            "shoulder_pitch_l_joint": 0.0,
            "shoulder_roll_l_joint": 0.2,
            "shoulder_yaw_l_joint": 0.0,
            "elbow_pitch_l_joint": -0.3,
            "shoulder_pitch_r_joint": 0.0,
            "shoulder_roll_r_joint": -0.2,
            "shoulder_yaw_r_joint": 0.0,
            "elbow_pitch_r_joint": -0.3,
        }

@configclass
class TienKungStandAgentCfg(RslRlOnPolicyRunnerCfg):
    seed = 42
    device = "cuda:0"
    num_steps_per_env = 24
    max_iterations = 20000 # Less iterations might be needed for standing
    empirical_normalization = False
    policy = RslRlPpoActorCriticCfg(
        class_name="ActorCritic",
        init_noise_std=1.0,
        noise_std_type="scalar",
        actor_hidden_dims=[512, 256, 128],
        critic_hidden_dims=[512, 256, 128],
        activation="elu",
    )
    algorithm = RslRlPpoAlgorithmCfg(
        class_name="PPO",
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.005,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=1.0e-3,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
        normalize_advantage_per_mini_batch=True,
    )
    clip_actions = None
    save_interval = 100
    runner_class_name = "OnPolicyRunner" # Changed from AmpOnPolicyRunner
    experiment_name = "stand"
    run_name = ""
    logger = "tensorboard"
    neptune_project = "stand"
    wandb_project = "stand"
    resume = False
    load_run = ".*"
    load_checkpoint = "model_.*.pt"
