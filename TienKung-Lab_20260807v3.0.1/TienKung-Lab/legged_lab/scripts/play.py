# Copyright (c) 2021-2024, The RSL-RL Project Developers.
# All rights reserved.
# Original code is licensed under the BSD-3-Clause license.
#
# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# Copyright (c) 2025-2026, The Legged Lab Project Developers.
# All rights reserved.
#
# Copyright (c) 2025-2026, The TienKung-Lab Project Developers.
# All rights reserved.
# Modifications are licensed under the BSD-3-Clause license.
#
# This file contains code derived from the RSL-RL, Isaac Lab, and Legged Lab Projects,
# with additional modifications by the TienKung-Lab Project,
# and is distributed under the BSD-3-Clause license.

import argparse
import os

import torch
from isaaclab.app import AppLauncher

from legged_lab.utils import task_registry
from rsl_rl.runners import AmpOnPolicyRunner, OnPolicyRunner

# local imports
import legged_lab.utils.cli_args as cli_args  # isort: skip

# add argparse arguments
parser = argparse.ArgumentParser(description="Train an RL agent with RSL-RL.")
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument("--num_envs", type=int, default=None, help="Number of environments to simulate.")
parser.add_argument("--seed", type=int, default=None, help="Seed used for the environment")
parser.add_argument("--robot", type=str,choices=('lite','plus','pro'), default=None, help="Robot ID to use for the environment")

# append RSL-RL cli arguments
cli_args.add_rsl_rl_args(parser)
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
args_cli, hydra_args = parser.parse_known_args()
# Start camera rendering
if "sensor" in args_cli.task:
    args_cli.enable_cameras = True

# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

from isaaclab_rl.rsl_rl import export_policy_as_jit, export_policy_as_onnx
from isaaclab_tasks.utils import get_checkpoint_path
from isaaclab.markers import VisualizationMarkers, VisualizationMarkersCfg
from isaaclab.sim.spawners import PreviewSurfaceCfg, SphereCfg, ConeCfg

from legged_lab.envs import *  # noqa:F401, F403
from legged_lab.utils.cli_args import update_rsl_rl_cfg
from legged_lab.assets.tienkung2_lite import TIENKUNG2LITE_CFG
from legged_lab.assets.tienkung2_pro import TIENKUNG2PRO_CFG
from legged_lab.assets.tienkung2_plus import TIENKUNG2PLUS_CFG
import carb
import omni


def quat_from_vector(v, up=torch.tensor([0., 0., 1.])):
    # v: (N, 3)
    # up: (3,)
    # returns: (N, 4) (w, x, y, z)
    
    # Normalize v
    v_norm = torch.norm(v, dim=-1, keepdim=True)
    v = v / (v_norm + 1e-6)
    
    up = up.to(v.device).expand_as(v)
    
    dot = torch.sum(up * v, dim=-1, keepdim=True)
    
    # Cross product
    cross = torch.linalg.cross(up, v)
    
    # q = [1 + dot, cross.x, cross.y, cross.z]
    w = 1 + dot
    q = torch.cat([w, cross], dim=-1)
    
    # Normalize
    q = q / (torch.norm(q, dim=-1, keepdim=True) + 1e-6)
    
    return q


class PerturbationController:
    def __init__(self, env):
        self.env = env
        self._appwindow = omni.appwindow.get_default_app_window()
        self._input = carb.input.acquire_input_interface()
        self._keyboard = self._appwindow.get_keyboard()
        self._input.subscribe_to_keyboard_events(self._keyboard, self._on_keyboard_event)

        self.key_map = {
            carb.input.KeyboardInput.MINUS: ("pelvis", [160, 0, 0]),  # Forward
            carb.input.KeyboardInput.EQUAL: ("pelvis", [-160, 0, 0]),  # Backward
            carb.input.KeyboardInput.LEFT_BRACKET: ("pelvis", [0, 160, 0]),  # Left
            carb.input.KeyboardInput.RIGHT_BRACKET: ("pelvis", [0, -160, 0]),  # Right
            
            carb.input.KeyboardInput.Q: ("shoulder_roll_l_link", [0, 160, 0]), # Left Arm Push
            carb.input.KeyboardInput.A: ("shoulder_roll_r_link", [0, -160, 0]), # Right Arm Push
            carb.input.KeyboardInput.B: ("pelvis", [200, 0, 0]), # Kick
        }

        self.body_indices = {}
        # Pre-fetch body indices
        # We need to search for bodies. 
        # Note: find_bodies returns (indices, names)
        all_body_names = ["pelvis", "shoulder_roll_l_link", "shoulder_roll_r_link"]
        for name in all_body_names:
             ids, _ = env.robot.find_bodies(name_keys=[name])
             if len(ids) > 0:
                 self.body_indices[name] = ids[0]

        self.pressed_keys = set()
        self.current_speed = 0.0  # Current forward velocity (m/s)
        
        self._create_ui()

    def _create_ui(self):
        import omni.ui as ui
        self._window = ui.Window("Perturbation Control", width=300, height=250, visible=True)
        with self._window.frame:
            with ui.VStack(height=0, spacing=5, style={"margin": 10}):
                ui.Label("Keyboard Shortcuts", height=25, style={"color": 0xFFFFFF00, "font_size": 18})
                
                self._speed_label = ui.Label("Speed: 0.0 m/s", height=25, style={"color": 0xFF00FF00, "font_size": 16})
                
                txt = (
                    "UP    : Speed +0.2 m/s\n"
                    "DOWN  : Speed -0.2 m/s\n\n"
                    "-   : Forward Force (80N)\n"
                    "=   : Backward Force (80N)\n"
                    "[   : Left Force (80N)\n"
                    "]   : Right Force (80N)\n\n"
                    "Q   : Push Left Shoulder(80N)\n"
                    "A   : Push Right Shoulder(80N)\n"
                    "B   : Kick (200N)\n"
                    "P   : Random Perturbation"
                )
                ui.Label(txt, style={"font_size": 14})
        
        # Visualization
        self.marker_cfg = VisualizationMarkersCfg(
            prim_path="/World/Visuals/ForceMarkers",
            markers={
                "force": ConeCfg(
                    radius=0.04,
                    height=0.5,
                    visual_material=PreviewSurfaceCfg(diffuse_color=(1.0, 0.0, 0.0)),
                )
            },
        )
        self.markers = VisualizationMarkers(self.marker_cfg)

    def _on_keyboard_event(self, event, *args):
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:
            if event.input == carb.input.KeyboardInput.UP:
                self.current_speed = min(1.2, self.current_speed + 0.2)
            elif event.input == carb.input.KeyboardInput.DOWN:
                self.current_speed = max(-0.6, self.current_speed - 0.2)
            else:
                self.pressed_keys.add(event.input)
        elif event.type == carb.input.KeyboardEventType.KEY_RELEASE:
            if event.input in self.pressed_keys:
                self.pressed_keys.remove(event.input)
        return True

    def update(self):
        # Apply current speed to all environments
        self.env.command_generator.command[:, 0] = self.current_speed
        # Update UI speed label
        if hasattr(self, '_speed_label') and self._speed_label.visible:
            self._speed_label.text = f"Speed: {self.current_speed:.1f} m/s"
        
        forces = torch.zeros((self.env.num_envs, self.env.robot.num_bodies, 3), device=self.env.device)
        active_positions = []
        active_forces = []

        for key in self.pressed_keys:
            if key in self.key_map:
                body_name, force_vec = self.key_map[key]
                if body_name in self.body_indices:
                    body_idx = self.body_indices[body_name]
                    f_tensor = torch.tensor(force_vec, device=self.env.device, dtype=torch.float32)
                    forces[:, body_idx, :] += f_tensor
                    
                    # Collect positions for visualization (just use env 0 for simplicity or all)
                    # Visualizing for all envs might be too much, let's visualize for env 0
                    pos = self.env.robot.data.body_pos_w[0, body_idx, :]
                    active_positions.append(pos)
                    active_forces.append(f_tensor)
            
            elif key == carb.input.KeyboardInput.P:
                # Random perturbation
                # Pick a random body from our list
                import random
                names = list(self.body_indices.keys())
                if names:
                    name = random.choice(names)
                    body_idx = self.body_indices[name]
                    # Random force
                    force_vec = torch.randn(3, device=self.env.device) * 200
                    forces[:, body_idx, :] += force_vec
                    
                    pos = self.env.robot.data.body_pos_w[0, body_idx, :]
                    active_positions.append(pos)
                    active_forces.append(force_vec)

        self.env.set_interactive_forces(forces)
        
        # Update markers
        if len(active_positions) > 0:
            locations = torch.stack(active_positions)
            forces_vecs = torch.stack(active_forces)
            
            # Compute orientations
            orientations = quat_from_vector(forces_vecs)
            
            # Offset locations
            # Cone height is 0.5
            # Center is at 0.25 from base.
            # We want base at 'locations'.
            # So we move center by 0.25 along force direction.
            
            dirs = forces_vecs / (torch.norm(forces_vecs, dim=-1, keepdim=True) + 1e-6)
            locations = locations + dirs * 0.25
            
            self.markers.visualize(translations=locations, orientations=orientations)
        else:
            # self.markers.visualize(translations=torch.empty(0, 3, device=self.env.device))
            # Isaac Lab visualizer does not support 0 markers, so we move it far away
            self.markers.visualize(translations=torch.tensor([[0.0, 0.0, -100.0]], device=self.env.device))



def play():
    runner: OnPolicyRunner
    env_cfg: BaseEnvCfg  # noqa:F405

    env_class_name = args_cli.task
    env_cfg, agent_cfg = task_registry.get_cfgs(env_class_name)

    env_cfg.noise.add_noise = False
    env_cfg.domain_rand.events.push_robot = None
    env_cfg.scene.max_episode_length_s = 40.0
    env_cfg.scene.num_envs = 50
    env_cfg.scene.env_spacing = 2.5
    env_cfg.commands.rel_standing_envs = 0.0
    env_cfg.commands.ranges.lin_vel_x = (0.0, 0.0)
    env_cfg.commands.ranges.lin_vel_y = (0.0, 0.0)
    env_cfg.scene.height_scanner.drift_range = (0.0, 0.0)

    if env_class_name == "stairs_down":
        env_cfg.max_dist_from_origin=2.5
        env_cfg.scene.terrain_generator.num_rows = 1
        env_cfg.scene.terrain_generator.num_cols = 1
        env_cfg.scene.terrain_generator.curriculum = False
        env_cfg.scene.terrain_generator.difficulty_range = (0.4, 0.4)
    else:
        env_cfg.scene.terrain_generator = None
        env_cfg.scene.terrain_type = "plane"
        

    if args_cli.num_envs is not None:
        env_cfg.scene.num_envs = args_cli.num_envs

    agent_cfg = update_rsl_rl_cfg(agent_cfg, args_cli)
    env_cfg.scene.seed = agent_cfg.seed
    if args_cli.robot is not None:
        if args_cli.robot == 'lite':
            env_cfg.scene.robot = TIENKUNG2LITE_CFG
        elif args_cli.robot == 'plus':
            env_cfg.scene.robot = TIENKUNG2PLUS_CFG
        elif args_cli.robot == 'pro':
            env_cfg.scene.robot = TIENKUNG2PRO_CFG
        else:
            raise ValueError(f"Unknown robot ID: {args_cli.robot}")

    env_class = task_registry.get_task_class(env_class_name)
    env = env_class(env_cfg, args_cli.headless)

    log_root_path = os.path.join("logs", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Loading experiment from directory: {log_root_path}")
    resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)
    log_dir = os.path.dirname(resume_path)

    runner_class: OnPolicyRunner | AmpOnPolicyRunner = eval(agent_cfg.runner_class_name)
    runner = runner_class(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    runner.load(resume_path, load_optimizer=False)

    policy = runner.get_inference_policy(device=env.device)

    export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
    export_policy_as_jit(runner.alg.policy, runner.obs_normalizer, path=export_model_dir, filename="policy.pt")
    export_policy_as_onnx(
        runner.alg.policy, normalizer=runner.obs_normalizer, path=export_model_dir, filename="policy.onnx"
    )

    if not args_cli.headless:
        from legged_lab.utils.keyboard import Keyboard

        keyboard = Keyboard(env)  # noqa:F841
        perturbation_controller = PerturbationController(env)

    obs, _ = env.get_observations()

    while simulation_app.is_running():
        if not args_cli.headless:
            perturbation_controller.update()

        with torch.inference_mode():
            actions = policy(obs)
            obs, _, _, _ = env.step(actions)


if __name__ == "__main__":
    play()
    simulation_app.close()
