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
import sys

import mujoco
import mujoco_viewer
import numpy as np
import torch
import glfw
import time

# Monkey patch mujoco_viewer to add custom overlay
if not hasattr(mujoco_viewer.MujocoViewer, '_original_create_overlay'):
    mujoco_viewer.MujocoViewer._original_create_overlay = mujoco_viewer.MujocoViewer._create_overlay

def _patched_create_overlay(self):
    self._original_create_overlay()
    # Left panel for Status
    if hasattr(self, 'user_overlay_message'):
        topleft = mujoco.mjtGridPos.mjGRID_TOPLEFT
        if topleft not in self._overlay:
            self._overlay[topleft] = ["", ""]
        self._overlay[topleft][0] += "\n\nSTATUS"
        self._overlay[topleft][1] += "\n\n" + self.user_overlay_message
    
    # Right panel for Controls/Help
    if hasattr(self, 'side_panel_message'):
        topright = mujoco.mjtGridPos.mjGRID_TOPRIGHT
        if topright not in self._overlay:
            self._overlay[topright] = ["", ""]
        self._overlay[topright][0] += "\nPERTURBATION CONTROLS"
        self._overlay[topright][1] += "\n" + self.side_panel_message

mujoco_viewer.MujocoViewer._create_overlay = _patched_create_overlay

class SimToSimCfg:
    """Configuration class for sim2sim parameters.

    Must be kept consistent with the training configuration.
    """

    class sim:
        sim_duration = 100.0
        num_action = 20
        num_obs_per_step = 75
        actor_obs_history_length = 10
        dt = 0.005
        decimation = 4
        clip_observations = 100.0
        clip_actions = 100.0
        action_scale = 0.25

    class robot:
        gait_air_ratio_l: float = 0.38
        gait_air_ratio_r: float = 0.38
        gait_phase_offset_l: float = 0.38
        gait_phase_offset_r: float = 0.88
        gait_cycle: float = 0.85


class MujocoRunner:
    """
    Sim2Sim runner that loads a policy and a MuJoCo model
    to run real-time humanoid control simulation.

    Args:
        cfg (SimToSimCfg): Configuration object for simulation.
        policy_path (str): Path to the TorchScript exported policy.
        model_path (str): Path to the MuJoCo XML model.
    """

    def __init__(self, cfg: SimToSimCfg, policy_path, model_path):
        self.cfg = cfg
        if args.task == "walk_robust":
            cfg.sim.num_obs_per_step = 78
        network_path = policy_path
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.model.opt.timestep = self.cfg.sim.dt

        self.policy = torch.jit.load(network_path)
        self.data = mujoco.MjData(self.model)
        self.viewer = mujoco_viewer.MujocoViewer(self.model, self.data)
        self.viewer._render_every_frame = False
        self.viewer.user_overlay_message = "Idle"
        self.init_variables()

    def init_variables(self) -> None:
        """Initialize simulation variables and joint index mappings."""
        self.dt = self.cfg.sim.decimation * self.cfg.sim.dt
        self.dof_pos = np.zeros(self.cfg.sim.num_action)
        self.dof_vel = np.zeros(self.cfg.sim.num_action)
        self.action = np.zeros(self.cfg.sim.num_action)
        self.default_dof_pos = np.array(
            [0, -0.5, 0, 1.0, -0.5, 0, 0, -0.5, 0, 1.0, -0.5, 0, 0, 0.1, 0.0, -0.3, 0, -0.1, 0.0, -0.3]
        )
        self.episode_length_buf = 0
        self.gait_phase = np.zeros(2)
        self.gait_cycle = self.cfg.robot.gait_cycle
        self.phase_ratio = np.array([self.cfg.robot.gait_air_ratio_l, self.cfg.robot.gait_air_ratio_r])
        self.phase_offset = np.array([self.cfg.robot.gait_phase_offset_l, self.cfg.robot.gait_phase_offset_r])

        self.perturbation_forces = np.zeros((self.model.nbody, 6))
        self.pressed_keys = set()
        
        # Use GLFW key codes
        # Debug Layout: -(Fwd), =(Back), [(Left), ](Right)
        # Shoulders: Q / E
        # Kick: B
        self.perturbation_key_map = {
            glfw.KEY_MINUS: ("Base_link", [160, 0, 0]),   # Forward force
            glfw.KEY_EQUAL: ("Base_link", [-160, 0, 0]),  # Backward force
            glfw.KEY_LEFT_BRACKET: ("Base_link", [0, 160, 0]),   # Left force
            glfw.KEY_RIGHT_BRACKET: ("Base_link", [0, -160, 0]),  # Right force
            glfw.KEY_Q: ("shoulder_roll_l_link", [0, 160, 0]),
            glfw.KEY_A: ("shoulder_roll_r_link", [0, -160, 0]),
            glfw.KEY_B: ("Base_link", [200, 0, 0]),   # Kick
        }
        
        self.control_descriptions = [
            (glfw.KEY_UP, "Up", "Speed +0.2 m/s"),
            (glfw.KEY_DOWN, "Down", "Speed -0.2 m/s"),
            (None, "---", "--- Perturbations ---"),
            (glfw.KEY_MINUS, "-", "Forward Force (160N)"),
            (glfw.KEY_EQUAL, "=", "Backward Force (160N)"),
            (glfw.KEY_LEFT_BRACKET, "[", "Left Force (160N)"),
            (glfw.KEY_RIGHT_BRACKET, "]", "Right Force (160N)"),
            (glfw.KEY_Q, "Q", "Push Left Shoulder(160N)"),
            (glfw.KEY_A, "A", "Push Right Shoulder(160N)"),
            (glfw.KEY_B, "B", "Kick (Strong Fwd 200N)"),
            (glfw.KEY_P, "P", "Random Perturbation"),
            (glfw.KEY_BACKSPACE, "Bksp", "Reset Robot"),
        ]

        self.body_name_to_id = {}
        for name in ["Base_link", "shoulder_roll_l_link", "shoulder_roll_r_link"]:
            try:
                self.body_name_to_id[name] = self.model.body(name).id
            except Exception as e:
                print(f"[WARNING] Could not find body '{name}' for perturbation: {e}")
        
        print(f"[INFO] Perturbation system ready. Registered bodies: {list(self.body_name_to_id.keys())}")

        self.body_name_to_id = {}
        for name in ["Base_link", "shoulder_roll_l_link", "shoulder_roll_r_link"]:
            try:
                self.body_name_to_id[name] = self.model.body(name).id
            except Exception:
                pass

        self.mujoco_to_isaac_idx = [
            0,  # hip_roll_l_joint
            6,  # hip_roll_r_joint
            12,  # shoulder_pitch_l_joint
            16,  # shoulder_pitch_r_joint
            1,  # hip_pitch_l_joint
            7,  # hip_pitch_r_joint
            13,  # shoulder_roll_l_joint
            17,  # shoulder_roll_r_joint
            2,  # hip_yaw_l_joint
            8,  # hip_yaw_r_joint
            14,  # shoulder_yaw_l_joint
            18,  # shoulder_yaw_r_joint
            3,  # knee_pitch_l_joint
            9,  # knee_pitch_r_joint
            15,  # elbow_pitch_l_joint
            19,  # elbow_pitch_r_joint
            4,  # ankle_pitch_l_joint
            10,  # ankle_pitch_r_joint
            5,  # ankle_roll_l_joint
            11,  # ankle_roll_r_joint
        ]
        self.isaac_to_mujoco_idx = [
            0,  # hip_roll_l_joint
            4,  # hip_pitch_l_joint
            8,  # hip_yaw_l_joint
            12,  # knee_pitch_l_joint
            16,  # ankle_pitch_l_joint
            18,  # ankle_roll_l_joint
            1,  # hip_roll_r_joint
            5,  # hip_pitch_r_joint
            9,  # hip_yaw_r_joint
            13,  # knee_pitch_r_joint
            17,  # ankle_pitch_r_joint
            19,  # ankle_roll_r_joint
            2,  # shoulder_pitch_l_joint
            6,  # shoulder_roll_l_joint
            10,  # shoulder_yaw_l_joint
            14,  # elbow_pitch_l_joint
            3,  # shoulder_pitch_r_joint
            7,  # shoulder_roll_r_joint
            11,  # shoulder_yaw_r_joint
            15,  # elbow_pitch_r_joint
        ]
        # Initial command vel
        self.command_vel = np.array([0.0, 0.0, 0.0])
        self.obs_history = np.zeros(
            (self.cfg.sim.num_obs_per_step * self.cfg.sim.actor_obs_history_length,), dtype=np.float32
        )

    def get_obs(self) -> np.ndarray:
        """
        Compute current observation vector from MuJoCo sensors and internal state.

        Returns:
            np.ndarray: Normalized and clipped observation history.
        """
        self.dof_pos = self.data.sensordata[0:20]
        self.dof_vel = self.data.sensordata[20:40]
        
        q_wxyz = self.data.sensor("orientation").data.astype(np.double)
        q_xyzw = q_wxyz[[1, 2, 3, 0]]
        newObs = []
        if args.task == "walk_robust":
            newObs = [
                 self.quat_rotate_inverse(q_xyzw, self.data.qvel[:3]),  # 3
            ]
        obs = np.concatenate(
            newObs + [
                self.data.sensor("angular-velocity").data.astype(np.double),  # 3
                self.quat_rotate_inverse(q_xyzw, np.array([0, 0, -1])),  # 3
                self.command_vel,  # 3
                (self.dof_pos - self.default_dof_pos)[self.mujoco_to_isaac_idx],  # 20
                self.dof_vel[self.mujoco_to_isaac_idx],  # 20
                np.clip(self.action, -self.cfg.sim.clip_actions, self.cfg.sim.clip_actions),  # 20
                np.sin(2 * np.pi * self.gait_phase),  # 2
                np.cos(2 * np.pi * self.gait_phase),  # 2
                self.phase_ratio,  # 2
            ],
            axis=0,
        ).astype(np.float32)

        # Update observation history
        self.obs_history = np.roll(self.obs_history, shift=-self.cfg.sim.num_obs_per_step)
        self.obs_history[-self.cfg.sim.num_obs_per_step :] = obs.copy()

        return np.clip(self.obs_history, -self.cfg.sim.clip_observations, self.cfg.sim.clip_observations)

    def position_control(self) -> np.ndarray:
        """
        Apply position control using scaled action.

        Returns:
            np.ndarray: Target joint positions in MuJoCo order.
        """
        actions_scaled = self.action * self.cfg.sim.action_scale
        return actions_scaled[self.isaac_to_mujoco_idx] + self.default_dof_pos

    def run(self) -> None:
        """
        Run the simulation loop with keyboard-controlled commands.
        """
        self.setup_keyboard_listener()

        while self.data.time < self.cfg.sim.sim_duration:
            self.obs_history = self.get_obs()
            self.action[:] = self.policy(torch.tensor(self.obs_history, dtype=torch.float32)).detach().numpy()[:20]
            self.action = np.clip(self.action, -self.cfg.sim.clip_actions, self.cfg.sim.clip_actions)

            for sim_update in range(self.cfg.sim.decimation):
                step_start_time = time.time()

                # Apply perturbation forces
                self.data.xfrc_applied[:] = 0
                
                active_commands = []
                
                for key in list(self.pressed_keys):
                    force = None
                    body_id = None
                    cmd_name = ""
                    
                    if key == glfw.KEY_P:
                        # Random perturbation
                        import random
                        if self.body_name_to_id:
                            name = random.choice(list(self.body_name_to_id.keys()))
                            body_id = self.body_name_to_id[name]
                            force = np.random.randn(3) * 200
                            cmd_name = f"Random Force on {name}"
                    elif key in self.perturbation_key_map:
                        body_name, force_val = self.perturbation_key_map[key]
                        if body_name in self.body_name_to_id:
                            body_id = self.body_name_to_id[body_name]
                            force = np.array(force_val, dtype=np.float64)
                            cmd_name = f"Force on {body_name}: {force_val}"

                    if force is not None and body_id is not None:
                        self.data.xfrc_applied[body_id, :3] += force
                        # Visualization disabled by request
                        active_commands.append(cmd_name)
                    else:
                        pass
                
                # Update overlay messages
                # Left Panel: Status
                vel_msg = f"Cmd Vel: x={self.command_vel[0]:.1f}, y={self.command_vel[1]:.1f}, yaw={self.command_vel[2]:.1f}"
                status_line = "[Up/Down] Speed | [Backspace] Reset"
                if active_commands:
                    self.viewer.user_overlay_message = f"{vel_msg}\n{status_line}\n" + "\n".join(active_commands)
                else:
                    self.viewer.user_overlay_message = f"{vel_msg}\n{status_line}\n(No active force)"
                
                # Right Panel: Velocity & Perturbation Controls
                legend_lines = []
                in_velocity_section = True
                for key_code, key_name, desc in self.control_descriptions:
                    if key_name == "---":
                        legend_lines.append(desc)
                        continue
                    if key_code is None:
                        legend_lines.append(desc)
                        continue
                    # Check if key is currently pressed
                    if key_code in self.pressed_keys:
                        legend_lines.append(f"[{key_name}] {desc} <--- ACTIVE")
                    else:
                        legend_lines.append(f"[{key_name}] {desc}")
                
                self.viewer.side_panel_message = "\n".join(legend_lines)

                self.data.ctrl = self.position_control()
                mujoco.mj_step(self.model, self.data)
                
                if self.viewer.is_alive:
                    self.viewer.render()
                else:
                    break

                elapsed = time.time() - step_start_time
                sleep_time = self.cfg.sim.dt - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)
            self.episode_length_buf += 1
            self.calculate_gait_para()

        self.viewer.close()

    def draw_arrow(self, body_id, force):
        # Position
        pos = self.data.xpos[body_id]
        
        # Orientation (align Z with force)
        f_norm = np.linalg.norm(force)
        if f_norm < 1e-6:
            return
            
        z = force / f_norm
        if abs(z[2]) > 0.9:
            temp = np.array([1, 0, 0])
        else:
            temp = np.array([0, 0, 1])
        x = np.cross(temp, z)
        x /= (np.linalg.norm(x) + 1e-9)
        y = np.cross(z, x)
        mat = np.column_stack((x, y, z)).flatten()
        
        # Size
        # cylinder radius, cylinder length, head stuff?
        # mjGEOM_ARROW size[0] is radius, size[1] is length.
        # Let's map force magnitude to length.
        length = f_norm * 0.005 # scale
        size = np.array([0.02, length, 0.05])

        self.viewer.add_marker(
            type=100, # mjGEOM_ARROW
            pos=pos,
            size=size,
            mat=mat,
            rgba=np.array([1, 0, 0, 1])
        )

    def quat_rotate_inverse(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        """
        Rotate a vector by the inverse of a quaternion.

        Args:
            q (np.ndarray): Quaternion (x, y, z, w) format.
            v (np.ndarray): Vector to rotate.

        Returns:
            np.ndarray: Rotated vector.
        """
        q_w = q[-1]
        q_vec = q[:3]
        a = v * (2.0 * q_w**2 - 1.0)
        b = np.cross(q_vec, v) * q_w * 2.0
        c = q_vec * np.dot(q_vec, v) * 2.0

        return a - b + c

    def calculate_gait_para(self) -> None:
        """
        Update gait phase parameters based on simulation time and offset.
        """
        t = self.episode_length_buf * self.dt / self.gait_cycle
        self.gait_phase[0] = (t + self.phase_offset[0]) % 1.0
        self.gait_phase[1] = (t + self.phase_offset[1]) % 1.0

    def reset_simulation(self) -> None:
        """Reset the robot to its initial state."""
        mujoco.mj_resetData(self.model, self.data)
        self.episode_length_buf = 0
        self.gait_phase = np.zeros(2)
        self.action = np.zeros(self.cfg.sim.num_action)
        self.command_vel = np.array([0.0, 0.0, 0.0])
        self.obs_history = np.zeros(
            (self.cfg.sim.num_obs_per_step * self.cfg.sim.actor_obs_history_length,), dtype=np.float32
        )
        self.pressed_keys.clear()
        self.viewer.user_overlay_message = "Reset!"

    def adjust_command_vel(self, idx: int, increment: float) -> None:
        """
        Adjust command velocity vector.

        Args:
            idx (int): Index of velocity component (0=x, 1=y, 2=yaw).
            increment (float): Value to increment.
        """
        if args.task == "stand":
            return

        self.command_vel[idx] += increment
        self.command_vel[idx] = np.clip(self.command_vel[idx], -0.6, 1.2)  # vel clip

    def setup_keyboard_listener(self) -> None:
        """
        Set up GLFW keyboard callback for user control input.
        """
        # Save original callback to chain it
        self.original_key_callback = self.viewer._key_callback
        
        def key_callback(window, key, scancode, action, mods):
            try:
                # Always call original callback first (User requested not to block defaults)
                self.original_key_callback(window, key, scancode, action, mods)
                
                # Handle user keys
                if action == glfw.PRESS:
                    # Reset robot
                    if key == glfw.KEY_BACKSPACE:
                        self.reset_simulation()
                        return
                    
                    # Allow all keys in perturbation map + P
                    if key in self.perturbation_key_map or key == glfw.KEY_P:
                        self.pressed_keys.add(key)
                    
                    # Speed control: Up/Down arrows adjust forward velocity by ±0.2 m/s
                    if key == glfw.KEY_UP:
                        self.adjust_command_vel(0, 0.2)
                    elif key == glfw.KEY_DOWN:
                        self.adjust_command_vel(0, -0.2)
                        
                elif action == glfw.RELEASE:
                    if key in self.pressed_keys:
                        self.pressed_keys.remove(key)
                        # print(f"[DEBUG] Removed key {key}")
            
            except Exception as e:
                print(f"Error in key_callback: {e}")

        glfw.set_key_callback(self.viewer.window, key_callback)


if __name__ == "__main__":
    LEGGED_LAB_ROOT_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
    parser = argparse.ArgumentParser(description="Run sim2sim Mujoco controller.")
    parser.add_argument(
        "--task",
        type=str,
        default="walk",
        choices=["walk", "run", "walk_robust",'stand'],
        help="Task type: 'walk', 'run' or 'walk_robust' to set gait parameters",
    )
    parser.add_argument(
        "--policy",
        type=str,
        default=None,
        help="Path to policy.pt. If not specified, it will be set automatically based on --task",
    )
    
    parser.add_argument(
        "--robot",
        type=str,
        choices=('lite','plus','pro'),
        default='lite',
        help="Robot ID to use for the environment",
    )

    parser.add_argument("--duration", type=float, default=100.0, help="Simulation duration in seconds")
    args = parser.parse_args()

    if args.policy is None:
        args.policy = os.path.join(LEGGED_LAB_ROOT_DIR, "Exported_policy", f"{args.task}.pt")

    if not os.path.isfile(args.policy):
        print(f"[ERROR] Policy file not found: {args.policy}")
        sys.exit(1)

    model_path = os.path.join(LEGGED_LAB_ROOT_DIR, f"legged_lab/assets/tienkung2_{args.robot}/mjcf/tienkung.xml")

    if not os.path.isfile(model_path):
        print(f"[ERROR] MuJoCo model file not found: {model_path}")
        sys.exit(1)

    print(f"[INFO] Loaded task preset: {args.task.upper()}")
    print(f"[INFO] Loaded policy: {args.policy}")
    print(f"[INFO] Loaded model: {model_path}")

    sim_cfg = SimToSimCfg()
    sim_cfg.sim.sim_duration = args.duration

    # Set gait parameters according to task
    if args.task in ["walk", "walk_robust"]:
        sim_cfg.robot.gait_air_ratio_l = 0.38
        sim_cfg.robot.gait_air_ratio_r = 0.38
        sim_cfg.robot.gait_phase_offset_l = 0.38
        sim_cfg.robot.gait_phase_offset_r = 0.88
        sim_cfg.robot.gait_cycle = 0.85
    elif args.task == "run":
        sim_cfg.robot.gait_air_ratio_l = 0.6
        sim_cfg.robot.gait_air_ratio_r = 0.6
        sim_cfg.robot.gait_phase_offset_l = 0.6
        sim_cfg.robot.gait_phase_offset_r = 0.1
        sim_cfg.robot.gait_cycle = 0.5
    elif args.task == "stand":
        sim_cfg.robot.gait_air_ratio_l = 0.0
        sim_cfg.robot.gait_air_ratio_r = 0.0
        sim_cfg.robot.gait_phase_offset_l = 0.0
        sim_cfg.robot.gait_phase_offset_r = 0.0
        sim_cfg.robot.gait_cycle = 1000.0

    runner = MujocoRunner(
        cfg=sim_cfg,
        policy_path=args.policy,
        model_path=model_path,
    )
    runner.run()
