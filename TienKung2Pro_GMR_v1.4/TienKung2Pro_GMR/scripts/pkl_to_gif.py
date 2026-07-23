import argparse
import os

import imageio
import mujoco as mj
from tqdm import tqdm

from general_motion_retargeting import RobotMotionViewer, load_robot_motion


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", type=str, default="unitree_g1")
    parser.add_argument("--robot_motion_path", type=str, required=True)
    parser.add_argument("--gif_path", type=str, default=None)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)

    args = parser.parse_args()

    if not os.path.exists(args.robot_motion_path):
        raise FileNotFoundError(f"Motion file {args.robot_motion_path} not found")

    if args.gif_path is None:
        output_stem = os.path.splitext(args.robot_motion_path)[0]
        gif_path = f"{output_stem}.gif"
    else:
        gif_path = args.gif_path

    gif_dir = os.path.dirname(gif_path)
    if gif_dir:
        os.makedirs(gif_dir, exist_ok=True)

    (
        _,
        motion_fps,
        motion_root_pos,
        motion_root_rot,
        motion_dof_pos,
        _,
        _,
    ) = load_robot_motion(args.robot_motion_path)

    env = RobotMotionViewer(
        robot_type=args.robot,
        motion_fps=motion_fps,
        camera_follow=False,
        record_video=False,
    )

    renderer = mj.Renderer(env.model, height=args.height, width=args.width)
    gif_writer = imageio.get_writer(gif_path, mode="I", fps=motion_fps, loop=0)

    try:
        for frame_idx in tqdm(range(len(motion_root_pos)), desc="Rendering GIF"):
            env.step(
                motion_root_pos[frame_idx],
                motion_root_rot[frame_idx],
                motion_dof_pos[frame_idx],
                rate_limit=False,
                follow_camera=False,
            )
            renderer.update_scene(env.data, camera=env.viewer.cam)
            img = renderer.render()
            gif_writer.append_data(img)
    finally:
        gif_writer.close()
        renderer.close()
        env.close()

    print(f"Saved gif to {gif_path}")
