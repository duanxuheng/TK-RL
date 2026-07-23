colcon build
source install/setup.bash
ros2 launch mujoco_node run_simulation.launch.py config_file:="config/config_sim.yaml" model_package:="tienkung2_pro"