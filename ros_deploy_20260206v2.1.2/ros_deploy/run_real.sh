colcon build
source install/setup.bash
ros2 launch rl_control_new rl.launch.py config_file:="config/config.yaml" model_package:="tienkung2_pro"
