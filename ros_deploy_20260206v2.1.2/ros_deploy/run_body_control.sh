
sudo systemctl stop proc_manager.service

sudo tmux new-session -d -s body_control
sudo tmux send-keys -t body_control "cd /home/ubuntu/ros2ws" C-m
sudo tmux send-keys -t body_control "source install/setup.bash" C-m
sudo tmux send-keys -t body_control "ros2 launch body_control body.launch.py" C-m 


# 查看日志可 以使用以下命令：
# sudo tmux attach-session -t body_control