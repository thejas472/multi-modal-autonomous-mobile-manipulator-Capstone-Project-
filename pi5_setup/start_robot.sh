#!/bin/bash

SESSION="robot"

# Stop any previous session
tmux kill-session -t "$SESSION" 2>/dev/null || true

# Create a fresh session
tmux new-session -d -s "$SESSION" -n agent

# 1. ESP32 micro-ROS Agent - USB 1
tmux send-keys -t "$SESSION:0" \
"source /opt/ros/jazzy/setup.bash; source ~/microros_ws/install/local_setup.bash; export ROS_DOMAIN_ID=0; unset ROS_LOCALHOST_ONLY; ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200" C-m

sleep 3

# 2. Wheel odometry
tmux new-window -d -t "$SESSION:1" -n wheel_odom
tmux send-keys -t "$SESSION:1" \
"source /opt/ros/jazzy/setup.bash; source ~/robot_ws/install/setup.bash; export ROS_DOMAIN_ID=0; python3 ~/robot_ws/scripts/wheel_odom.py" C-m

sleep 2

# 3. MPU6500 IMU
tmux new-window -d -t "$SESSION:2" -n imu
tmux send-keys -t "$SESSION:2" \
"source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=0; python3 ~/mpu6500_node.py" C-m

sleep 2

# 4. Robot State Publisher
tmux new-window -d -t "$SESSION:3" -n robot_description
tmux send-keys -t "$SESSION:3" \
"source /opt/ros/jazzy/setup.bash; source ~/robot_ws/install/setup.bash; export ROS_DOMAIN_ID=0; ros2 launch ~/robot_ws/headless_description.launch.py" C-m

sleep 3

# 5. YDLidar X2 - USB 0
tmux new-window -d -t "$SESSION:4" -n lidar
tmux send-keys -t "$SESSION:4" \
"source /opt/ros/jazzy/setup.bash; source ~/ydlidar_ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=0; ros2 launch ydlidar_ros2_driver ydlidar_launch.py params_file:=\$HOME/ydlidar_ros2_ws/src/ydlidar_ros2_driver/params/X2.yaml" C-m

sleep 4

# 6. EKF
tmux new-window -d -t "$SESSION:5" -n ekf
tmux send-keys -t "$SESSION:5" \
"source /opt/ros/jazzy/setup.bash; source ~/robot_ws/install/setup.bash; export ROS_DOMAIN_ID=0; ros2 run robot_localization ekf_node --ros-args --params-file ~/robot_ws/config/ekf.yaml" C-m

sleep 3

# 7. SLAM Toolbox
tmux new-window -d -t "$SESSION:6" -n slam
tmux send-keys -t "$SESSION:6" \
"source /opt/ros/jazzy/setup.bash; source ~/robot_ws/install/setup.bash; export ROS_DOMAIN_ID=0; ros2 launch slam_toolbox online_async_launch.py slam_params_file:=\$HOME/robot_ws/config/slam_params.yaml use_sim_time:=false" C-m

sleep 5

# 8. Nav2
tmux new-window -d -t "$SESSION:7" -n nav2
tmux send-keys -t "$SESSION:7" \
"source /opt/ros/jazzy/setup.bash; source ~/robot_ws/install/setup.bash; export ROS_DOMAIN_ID=0; unset ROS_LOCALHOST_ONLY; ros2 launch nav2_bringup navigation_launch.py params_file:=\$HOME/robot_ws/nav2_params_slow.yaml use_sim_time:=false autostart:=true" C-m

# Attach to the session
tmux select-window -t "$SESSION:0"
tmux attach-session -t "$SESSION"
