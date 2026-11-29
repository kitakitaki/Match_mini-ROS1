#!/bin/bash
# 手动导航演示：RViz(view_nav) 里点目标点，robot_slam 的 move_base 规划并前往；
# 同时起人脸跟随与语音控制，用于现场手动调试
# 与 18-matchmini_nav.sh 等价，但使用本工作空间 ros_class2_ws 的 arrest 包

source /opt/ros/melodic/setup.bash
# 厂商包（zoo_robot / robot_slam）仍在 robot_ws，存在则一并 source
[ -f ~/robot_ws/devel/setup.bash ] && source ~/robot_ws/devel/setup.bash
source ~/ros_class2_ws/devel/setup.bash

# 清理上次运行残留的 ROS 进程，否则 roscore 会报
# "cannot run as another roscore/master is already running"
pkill -9 -f "/opt/ros/melodic/bin/roslaunch" 2>/dev/null
pkill -9 -f "/opt/ros/melodic/bin/rosmaster" 2>/dev/null
pkill -9 -f "/opt/ros/melodic/bin/roscore" 2>/dev/null
sleep 2

gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 5; roslaunch zoo_robot robot_lidar.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; roslaunch robot_slam navigation.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; roslaunch robot_slam view_nav.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; roslaunch arrest face_rec.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; roslaunch arrest voice_controller.launch; exec bash"' \
