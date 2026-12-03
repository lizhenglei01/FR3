gnome-terminal -t "roscore" -x bash -c "roscore"
sleep 1s
gnome-terminal -t "hand_node" -x bash -c "/home/jiaoda/wy/robot_arms/flexiv_ros_ws/src/wifi_hand/wifi_node 192.168.2.200 35000 roscontrol forcecontrol forceangle forcestrategy datefeedback"
sleep 1s
conda activate YOLOv5
. /home/jiaoda/wy/robot_arms/flexiv_ros_ws/devel/setup.bash
roslaunch dual_arm_robot robot_and_realsense.launch 

