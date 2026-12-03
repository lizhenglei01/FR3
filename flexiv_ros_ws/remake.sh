rm -rf build devel
catkin_make --pkg flexiv_msgs
catkin_make --pkg rs_yolo
catkin_make --pkg dual_arm_robot
catkin_make
# 编译找不到消息文件时，需要一个一个编译