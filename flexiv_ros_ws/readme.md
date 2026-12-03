##### 编译：
```
catkin_make -j64
```

##### 测试：
```
ping 192.168.2.100  #左臂
ping 192.168.2.102  #右臂
ping 192.168.2.183  #手
```



##### 运行：
###### 整体程序
运行手和相机一起，手抓取水瓶放到右边30cm处
```
conda activate YOLOv5
. /home/jiaoda/wy/robot_arms/flexiv_ros_ws/devel/setup.bash
roslaunch dual_arm_robot robot_and_realsense.launch 
/home/jiaoda/wy/robot_arms/flexiv_ros_ws/src/wifi_hand/wifi_node 192.168.2.200 35000 roscontrol forcecontrol forceangle forcestrategy datefeedback
```
###### 单独做深度相机的图像识别
```
conda activate YOLOv5
. /home/jiaoda/wy/robot_arms/flexiv_ros_ws/devel/setup.bash
roscore
rosrun rs_yolo rstest.py 
```

###### 测试机器人控制
roslaunch dual_arm_robot moveit_control.launch dual_type:=right



