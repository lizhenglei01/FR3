link 表示的是一个坐标系tf的坐标位置

joint表示的是一个关节，表明两个坐标系之间的位资变化

仿真机器人ip:127.0.0.1
真实机器人ip:192.168.2.100
产品序列号：A02L-062110
我的ip:　192.168.50.185 192.168.2.102

roslaunch dual_arm_robot moveit_control.launch robot_ip:=[robot_ip] local_ip:=[local_ip]
roslaunch flexiv_moveit_config moveit_control.launch robot_ip:=[robot_ip] local_ip:=[local_ip]
这是用moveit

sudo apt install ros-noetic-moveit

roslaunch dual_arm_robot move_group_interface_tutorial.launch
