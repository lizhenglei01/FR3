# system_control

实体双臂 ROS 运行环境。实现文件只有 `launch/system_control_impl.launch`。

```bash
source /home/robotpc/lsw/flexiv_arm/setup_ros.sh
roslaunch piano_motion real_control.launch
```

该模块负责状态和控制基础设施，不包含具体机械臂动作规划。
