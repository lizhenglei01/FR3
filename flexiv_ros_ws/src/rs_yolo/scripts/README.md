修改日志:
* 2024.7.16 廖扬第一次修改,将原有的realsense相关文件移入`obsolete`文件夹

**使用奥比中光femto bolt相机进行目标检测,基本配置请见obsolete/README.md**

**使用方法:**

首先确保相机没有被其他程序调用(标定,拧灯泡,orbbecviewer等),之后转到flexiv_ros_ws目录下进行以下操作之一

1. 在终端中启动YOLOv5环境,运行
```bash
roslaunch dual_arm_robot bulb_and_realsense.launch 
```
这会运行拧灯泡的demo

2. 在vscode中直接编译运行,同样需要在YOLOv5环境下

如果想要查看点云,可以在任意一个`rviz`窗口中选中`/orbbec_point_cloud`话题

该点云是由`orbbectest.py`生成的.如果希望查看相机直接传回的点云,需要修改`orbbectest.py`,之后在`rviz`中选中`/original_orbbec_point_cloud`话题

本部分包含四个程序

* `orbbectest.py`主要程序,负责启动yolo检测以及ros话题发布和订阅.如果修改该程序地址,需要在`bulb_and_realsense.launch`中同时修改
* `read_orbbec.py`负责直接读取相机视频流,并产生点云
* `read_ros.py`负责从使用ros启动的相机读取消息,可以在主程序中选择自行启动相机或者使用已经启动的相机.注意,同时起多个流水线读取图像会冲突,因此当需要同时调视频流时,需要在一个程序中启动`/home/jiaoda/wy/robot_arms/camera/orbbec_ros/src/OrbbecSDK_ROS1/launch/femto_bolt.launch`,其他程序订阅相机的ros话题以获得数据.详细参数和话题请见<https://github.com/orbbec/OrbbecSDK_ROS1>
* `orbbec_utils.py`一些图片格式转换工具

