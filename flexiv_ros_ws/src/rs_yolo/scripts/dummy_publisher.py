#! /usr/bin/env python3

# 系统
import sys
sys.path.append("/home/robotpc/wy/robot_arms/flexiv_ros_ws/src/rs_yolo/scripts")

import platform
import pathlib
plt = platform.system()
if plt != 'Windows':
  pathlib.WindowsPath = pathlib.PosixPath

# ros
import roslib
import rospy
from std_msgs.msg import Header
from std_msgs.msg import String
from geometry_msgs.msg import Point
from rs_yolo.msg import Info
import rospkg
from sensor_msgs.msg import PointCloud2,PointField,Image,CameraInfo

# yolo
import numpy as np
import cv2

# 相机
from read_ros import orbbec_on_ros
from read_orbbec import orbbec_on_python
from orbbec_utils import deproject

# 工具
import random
# from utils.torch_utils import select_device, load_classifier, time_sync
# from utils.general import (
#     check_img_size, non_max_suppression, apply_classifier, scale_coords,
#     xyxy2xywh, strip_optimizer, set_logging)
# from utils.datasets import LoadStreams, LoadImages, letterbox
import yaml
import time

# import math
# import argparse
# import os
# sys.path.remove('/opt/ros/melodic/lib/python2.7/dist-packages')
# from collections import deque


# 可能需要修改的参数
resolution = [1920,1080]
read_cloud = False  #设为真如果读取相机给出的点云而非计算结果.注意,读取相机点云会使程序慢一倍
from_ros = False    #设为真如果从ros读取视频
compare = False    #设为真如果需要比较计算出的点云和相机给出的点云
cloud_scale = 8
yaml_path = '/home/jiaoda/wy/robot_arms/flexiv_ros_ws/src/rs_yolo/scripts/config/yolov5s.yaml'  #使用到的模型权重配置路径.如果需要更改模型详细信息,请更改该yaml文件

if from_ros:
    read_cloud = False
    compare = False  
#orbbec提供了点云,请自行在rviz里查看 /camera/depth_registered/points
#计算点云时进行了压缩

# ros初始化
rospack = rospkg.RosPack()
package_path = rospack.get_path('rs_yolo')
rospy.init_node('ros_yolo')
pub = rospy.Publisher("/detect_result_out", Info, queue_size=10)
pub2 = rospy.Publisher("/original_orbbec_point_cloud", PointCloud2, queue_size=10)
pub3 = rospy.Publisher("/orbbec_point_cloud", PointCloud2, queue_size=10)


def publish_image(real_x, real_y, real_z, classification, confidence):
    global pub
    detect_result=Info()
    rate = rospy.Rate(30)
    header = Header(stamp=rospy.Time.now())
    header.frame_id = 'camera_link'

    detect_result.x = real_x/1000
    detect_result.y = real_y/1000
    detect_result.z = real_z/1000
    detect_result.classification = classification
    detect_result.confidence = confidence

    pub.publish(detect_result)
    rate.sleep()
    # rospy.loginfo("x:%.3f,  y:%.3f,  z:%.3f,  classification:%s: ", detect_result.x, detect_result.y,  detect_result.z, detect_result.classification)



if __name__ == "__main__":

    if from_ros:
        orbbec = orbbec_on_ros()
    else:
        orbbec = orbbec_on_python()
    orbbec.start()

    try:
        # while True:
        while not rospy.is_shutdown():
            # Wait for a coherent pair of frames: depth and color
            loop_start = time.time()
            if read_cloud:
                intr, depth_intrin, color_image, depth_image, aligned_depth_frame, cloud = orbbec.get_aligned_images(True)  # 获取对齐的图像与相机内参
                pub2.publish(orbbec.get_cloud(scale = cloud_scale))
                if compare:
                    pub3.publish(orbbec.compute_cloud(cloud_scale))
            else:
                intr, depth_intrin, color_image, depth_image, aligned_depth_frame = orbbec.get_aligned_images(False)  # 获取对齐的图像与相机内参
                pub3.publish(orbbec.compute_cloud(scale=cloud_scale))

            # Convert images to numpy arrays
            # Apply colormap on depth image (image must be converted to 8-bit per pixel first)
            depth_colormap = cv2.applyColorMap(cv2.convertScaleAbs(
                depth_image, alpha=0.03), cv2.COLORMAP_JET)
            # Stack both images horizontally
            images = np.hstack((color_image, depth_colormap))
            
            # Show images

            yolo_start = time.time()  # 开始计时
            # YoloV5 目标检测
            canvas = color_image
            names = [
                "bottle",
            ]
            xyxy_list = [
                [540, 960, 541, 961],
            ]
            conf_list = [
                1,
            ]
            # canvas, class_id_list, xyxy_list, conf_list = model.detect(
            #     color_image)

            yolo_end = time.time()  # 结束计时\
            #canvas = np.hstack((canvas, depth_colormap))
            #print(class_id_list)

            camera_xyz_list=[]
            if xyxy_list:
                for i in range(len(xyxy_list)):
                    ux = int((xyxy_list[i][0]+xyxy_list[i][2])/2)  # 计算像素坐标系的x
                    uy = int((xyxy_list[i][1]+xyxy_list[i][3])/2)  # 计算像素坐标系的y
                    dis = aligned_depth_frame[uy][ux]
                    if read_cloud:
                        camera_xyz = [cloud[uy*1920+ux][0],cloud[uy*1920+ux][1],cloud[uy*1920+ux][2]]  # 计算相机坐标系的xyz
                        if compare:
                            comparison = deproject(intr, [ux, uy], dis)
                            print(camera_xyz)
                            print(comparison)
                            print(np.linalg.norm(np.array(camera_xyz)-np.array(comparison)))
                    else:
                        print(intr,ux,uy,dis)
                        camera_xyz = deproject(intr, [ux, uy], dis) # 计算相机坐标系的xyz

                    camera_xyz = np.round(np.array(camera_xyz), 3)  # 转成3位小数
                    camera_xyz = camera_xyz.tolist()
                    cv2.circle(canvas, (ux,uy), 4, (255, 255, 255), 5)#标出中心点
                    cv2.putText(canvas, str(camera_xyz), (ux+20, uy+10), 0, 1,
                                [225, 255, 255], thickness=2, lineType=cv2.LINE_AA)#标出坐标
                    camera_xyz_list.append(camera_xyz)
                    #publish_image(camera_xyz[0], camera_xyz[1], camera_xyz[2], class_id_list)
            for i in range(len(camera_xyz_list)):
                if conf_list[i]>=0.6:
                    # publish_image(camera_xyz_list[i][0], camera_xyz_list[i][1], camera_xyz_list[i][2], model.yolov5['class_name'][class_id_list[i]], conf_list[i])
                    print(camera_xyz_list,names,conf_list)
                    publish_image(camera_xyz_list[i][0], camera_xyz_list[i][1], camera_xyz_list[i][2], names[i], conf_list[i])
                #publish_image(camera_xyz_list[i][0], camera_xyz_list[i][1], camera_xyz_list[i][2])

            loop_end = time.time()

            # 添加fps显示
            yolo_fps = int(1.0 / (yolo_end - yolo_start))
            loop_time= loop_end - loop_start
            cv2.putText(canvas, text="Yolo FPS: {}".format(yolo_fps), org=(50, 50),
                        fontFace=cv2.FONT_HERSHEY_SIMPLEX, fontScale=1, thickness=2,
                        lineType=cv2.LINE_AA, color=(0, 0, 0))
            cv2.putText(canvas, text="Loop Time: {:.2f}".format(loop_time), org=(50, 100),
                        fontFace=cv2.FONT_HERSHEY_SIMPLEX, fontScale=1, thickness=2,
                        lineType=cv2.LINE_AA, color=(0, 0, 0))
            cv2.namedWindow('detection', flags=cv2.WINDOW_NORMAL |
                            cv2.WINDOW_KEEPRATIO | cv2.WINDOW_GUI_EXPANDED)
            cv2.imshow('detection', canvas)
            key = cv2.waitKey(1)
            # Press esc or 'q' to close the image window
            if key & 0xFF == ord('q') or key == 27:
                cv2.destroyAllWindows()
                break
    finally:
        # Stop streaming
        if not from_ros:
            orbbec.stop()

    rospy.spin()


