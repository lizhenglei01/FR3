#! /usr/bin/env python3

# 系统
import sys
sys.path.append("/home/robotpc/wy/robot_arms/flexiv_ros_ws/src/rs_yolo/scripts")
sys.path.append("/home/robotpc/wy/robot_arms/deepfashion2")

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
from models.experimental import attempt_load
import torch.backends.cudnn as cudnn
import torch
import numpy as np
import cv2

# 相机
from read_ros import orbbec_on_ros
from read_orbbec import orbbec_on_python
from orbbec_utils import deproject

# 工具
import random
from utils.torch_utils import select_device, load_classifier, time_sync
from utils.general import (
    check_img_size, non_max_suppression, apply_classifier, scale_coords,
    xyxy2xywh, strip_optimizer, set_logging)
from utils.datasets import LoadStreams, LoadImages, letterbox
import yaml
import time


# 可能需要修改的参数
resolution = [1920,1080]
read_cloud = False  #设为真如果读取相机给出的点云而非计算结果.注意,读取相机点云会使程序慢一倍
from_ros = False    #设为真如果从ros读取视频
compare = False    #设为真如果需要比较计算出的点云和相机给出的点云
cloud_scale = 8

img_name = None  # '000483.jpg'
img_root = None  # './deepfashion2_imgs'
device = 'cuda:0'
yolov8_path = '/home/robotpc/wy/robot_arms/deepfashion2/ckpts_detection/deepfashion2_yolov8s-seg.pt'
config_root = '/home/robotpc/wy/robot_arms/deepfashion2/configs/fashion_2d_keypoint/topdown_heatmap/deepfashion2'
checkpoint_root = '/home/robotpc/wy/robot_arms/deepfashion2/ckpts_keypoint'
out_file = '/home/robotpc/wy/robot_arms/deepfashion2/results/keypoint_results.jpg'

current_pos = ""

# 上次更新的时间
last_update_time = time.time()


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

def cal_cam_xyz(uxy):
    camera_xyz_list = []
    # Show images
    for point in uxy:
        if point:
            ux=round(point[0])   # 计算像素坐标系的x
            uy=round(point[1])   # 计算像素坐标系的y
            if (ux>=1920 or uy>=1080 or ux<0 or uy<0):
                ux=0
                uy=0
            dis = aligned_depth_frame[uy][ux]
            if read_cloud:
                camera_xyz = [cloud[uy*1920+ux][0],cloud[uy*1920+ux][1],cloud[uy*1920+ux][2]]  # 计算相机坐标系的xyz
                if compare:
                    comparison = deproject(intr, [ux, uy], dis)
                    print(camera_xyz)
                    print(comparison)
                    print(np.linalg.norm(np.array(camera_xyz)-np.array(comparison)))
            else:
                camera_xyz = deproject(intr, [ux, uy], dis) # 计算相机坐标系的xyz

            camera_xyz = np.round(np.array(camera_xyz), 3)  # 转成3位小数
            camera_xyz = camera_xyz.tolist()
            camera_xyz_list.append(camera_xyz)
    return camera_xyz_list
    
# 鼠标事件回调函数
def mouse_event(event, x, y, flags, param):
    # 更新当前鼠标位置的像素坐标
    global current_pos
    if event == cv2.EVENT_MOUSEMOVE:
        current_pos = f"mouse position: (x={x}, y={y})"
    
    # 在图像上显示鼠标位置信息
    cv2.imshow('image', img)



if __name__ == "__main__":
    
    print("[INFO] 服装检测-程序启动")

    if from_ros:
        orbbec = orbbec_on_ros()
    else:
        orbbec = orbbec_on_python()
    orbbec.start()

    try:
        # while True:
        while not rospy.is_shutdown():

             # 获取对齐的图像与相机内参
            intr, depth_intrin, color_image, depth_image, aligned_depth_frame = orbbec.get_aligned_images()

            # Wait for a coherent pair of frames: depth and color
            if read_cloud:
                intr, depth_intrin, color_image, depth_image, aligned_depth_frame,cloud = orbbec.get_aligned_images(True)  # 获取对齐的图像与相机内参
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

            # 在窗口中显示图像
            cv2.imshow('image', color_image)

            # # 设置鼠标事件回调
            # cv2.setMouseCallback('image', mouse_event)

            # if current_pos:
            #     # 每秒更新一次鼠标位置信息
            #     current_time = time.time()
            #     if current_pos and current_time - last_update_time >= 1:
            #         # 清除上一次位置信息
            #         img = color_image
            #         cv2.rectangle(img, (0, 0), (600, 50), (0, 0, 0), -1)  # 在指定区域绘制黑色矩形框
            #         font = cv2.FONT_HERSHEY_SIMPLEX
            #         cv2.putText(img, current_pos, (10, 30), font, 1, (255, 255, 255), 2, cv2.LINE_AA)
            #         cv2.imshow('image', img)
            #         last_update_time = current_time


            # Press esc or 'q' to close the image window
            key = cv2.waitKey(100)

            if key & 0xFF == ord('q') or key == 27:
                cv2.destroyAllWindows()
                break

    finally:
        # Stop streaming
        if not from_ros:
            orbbec.stop()

    rospy.spin()


    
