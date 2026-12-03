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

from GetKeypoints import parse_args, get_skeleton, get_maskedge
from CalculatePoints import get_rectangle_point, get_symmetry_point
from ultralytics import YOLO
from mmcv.image import imread
import os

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


def draw_keypoints(img, keypoints):
    for point in keypoints:
        x, y = point
        cv2.circle(img, (int(x), int(y)), 5, (0, 255, 0), -1)  # 在关键点处绘制绿色圆点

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



if __name__ == "__main__":
    
    print("[INFO] 服装检测-程序启动")

    if from_ros:
        orbbec = orbbec_on_ros()
    else:
        orbbec = orbbec_on_python()
    orbbec.start()

    first_time = True
    issymmetry = True
    # 初始化显示标志
    show_points = True

    yolov8_result = None
    first_yoloresult = True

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


            ###################################  GET KEYPOINTS  ##################################
            args = parse_args()
            args.img_name = img_name
            args.img_root = img_root
            args.device = device
            args.config_root = config_root
            args.checkpoint_root = checkpoint_root
            args.out_file = out_file
            args.draw_heatmap = True
            args.show_kpt_idx = True

            yolomodel = YOLO(yolov8_path)

            yolov8_result_now = yolomodel.predict(color_image, conf=0.5, device=device, save=False, save_crop=False, project='results')

            if yolov8_result_now[0].masks:
                yolov8_result = yolov8_result_now
                print("YOLOv8 Result Updated!")
                first_yoloresult = False

            if yolov8_result:
                max_idx = torch.argmax(yolov8_result[0].boxes.conf)
                result_cls = yolov8_result[0].boxes.cls
                category = int(result_cls[max_idx])
                print(f"category:{category}")
                if category in [0, 1, 2, 3, 9, 10]:
                    if first_time:
                        isrectangle = True
                        first_time = False
                    else:
                        isrectangle = False
                elif category in [4, 5, 6, 7, 8, 11, 12]:
                    isrectangle = False
                    

                if isrectangle: 
                    KeyPoints, SkeletonIdxs = get_skeleton(args, yolov8_result, color_image)
                    Pick_branch_l, Pick_branch_r, Place_branch_l, Place_branch_r, SkeletonPoints = get_rectangle_point(KeyPoints, SkeletonIdxs)
                    
                    pick_branch_l = cal_cam_xyz(Pick_branch_l)
                    pick_branch_r = cal_cam_xyz(Pick_branch_r)
                    place_branch_l = cal_cam_xyz(Place_branch_l)
                    place_branch_r = cal_cam_xyz(Place_branch_r)

                    if pick_branch_l and pick_branch_r and place_branch_l and place_branch_r :
                        print("KeyPoint1 Get")
                    else :
                        print("KeyPoint1 NULL")
                    
                    # isrectangle = False

                if issymmetry:
                    Boxpoints, SidePoints, SCALE = get_maskedge(yolov8_result)
                    Pick_body_l, Pick_body_r, Place_body_l, Place_body_r = get_symmetry_point(Boxpoints, SidePoints, SCALE)

                    pick_body_l = cal_cam_xyz(Pick_body_l)
                    pick_body_r = cal_cam_xyz(Pick_body_r)
                    place_body_l = cal_cam_xyz(Place_body_l)
                    place_body_r = cal_cam_xyz(Place_body_r)
                    side_points = cal_cam_xyz(SidePoints)

                    if pick_body_l and pick_body_r and place_body_l and place_body_r :
                        print("KeyPoint2 Get")
                    else :
                        print("KeyPoint2 NULL")
                

            


            ###################################  GET KEYPOINTS  ##################################
            # if yolov8_result[0].masks:
            if yolov8_result:
                if category in [0, 1, 2, 3, 9, 10]:

                    if (pick_branch_l and pick_branch_r and place_branch_l and place_branch_r):
                        publish_image(pick_branch_l[0][0], pick_branch_l[0][1], pick_branch_l[0][2], "pick_1_l", 0.9)
                        publish_image(place_branch_l[0][0], place_branch_l[0][1], place_branch_l[0][2], "place_1_l", 0.9)
                        
                        publish_image(pick_branch_r[0][0], pick_branch_r[0][1], pick_branch_r[0][2], "pick_1_r", 0.9)
                        publish_image(place_branch_r[0][0], place_branch_r[0][1], place_branch_r[0][2], "place_1_r", 0.9)

                if (pick_body_l and pick_body_r and place_body_l and place_body_r):

                    publish_image(pick_body_l[0][0], pick_body_l[0][1], pick_body_l[0][2], "pick_2_l", 0.9)
                    publish_image(place_body_l[0][0], place_body_l[0][1], place_body_l[0][2], "place_2_l", 0.9)

                    publish_image(pick_body_r[0][0], pick_body_r[0][1], pick_body_r[0][2], "pick_2_r", 0.9)
                    publish_image(place_body_r[0][0], place_body_r[0][1], place_body_r[0][2], "place_2_r", 0.9)

                

                
                if show_points:
                    if category in [0, 1, 2, 3, 9, 10]: #绘制点
                        img1 = color_image
                        for point in Pick_branch_l:
                            cv2.circle(img1, point, 3, (255, 0, 0), 3)
                        for point in Pick_branch_r:
                            cv2.circle(img1, point, 3, (255, 0, 0), 3)
                        for point in Place_branch_l:
                            cv2.circle(img1, point, 3, (0, 255, 0), 3)
                        for point in Place_branch_r:
                            cv2.circle(img1, point, 3, (0, 255, 0), 3)

                    img2 = color_image
                    for point in Pick_body_l:
                        cv2.circle(img2, point, 3, (0, 0, 255), 3)
                    for point in Pick_body_r:
                        cv2.circle(img2, point, 3, (0, 0, 255), 3)
                    for point in Place_body_l:
                        cv2.circle(img2, point, 3, (255, 255, 255), 3)
                    for point in Place_body_r:
                        cv2.circle(img2, point, 3, (255, 255, 255), 3)

                    # for point in SidePoints:
                    #     cv2.circle(img2, point, 3, (0, 255, 255), 3)



            # 在窗口中显示图像
            cv2.imshow('Keypoints', color_image)

            # Press esc or 'q' to close the image window
            key = cv2.waitKey(100)

            if key & 0xFF == ord('q') or key == 27:
                cv2.destroyAllWindows()
                break
            if key == ord('h'):  # 按 'h' 隐藏/显示关键点
                show_points = not show_points

            
    finally:
        # Stop streaming
        if not from_ros:
            orbbec.stop()

    rospy.spin()



