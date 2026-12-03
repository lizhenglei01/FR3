#! /usr/bin/env python3

# 系统
import sys
sys.path.append("/home/jiaoda/wy/robot_arms/flexiv_ros_ws/src/rs_yolo/scripts")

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

class YoloV5:
    def __init__(self, yolov5_yaml_path='./config/yolov5s.yaml'):
        '''初始化'''
        # 载入配置文件
        with open(yolov5_yaml_path, 'r', encoding='utf-8') as f:
            self.yolov5 = yaml.load(f.read(), Loader=yaml.SafeLoader)
        # 随机生成每个类别的颜色
        self.colors = [[np.random.randint(0, 255) for _ in range(
            3)] for class_id in range(self.yolov5['class_num'])]
        # 模型初始化
        self.init_model()

    @torch.no_grad()
    def init_model(self):
        '''模型初始化'''
        # 设置日志输出
        set_logging()
        # 选择计算设备
        device = select_device(self.yolov5['device'])
        # 如果是GPU则使用半精度浮点数 F16
        is_half = device.type != 'cpu'
        # 载入模型

        model = attempt_load(package_path + "/" +
            self.yolov5['weight'], map_location=device)  # 载入全精度浮点数的模型
        input_size = check_img_size(
            self.yolov5['input_size'], s=model.stride.max())  # 检查模型的尺寸
        if is_half:
            model.half()  # 将模型转换为半精度
        # 设置BenchMark，加速固定图像的尺寸的推理
        cudnn.benchmark = True  # set True to speed up constant image size inference
        # 图像缓冲区初始化
        img_torch = torch.zeros(
            (1, 3, self.yolov5['input_size'], self.yolov5['input_size']), device=device)  # init img
        # 创建模型
        # run once
        _ = model(img_torch.half()
                  if is_half else img) if device.type != 'cpu' else None
        self.is_half = is_half  # 是否开启半精度
        self.device = device  # 计算设备
        self.model = model  # Yolov5模型
        self.img_torch = img_torch  # 图像缓冲区

    def preprocessing(self, img):
        '''图像预处理'''
        # 图像缩放
        # 注: auto一定要设置为False -> 图像的宽高不同
        img_resize = letterbox(img, new_shape=(
            self.yolov5['input_size'], self.yolov5['input_size']), auto=False)[0]
        # print("img resize shape: {}".format(img_resize.shape))
        # 增加一个维度
        img_arr = np.stack([img_resize], 0)
        # 图像转换 (Convert) BGR格式转换为RGB
        # 转换为 bs x 3 x 416 x
        # 0(图像i), 1(row行), 2(列), 3(RGB三通道)
        # ---> 0, 3, 1, 2
        # BGR to RGB, to bsx3x416x416
        img_arr = img_arr[:, :, :, ::-1].transpose(0, 3, 1, 2)
        # 数值归一化
        # img_arr =  img_arr.astype(np.float32) / 255.0
        # 将数组在内存的存放地址变成连续的(一维)， 行优先
        # 将一个内存不连续存储的数组转换为内存连续存储的数组，使得运行速度更快
        # https://zhuanlan.zhihu.com/p/59767914
        img_arr = np.ascontiguousarray(img_arr)
        return img_arr

    @torch.no_grad()
    def detect(self, img, canvas=None, view_img=True):
        '''模型预测'''
        # 图像预处理
        img_resize = self.preprocessing(img)  # 图像缩放
        self.img_torch = torch.from_numpy(img_resize).to(self.device)  # 图像格式转换
        self.img_torch = self.img_torch.half(
        ) if self.is_half else self.img_torch.float()  # 格式转换 uint8-> 浮点数
        self.img_torch /= 255.0  # 图像归一化
        if self.img_torch.ndimension() == 3:
            self.img_torch = self.img_torch.unsqueeze(0)
        # 模型推理
        t1 = time_sync()
        pred = self.model(self.img_torch, augment=False)[0]
        # pred = self.model_trt(self.img_torch, augment=False)[0]
        # NMS 非极大值抑制
        pred = non_max_suppression(pred, self.yolov5['threshold']['confidence'],
                                   self.yolov5['threshold']['iou'], classes=None, agnostic=False)
        t2 = time_sync()
        # print("推理时间: inference period = {}".format(t2 - t1))
        # 获取检测结果
        det = pred[0]
        gain_whwh = torch.tensor(img.shape)[[1, 0, 1, 0]]  # [w, h, w, h]

        if view_img and canvas is None:
            canvas = np.copy(img)
        xyxy_list = []
        conf_list = []
        class_id_list = []
        if det is not None and len(det):
            # 画面中存在目标对象
            # 将坐标信息恢复到原始图像的尺寸
            det[:, :4] = scale_coords(
                img_resize.shape[2:], det[:, :4], img.shape).round()
            for *xyxy, conf, class_id in reversed(det):
                class_id = int(class_id)
                xyxy_list.append(xyxy)
                conf_list.append(conf)
                class_id_list.append(class_id)
                if view_img:
                    # 绘制矩形框与标签
                    label = '%s %.2f' % (
                        self.yolov5['class_name'][class_id], conf)
                    self.plot_one_box(
                        xyxy, canvas, label=label, color=self.colors[class_id], line_thickness=3)
        return canvas, class_id_list, xyxy_list, conf_list

    def plot_one_box(self, x, img, color=None, label=None, line_thickness=None):
        ''''绘制矩形框+标签'''
        tl = line_thickness or round(
            0.002 * (img.shape[0] + img.shape[1]) / 2) + 1  # line/font thickness
        color = color or [random.randint(0, 255) for _ in range(3)]
        c1, c2 = (int(x[0]), int(x[1])), (int(x[2]), int(x[3]))
        cv2.rectangle(img, c1, c2, color, thickness=tl, lineType=cv2.LINE_AA)
        if label:
            tf = max(tl - 1, 1)  # font thickness
            t_size = cv2.getTextSize(
                label, 0, fontScale=tl / 3, thickness=tf)[0]
            c2 = c1[0] + t_size[0], c1[1] - t_size[1] - 3
            cv2.rectangle(img, c1, c2, color, -1, cv2.LINE_AA)  # filled
            cv2.putText(img, label, (c1[0], c1[1] - 2), 0, tl / 3,
                        [225, 255, 255], thickness=tf, lineType=cv2.LINE_AA)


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
    
    print("[INFO] YoloV5目标检测-程序启动")
    print("[INFO] 开始YoloV5模型加载")
    # YOLOV5模型配置文件(YAML格式)的路径 yolov5_yaml_path
    model = YoloV5(yaml_path)
    print("[INFO] 完成YoloV5模型加载")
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
            
            # Show images

            yolo_start = time.time()  # 开始计时
            # YoloV5 目标检测
            canvas, class_id_list, xyxy_list, conf_list = model.detect(
                color_image)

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
                    publish_image(camera_xyz_list[i][0], camera_xyz_list[i][1], camera_xyz_list[i][2], model.yolov5['class_name'][class_id_list[i]], conf_list[i])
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


