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
from pyorbbecsdk import *
from orbbec_utils import frame_to_bgr_image
from read_ros import orbbec_on_ros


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

#可能需要修改的参数

resolution = [1920,1080]
read_cloud = False  #设为真如果读取相机给出的点云而非计算结果.注意,读取相机点云会使程序慢一倍
from_ros = False    #设为真如果从ros读取视频
yaml_path = '/scripts/config/yolov5s.yaml'  #使用到的模型权重配置路径.如果需要更改模型详细信息,请更改该yaml文件







ros_color = None
ros_depth = None
ros_rgb_intr = None
ros_depth_intr = None





if not from_ros:
    pipeline = Pipeline()
    device = pipeline.get_device()
    device_info = device.get_device_info()
    device_pid = device_info.get_pid()
    config = Config()
    align_mode = 'HW'
    enable_sync = True
    try:
        profile_list = pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
        color_profile = profile_list.get_default_video_stream_profile()
        config.enable_stream(color_profile)
        profile_list = pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
        assert profile_list is not None
        depth_profile = profile_list.get_default_video_stream_profile()
        assert depth_profile is not None
        print("color profile : {}x{}@{}_{}".format(color_profile.get_width(),
                                                    color_profile.get_height(),
                                                    color_profile.get_fps(),
                                                    color_profile.get_format()))
        print("depth profile : {}x{}@{}_{}".format(depth_profile.get_width(),
                                                    depth_profile.get_height(),
                                                    depth_profile.get_fps(),
                                                    depth_profile.get_format()))
        config.enable_stream(depth_profile)
    except Exception as e:
        print(e)
    if align_mode == 'HW':
        if device_pid == 0x066B:
            # Femto Mega does not support hardware D2C, and it is changed to software D2C
            config.set_align_mode(OBAlignMode.SW_MODE)
        else:
            config.set_align_mode(OBAlignMode.HW_MODE)
    elif align_mode == 'SW':
        config.set_align_mode(OBAlignMode.SW_MODE)
    else:
        config.set_align_mode(OBAlignMode.DISABLE)
    if enable_sync:
        try:
            pipeline.enable_frame_sync()
        except Exception as e:
            print(e)
    try:
        pipeline.start(config)
    except Exception as e:
        print(e)


def intrinsics_change(orbbec_intrinsics,orbbec_distortion):
    intr = np.asarray([[orbbec_intrinsics.fx,0,orbbec_intrinsics.cx],[0,orbbec_intrinsics.fy,orbbec_intrinsics.cy],[0,0,1]])
    coeff = np.asarray([orbbec_distortion.k1,orbbec_distortion.k2,orbbec_distortion.p1,orbbec_distortion.p2,orbbec_distortion.k3,orbbec_distortion.k4,orbbec_distortion.k5,orbbec_distortion.k6])
    return [intr,coeff]

def getintrinsics(msg):
    global ros_rgb_intr
    global ros_depth_intr
    if msg.type == 'rgb':
        ros_rgb_intr = [msg.K,msg.D]
    else:
        ros_depth_intr = [msg.K,msg.D]

def get_image(msg,type):
    global ros_color
    global ros_depth
    data = np.asarray(msg.data)
    data.reshape((msg.height,msg.width))
    if type == 'color':
        ros_color = data 
    else:
        ros_depth = data
    

def get_aligned_images(cloud = False,from_ros = False,intr = None):
    if not from_ros:
        while True:
            frames: FrameSet = pipeline.wait_for_frames(100)
            
            device_info = device.get_device_info()
            intr = intrinsics_change(color_profile.get_intrinsic(),color_profile.get_distortion())
            depth_intrin = intrinsics_change(depth_profile.get_intrinsic(),depth_profile.get_distortion())
            if frames is None:
                continue
            color_frame = frames.get_color_frame()
            if color_frame is None:
                continue
            # covert to RGB format

            color_image = frame_to_bgr_image(color_frame)
            if color_image is None:
                print("failed to convert frame to image")
                continue
            depth_frame = frames.get_depth_frame()
            if depth_frame is None:
                continue

            width = depth_frame.get_width()
            height = depth_frame.get_height()
            scale = depth_frame.get_depth_scale()

            depth_data = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
            depth_data = depth_data.reshape((height, width))
            depth_data = depth_data.astype(np.float32) * scale


            # 返回相机内参、深度参数、彩色图、深度图、齐帧中的depth帧
            # orbbec可以直接在硬件上对齐(大概),所以后两个其实是一回事

            # 如果需要点云,则获取点云

            if cloud:
                camera_param = pipeline.get_camera_param()
                points = frames.get_color_point_cloud(camera_param)
                return intr, depth_intrin, color_image, depth_data, depth_data, points
            return intr, depth_intrin, color_image, depth_data, depth_data
    else:
        if ros_color is not None and ros_depth is not None:
            sub1 = rospy.Subscribe('/camera/color/camera_info',CameraInfo,getintrinsics,type ='rgb')
            sub2 = rospy.Subscribe('/camera/depth/camera_info',CameraInfo,getintrinsics,type ='depth')
            color_image = ros_color
            depth_image = ros_depth
            depth_intrin = ros_depth_intr
            intr = ros_rgb_intr
            return intr, depth_intrin, color_image, depth_image, depth_image
        else:
            return None
        
        
        

def deproject(intrinsics,pixel,depth,reverse=[False,False]):
    p = [(pixel[0]-intrinsics[0][0][2])/intrinsics[0][0][0],(pixel[1]-intrinsics[0][1][2])/intrinsics[0][1][1]]
    if reverse[0]:
        p[0] = -p[0]
    if reverse[1]:
        p[1] = -p[1]
    return [depth*p[0],depth*p[1],depth]

def numpy2cloud(points,colors,stamp = 0,seq = 10):
    colors = (colors/255).astype(np.float32)
    points = points.astype(np.float32)
    msg = PointCloud2()
    msg.height = 1
    msg.width = len(points)
    msg.fields = [PointField('x',0,PointField.FLOAT32,1),
                  PointField('y',4,PointField.FLOAT32,1),
                  PointField('z',8,PointField.FLOAT32,1),
                  PointField('r',12,PointField.FLOAT32,1),
                  PointField('g',16,PointField.FLOAT32,1),
                  PointField('b',20,PointField.FLOAT32,1)]
    msg.point_step = 24
    msg.row_step = msg.point_step*msg.width
    msg.is_dense = np.isfinite(points).all()
    msg.is_bigendian = False
    data = np.hstack((points,colors))
    msg.data = data.tobytes()
    msg.header.frame_id='camera_link'
    return msg

def cloud2cloud(cloud,stamp = 0,seq = 10):
    cloud[:,3:] = (cloud[:,3:]/255)
    cloud = cloud.astype(np.float32)
    msg = PointCloud2()
    msg.height = 1
    msg.width = len(cloud)
    msg.fields = [PointField('x',0,PointField.FLOAT32,1),
                  PointField('y',4,PointField.FLOAT32,1),
                  PointField('z',8,PointField.FLOAT32,1),
                  PointField('r',12,PointField.FLOAT32,1),
                  PointField('g',16,PointField.FLOAT32,1),
                  PointField('b',20,PointField.FLOAT32,1)]
    msg.point_step = 24
    msg.row_step = msg.point_step*msg.width
    msg.is_dense = np.isfinite(cloud[0:3]).all()
    msg.is_bigendian = False
    msg.data = cloud.tobytes()
    msg.header.frame_id='camera_link'
    return msg

def publish_cloud_from_orbbec(cloud,publisher,resolution = [1920,1080],scale = 4):
    points = []
    for i in range(int(resolution[1]/scale)):
        for j in range(int(resolution[0]/scale)):
            now = i*resolution[0]*scale+j*scale
            points.append([cloud[now][2]/1000,-cloud[now][0]/1000,-cloud[now][1]/1000,cloud[now][3],cloud[now][4],cloud[now][5]])
    msg = cloud2cloud(np.asarray(points))
    publisher.publish(msg)

def publish_cloud(color,depth,intrinsics,publisher,scale=4):
    points = []
    colors = []
    c_compressed = color[::scale,::scale,:]
    d_compressed = depth[::scale,::scale]
    intr = []
    intr.append(np.asarray(intrinsics[0])/scale)
    for i in range(len(c_compressed)):
        for j in range(len(c_compressed[i])):
            points.append(deproject(intr,[j,i],d_compressed[i][j],reverse = [True,True]))
            colors.append(c_compressed[i][j])
    points = np.asarray(points)/1000
    colors = np.asarray(colors)
    points[:, [0, 1, 2]] = points[:, [2, 0, 1]]
    colors[:, [0, 2]] = colors[:, [2, 0]]
    msg = numpy2cloud(points,colors)
    publisher.publish(msg)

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
    
    # ros初始化
    rospack = rospkg.RosPack()
    package_path = rospack.get_path('rs_yolo')
    rospy.init_node('ros_yolo')
    pub = rospy.Publisher("/detect_result_out", Info, queue_size=10)
    pub2 = rospy.Publisher("/original_orbbec_point_cloud", PointCloud2, queue_size=10)
    pub3 = rospy.Publisher("/orbbec_point_cloud", PointCloud2, queue_size=10)
    if from_ros:
        sub1 = rospy.Subscriber('/camera/color/image_raw',Image,get_image,'rgb')
        sub2 = rospy.Subscriber('/camera/depth/image_raw',Image,get_image,'depth')
        sub3 = rospy.Subscriber('/camera/depth/image_raw',Image,get_image,'depth')

    print("[INFO] YoloV5目标检测-程序启动")
    print("[INFO] 开始YoloV5模型加载")
    # YOLOV5模型配置文件(YAML格式)的路径 yolov5_yaml_path
    model = YoloV5(yolov5_yaml_path = package_path + '/scripts/config/yolov5s.yaml')
    # model = YoloV5(yolov5_yaml_path = package_path + '/scripts/config/yolov5sforbottle.yaml')
    print("[INFO] 完成YoloV5模型加载")

    try:
        # while True:
        while not rospy.is_shutdown():
            # Wait for a coherent pair of frames: depth and color
            loop_start = time.time()
            if read_cloud:
                intr, depth_intrin, color_image, depth_image, aligned_depth_frame,cloud = get_aligned_images(True)  # 获取对齐的图像与相机内参
                publish_cloud_from_orbbec(cloud,pub2,resolution=resolution, scale = 8)
                if compare:
                    publish_cloud(color_image,depth_image,intr,pub3,scale = 8)
            else:
                intr, depth_intrin, color_image, depth_image, aligned_depth_frame = get_aligned_images(False)  # 获取对齐的图像与相机内参
                publish_cloud(color_image,depth_image,intr,pub3,scale = 8)
            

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
            pipeline.stop()

    rospy.spin()


