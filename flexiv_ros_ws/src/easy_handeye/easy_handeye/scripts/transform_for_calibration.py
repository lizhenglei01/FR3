#!/usr/bin/env python

import tf2_ros
import geometry_msgs.msg
import numpy as np
import tf.transformations as tft
import yaml
import rospy


def transform_to_matrix(transform):
    # 将 Transform 对象转换为变换矩阵
    matrix = tft.quaternion_matrix([
        transform.rotation.x,
        transform.rotation.y,
        transform.rotation.z,
        transform.rotation.w
    ])
    matrix[:3, 3] = [
        transform.translation.x,
        transform.translation.y,
        transform.translation.z
    ]
    return matrix

def matrix_to_transform(matrix):
    # 从变换矩阵中提取四元数和平移向量，创建 Transform 对象
    quaternion = tft.quaternion_from_matrix(matrix)
    translation = matrix[:3, 3]
    transform = geometry_msgs.msg.Transform()
    transform.rotation = geometry_msgs.msg.Quaternion(*quaternion)
    transform.translation = geometry_msgs.msg.Vector3(*translation)
    return transform

def inverse_tf(transform):
    # 构建原始变换矩阵
    transformation_matrix = transform_to_matrix(transform)
    # 计算逆变换矩阵
    inverse_matrix = np.linalg.inv(transformation_matrix)
    # 创建包含四元数和平移向量的对象
    inverse_transform = matrix_to_transform(inverse_matrix)
    return inverse_transform



def read(filename):
    with open(filename, 'r') as file:
        data = yaml.safe_load(file)
    return data


def convert(data_yaml):
    transformation_data = data_yaml['transformation']
    
    # 创建TransformStamped消息
    transform = geometry_msgs.msg.Transform()
    
    # 设置平移部分
    transform.translation.x = transformation_data['x']
    transform.translation.y = transformation_data['y']
    transform.translation.z = transformation_data['z']
    
    # 设置旋转部分（四元数）
    transform.rotation.x = transformation_data['qx']
    transform.rotation.y = transformation_data['qy']
    transform.rotation.z = transformation_data['qz']
    transform.rotation.w = transformation_data['qw']
    
    return transform

pc = [0,0,0]
pr = [0,0,0]

filename = '/home/jiaoda/.ros/easy_handeye/rizon_handeyecalibration_right_eye_on_base.yaml'

calib = read(filename)
calib = convert(calib)
matrix = transform_to_matrix(calib)
rospy.init_node('listener_node')
tfBuffer = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(tfBuffer)
pub = rospy.Publisher('/camera_tcp',geometry_msgs.msg.PoseStamped)


def calculate(pc,pr):
    global matrix
    global pub
    pc.append(1)
    pr.append(1)
    pc_T = np.dot(matrix,pc)
    transform_stamped = geometry_msgs.msg.PoseStamped()
    transform_stamped.pose.position.x = pc_T[0]
    transform_stamped.pose.position.y = pc_T[1]
    transform_stamped.pose.position.z = pc_T[2]
    transform_stamped.header.frame_id = 'mount_link_r'
    pub.publish(transform_stamped)
    
    print(np.linalg.norm(pc_T-pr,2))
    

def callback1(msg):
    global pc
    pc[0] = msg.pose.position.x
    pc[1] = msg.pose.position.y
    pc[2] = msg.pose.position.z
    calculate(pc.copy(),pr.copy())

def callback2(msg):
    global pr
    pr[0] = msg.position.x
    pr[1] = msg.position.y
    pr[2] = msg.position.z



    
    # 发布变换消息


rospy.Subscriber('/aruco_tracker/pose', geometry_msgs.msg.PoseStamped, callback1)
rospy.Subscriber('/tcp_pose', geometry_msgs.msg.Pose, callback2)
while not rospy.is_shutdown():
    calculate(pc.copy(),pr.copy())

rospy.spin()

while True:
    print(pc)







