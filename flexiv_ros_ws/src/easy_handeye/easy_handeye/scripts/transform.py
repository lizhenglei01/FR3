#!/usr/bin/env python

import tf2_ros
import geometry_msgs.msg
import numpy as np
import tf.transformations as tft
import yaml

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

def tf1_tf2(tf1, tf2):
    tf1_matrix = transform_to_matrix(tf1)
    tf2_matrix = transform_to_matrix(tf2)
    tf1_tf2_matrix = np.dot(tf1_matrix, tf2_matrix)
    tf1_tf2 = matrix_to_transform(tf1_tf2_matrix)
    return tf1_tf2


# filename = '/home/jiaoda/wy/robot_arms/flexiv_ros_ws/src/dual_arm_robot/scripts/data/rizon_handeyecalibration_left_eye_on_base.yaml'
filename = '/home/jiaoda/.ros/easy_handeye/rizon_handeyecalibration_eye_on_base_with_orbbec_left_trial_1.yaml'
calib = read(filename)
calib = convert(calib)
# print(calib)
tf1 = inverse_tf(calib)
print(tf1)


# filename_r = "/home/jiaoda/wy/robot_arms/flexiv_ros_ws/src/dual_arm_robot/scripts/data/rizon_handeyecalibration_right_eye_on_base.yaml"
filename_r = '/home/jiaoda/.ros/easy_handeye/rizon_handeyecalibration_eye_on_base_with_orbbec_right_trial_4.yaml'
tf2 = read(filename_r)
tf2 = convert(tf2)
print(tf2)

doubletf = tf1_tf2(tf2, tf1)
print(doubletf)

# 将四元数转换为RPY（Roll, Pitch, Yaw）
rpy = tft.euler_from_quaternion([
    doubletf.rotation.x,
    doubletf.rotation.y,
    doubletf.rotation.z,
    doubletf.rotation.w
])


print("doubletf translation x, y, z: {} {} {}".format(doubletf.translation.x, doubletf.translation.y, doubletf.translation.z))
print("doubletf rotation x, y, z, w: {} {} {} {}".format(doubletf.rotation.x, doubletf.rotation.y, doubletf.rotation.z, doubletf.rotation.w))
print("doubletf RPY roll, pitch, yaw: {} {} {}".format(rpy[0], rpy[1], rpy[2]))

inv_doubletf = inverse_tf(doubletf)

rpy = tft.euler_from_quaternion([
    inv_doubletf.rotation.x,
    inv_doubletf.rotation.y,
    inv_doubletf.rotation.z,
    inv_doubletf.rotation.w
])
print("doubletf translation x, y, z: {} {} {}".format(inv_doubletf.translation.x, inv_doubletf.translation.y, inv_doubletf.translation.z))
print("doubletf rotation x, y, z, w: {} {} {} {}".format(inv_doubletf.rotation.x, inv_doubletf.rotation.y, inv_doubletf.rotation.z, inv_doubletf.rotation.w))
print("doubletf RPY roll, pitch, yaw: {} {} {}".format(rpy[0], rpy[1], rpy[2]))
# 取后面这个数值是正确的
