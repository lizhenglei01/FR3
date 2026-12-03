#!/usr/bin/env python

import rospy
import tf2_ros
import geometry_msgs.msg
from easy_handeye.handeye_calibration import HandeyeCalibration
import numpy as np
import tf.transformations as tft

def inverse_transform(transformation):
    # 构建原始变换矩阵
    transformation_matrix = tft.quaternion_matrix([
        transformation.transform.rotation.x,
        transformation.transform.rotation.y,
        transformation.transform.rotation.z,
        transformation.transform.rotation.w
    ])
    transformation_matrix[:3, 3] = [
        transformation.transform.translation.x,
        transformation.transform.translation.y,
        transformation.transform.translation.z
    ]
    
    # 计算逆变换矩阵
    inverse_matrix = np.linalg.inv(transformation_matrix)
    
    # 创建新的TransformStamped对象
    inverse_transform = geometry_msgs.msg.TransformStamped()
    inverse_transform.header = transformation.header
    inverse_transform.child_frame_id = transformation.child_frame_id
    
    # 提取逆变换的四元数和平移向量
    inv_quaternion = tft.quaternion_from_matrix(inverse_matrix)
    inverse_transform.transform.rotation.x = inv_quaternion[0]
    inverse_transform.transform.rotation.y = inv_quaternion[1]
    inverse_transform.transform.rotation.z = inv_quaternion[2]
    inverse_transform.transform.rotation.w = inv_quaternion[3]
    inverse_transform.transform.translation.x = inverse_matrix[0, 3]
    inverse_transform.transform.translation.y = inverse_matrix[1, 3]
    inverse_transform.transform.translation.z = inverse_matrix[2, 3]
    
    return inverse_transform


rospy.init_node('handeye_calibration_publisher')
while rospy.get_time() == 0.0:
    pass

inverse = rospy.get_param('inverse')
filename = rospy.get_param('calibration_file')

if filename == '':
    rospy.logdebug('No path specified for the calibration file, loading from the standard location')
    filename = HandeyeCalibration.filename_for_namespace(rospy.get_namespace())

rospy.loginfo("Loading the calibration from file: %s", filename)
calib = HandeyeCalibration.from_filename(filename)

if calib.parameters.eye_on_hand:
    overriding_robot_effector_frame = rospy.get_param('robot_effector_frame')
    if overriding_robot_effector_frame != "":
        calib.transformation.header.frame_id = overriding_robot_effector_frame
else:
    overriding_robot_base_frame = rospy.get_param('robot_base_frame')
    if overriding_robot_base_frame != "":
        calib.transformation.header.frame_id = overriding_robot_base_frame
overriding_tracking_base_frame = rospy.get_param('tracking_base_frame')
if overriding_tracking_base_frame != "":
    calib.transformation.child_frame_id = overriding_tracking_base_frame

rospy.loginfo('loading calibration parameters into namespace {}'.format(
    rospy.get_namespace()))
HandeyeCalibration.store_to_parameter_server(calib)

orig = calib.transformation.header.frame_id  # tool or base link
dest = calib.transformation.child_frame_id  # tracking_base_frame

broadcaster = tf2_ros.StaticTransformBroadcaster()
static_transformStamped = geometry_msgs.msg.TransformStamped()

static_transformStamped.header.stamp = rospy.Time.now()
static_transformStamped.header.frame_id = orig
static_transformStamped.child_frame_id = dest

static_transformStamped.transform = calib.transformation.transform

if inverse:
    static_transformStamped.header.frame_id = dest
    static_transformStamped.child_frame_id = orig
    static_transformStamped = inverse_transform(static_transformStamped)

broadcaster.sendTransform(static_transformStamped)
rospy.spin()
