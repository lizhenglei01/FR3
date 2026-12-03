/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2013, SRI International
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of SRI International nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Sachin Chitta, Dave Coleman, Mike Lautman */

#include <thread>
#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Float64.h>
#include <geometry_msgs/TransformStamped.h>
#include "rs_yolo/Info.h" // 包含自定义消息的头文件 消息类型查看：rs_yolo/msg/Info.msg
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <std_msgs/String.h>
#include <tf2/utils.h>
#include <cmath>

#include "utils.h"
#include "grav.h"
#include "moveit_plan.h"


// 手的右方补偿
double loop_x = -0.015, loop_y = 0.125, loop_z = 0.7;
double sponge_x = -0.015, sponge_y = 0.125, sponge_z = -0.015;
double rotation_x = 0, rotation_y = 1, rotation_z = 0, rotation_w = 0;
bool debug_type = true;

// The circle constant tau = 2*pi. One tau is one rotation in radians.
const double tau = 2 * M_PI;

// 获取yolo检测结果，发布瓶子相对于相机的tf
void detectResultCallback(const rs_yolo::Info::ConstPtr &msg)
{
  // ROS_INFO("Received detection: x=%f, y=%f, z=%f, classification=%s, confidence=%f",
  //          msg->x, msg->y, msg->z, msg->classification.c_str(), msg->confidence);

  double camera_x, camera_y, camera_z;
  static MovingAverageFilter<Position> filter_loop(10, 0.01), filter_sponge(10, 0.01);
  if (msg->confidence < 0.3)
    return;
  if (msg->classification == "loop" || msg->classification == "sponge")
  { // 在这里修改识别的标签名
    camera_x = msg->z;
    camera_y = -msg->x;
    camera_z = -msg->y;

    MovingAverageFilter<Position> *filter;
    if (msg->classification == "loop")
    {
      filter = &filter_loop;
    }
    else if (msg->classification == "sponge")
    {
      filter = &filter_sponge;
    }
    filter->update(Position(camera_x, camera_y, camera_z));
    if (filter->ready())
    {
      // 创建一个tf广播器
      static tf2_ros::TransformBroadcaster br;
      geometry_msgs::TransformStamped transformStamped;

      // 设置tf的头信息
      transformStamped.header.stamp = ros::Time::now();
      transformStamped.header.frame_id = "camera_link"; // 假设您想将其相对于世界坐标系发布
      transformStamped.child_frame_id = msg->classification;

      // 设置变换的位置
      transformStamped.transform.translation = filter->average.to_geometry_msgs();

      Eigen::Quaterniond initial_quaternion(sqrt(2) / 2, -sqrt(2) / 2, 0, 0);
      Eigen::Quaterniond rotation_quaternion(0.5, 0, 0, 0.866);
      // 计算旋转后的四元数
      Eigen::Quaterniond rotated_quaternion = initial_quaternion * rotation_quaternion;
      rotated_quaternion = initial_quaternion;

      // // 旋转到指定位置
      transformStamped.transform.rotation.x = rotated_quaternion.x();
      transformStamped.transform.rotation.y = rotated_quaternion.y();
      transformStamped.transform.rotation.z = rotated_quaternion.z();
      transformStamped.transform.rotation.w = rotated_quaternion.w();

      // 发布tf
      br.sendTransform(transformStamped);
    }
  }
}

bool getBottlePoseRelativeToBaseLink(geometry_msgs::Pose &target_pose, std::string classification)
{
  tf2_ros::Buffer tfBuffer;
  tf2_ros::TransformListener tfListener(tfBuffer);
  ros::Time now = ros::Time::now();

  std::chrono::milliseconds dur(300);
  std::this_thread::sleep_for(dur);

  try
  {
    // 等待变换变得可用
    geometry_msgs::TransformStamped transformStamped = tfBuffer.lookupTransform("base_link", classification,
                                                                                ros::Time(0));
    // 定义欧拉角
    double roll = 0.0 * M_PI / 180.0;    // 绕x轴旋转
    double pitch = 180.0 * M_PI / 180.0; // 绕y轴旋转
    double yaw = 0.0 * M_PI / 180.0;     // 绕z轴旋转
    // double yaw = 90.0 * M_PI / 180.0;   // 绕z轴旋转

    // 创建一个AngleAxis对象
    Eigen::AngleAxisd rollAngle(Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
    Eigen::AngleAxisd pitchAngle(Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));
    Eigen::AngleAxisd yawAngle(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));

    // 将AngleAxis对象相乘得到旋转矩阵
    Eigen::Matrix3d rotationMatrix = (rollAngle * pitchAngle * yawAngle).toRotationMatrix(); // 按照x,y,z顺序旋转

    // 将旋转矩阵转换为四元数
    Eigen::Quaterniond rotation_quaternion(rotationMatrix);

    Eigen::Quaterniond initial_quaternion(1, 0, 0, 0);

    // 计算旋转后的四元数
    Eigen::Quaterniond rotated_quaternion = initial_quaternion * rotation_quaternion;

    // 将获取到的坐标转换为target_pose，并加上补偿值
    target_pose.orientation.x = rotated_quaternion.x();
    target_pose.orientation.y = rotated_quaternion.y();
    target_pose.orientation.z = rotated_quaternion.z();
    target_pose.orientation.w = rotated_quaternion.w();

    target_pose.position.x = transformStamped.transform.translation.x;
    target_pose.position.y = transformStamped.transform.translation.y;
    target_pose.position.z = transformStamped.transform.translation.z;

   if (classification == "loop")
    {
      target_pose.position.x += loop_x;
      target_pose.position.y += loop_y;
      target_pose.position.z += loop_z;
    }
    else if (classification == "sponge")
    {
      target_pose.position.x += sponge_x;
      target_pose.position.y += sponge_y;
      target_pose.position.z += sponge_z;
    }

    ROS_INFO_STREAM("Target position: " << "x: " << target_pose.position.x << ", y: " << target_pose.position.y << ", z: " << target_pose.position.z);
    ROS_INFO_STREAM("Target orientation: " << "x: " << target_pose.orientation.x << ", y: " << target_pose.orientation.y << ", z: " << target_pose.orientation.z << ", w: " << target_pose.orientation.w);

    return true;
  }
  catch (tf2::TransformException &ex)
  {
    ROS_WARN("%s", ex.what());
    return false;
  }
}

void applyRotationToPose(geometry_msgs::Pose &target_pose)
{

  Eigen::Quaterniond initial_quaternion(target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
  // 创建另一个四元数来表示第二次旋转
  Eigen::Quaterniond second_rotation_quaternion(0, 0, 1, 0); // 绕z轴旋转180度
  // 将第二次旋转应用到target_pose1的姿态中
  Eigen::Quaterniond final_quaternion = initial_quaternion * second_rotation_quaternion;

  // 将获取到的坐标转换为target_pose，并加上补偿值
  target_pose.orientation.x = final_quaternion.x();
  target_pose.orientation.y = final_quaternion.y();
  target_pose.orientation.z = final_quaternion.z();
  target_pose.orientation.w = final_quaternion.w();
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "grav_planning");
  ros::NodeHandle node_handle;
  std::string robot_name;

  ros::Publisher hand_position_pub = node_handle.advertise<std_msgs::String>("roscontrol", 1000);
  ros::Publisher force_control_pub = node_handle.advertise<std_msgs::String>("forcecontrol", 1000);
  ros::Subscriber detect_result_sub = node_handle.subscribe("/detect_result_out", 1000, detectResultCallback);
  // ros::Publisher finger_width_pub = node_handle.advertise<flexiv_msgs::GravCommand>("/grav_command_topic", 1000);

  node_handle.getParam("/compensation_loop/x", loop_x);
  node_handle.getParam("/compensation_loop/y", loop_y);
  node_handle.getParam("/compensation_loop/z", loop_z);
  node_handle.getParam("/compensation_sponge/x", sponge_x);
  node_handle.getParam("/compensation_sponge/y", sponge_y);
  node_handle.getParam("/compensation_sponge/z", sponge_z);
  node_handle.getParam("/debug_type", debug_type);
  node_handle.getParam("/robot_name", robot_name);

  std::cout << "robot_name: " << robot_name << std::endl;

  Grav grav_r(node_handle);
  Grav grav_l(node_handle,"left");

  ros::AsyncSpinner spinner(3);
  spinner.start();

  Moveit_plan moveit_r_plan(debug_type, robot_name);
  Moveit_plan moveit_l_plan(debug_type, robot_name = "l_rizon");

  std_msgs::String msg;

  while (ros::ok())
  {

    moveit_r_plan.visual_tools.deleteAllMarkers();
    moveit_l_plan.visual_tools.deleteAllMarkers();



    moveit_r_plan.plan_home();
    moveit_l_plan.plan_home();

    grav_r.openGripper(10);
    grav_l.openGripper(10);

    // moveit_plan.visual_tools.prompt("Press 'next' to start a new task");

    sleep(3);
    geometry_msgs::Pose target_pose1, target_pose2;
    
    bool success;



    success = false;
    while (ros::ok() && !success)
    {
      if (getBottlePoseRelativeToBaseLink(target_pose1, "loop"))
      {
        ROS_INFO("Successfully got loop pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for loop pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }



    std::vector<geometry_msgs::Pose> waypoints;

    Eigen::Quaterniond pose1_orientation(target_pose1.orientation.w, target_pose1.orientation.x, target_pose1.orientation.y, target_pose1.orientation.z);

    waypoints.clear();
    waypoints.push_back(target_pose1);
    target_pose1.position.z -= 0.06; // 夹爪先移动到环上方6cm处
    waypoints.push_back(target_pose1);
    moveit_r_plan.plan_some_poses(waypoints);

    if (debug_type)
    {
      moveit_r_plan.visual_tools.prompt("Press 'next' to close the gripper");
    }
    grav_r.closeGripper(10);
    sleep(1);

    target_pose1.position.z += 0.25;
    moveit_r_plan.plan_to_pose(target_pose1);

    geometry_msgs::PoseStamped grasp_ori;
    grasp_ori.pose.orientation.x = pose1_orientation.x();
    grasp_ori.pose.orientation.y = pose1_orientation.y();
    grasp_ori.pose.orientation.z = pose1_orientation.z();
    grasp_ori.pose.orientation.w = pose1_orientation.w();
    printf("x=%f,y=%f,z=%f,w=%f \n",pose1_orientation.x(),pose1_orientation.y(),pose1_orientation.z(),pose1_orientation.w());

    double yaw = 0;
    double pitch = 180;
    double roll = 270;

    double cy = cos(yaw/180*M_PI * 0.5);
    double sy = sin(yaw/180*M_PI * 0.5);
    double cp = cos(pitch/180*M_PI * 0.5);
    double sp = sin(pitch/180*M_PI * 0.5);
    double cr = cos(roll/180*M_PI * 0.5);
    double sr = sin(roll/180*M_PI * 0.5);

    double qw = cy * cp * cr + sy * sp * sr;
    double qx = cy * cp * sr - sy * sp * cr;
    double qy = sy * cp * sr + cy * sp * cr;
    double qz = sy * cp * cr - cy * sp * sr;

    target_pose1.orientation.x = qx;
    target_pose1.orientation.y = qy;
    target_pose1.orientation.z = qz;
    target_pose1.orientation.w = qw;
    printf("x=%f,y=%f,z=%f,w=%f \n",target_pose1.orientation.x,target_pose1.orientation.y,target_pose1.orientation.z,target_pose1.orientation.w);

    moveit_r_plan.plan_to_pose(target_pose1);

    
    
    
    success = false;
    while (ros::ok() && !success)
    {
      if (getBottlePoseRelativeToBaseLink(target_pose2, "sponge"))
      {
        ROS_INFO("Successfully got sponge pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for sponge pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }

    waypoints.clear();
    waypoints.push_back(target_pose2);
    target_pose2.position.z -= 0.06; // 夹爪先移动到环上方6cm处
    waypoints.push_back(target_pose2);
    moveit_l_plan.plan_some_poses(waypoints);
    if (debug_type)
    {
      moveit_l_plan.visual_tools.prompt("Press 'next' to close the gripper");
    }
    grav_l.closeGripper(5);
    sleep(1);
    target_pose2.position.z += 0.25;
    moveit_l_plan.plan_to_pose(target_pose2);
    // moveit_l_plan.rotate_end_effector(false);

    yaw = 90;
    pitch = 180;
    roll = 0;

    cy = cos(yaw/180*M_PI * 0.5);
    sy = sin(yaw/180*M_PI * 0.5);
    cp = cos(pitch/180*M_PI * 0.5);
    sp = sin(pitch/180*M_PI * 0.5);
    cr = cos(roll/180*M_PI * 0.5);
    sr = sin(roll/180*M_PI * 0.5);

    qw = cy * cp * cr + sy * sp * sr;
    qx = cy * cp * sr - sy * sp * cr;
    qy = sy * cp * sr + cy * sp * cr;
    qz = sy * cp * cr - cy * sp * sr;

    target_pose1.orientation.x = qx;
    target_pose1.orientation.y = qy;
    target_pose1.orientation.z = qz;
    target_pose1.orientation.w = qw;

    target_pose1.position.y += 0.20;
    target_pose1.position.z += 0.025;
    moveit_l_plan.plan_to_pose(target_pose1);
    target_pose1.position.y -= 0.07;
    moveit_l_plan.plan_to_pose(target_pose1);
    // waypoints.clear();
    // target_pose1.position.y += 0.20; // 夹爪先移动到环右方6cm处
    // waypoints.push_back(target_pose1);
    // target_pose1.position.y -= 0.20; // 夹爪先移动到环右方6cm处
    // waypoints.push_back(target_pose1);
    // moveit_l_plan.plan_some_poses(waypoints);

    break;
  }

  ros::shutdown();
  return 0;
}
