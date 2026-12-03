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

#include "utils.h"
#include "grav.h"
#include "moveit_plan.h"
#include "dual_moveit_plan.h"

// 手的右方补偿
double left_x = -0.015, left_y = 0.125, left_z = 0.7;
double right_x = -0.015, right_y = 0.125, right_z = -0.015;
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
    static MovingAverageFilter<Position>  filter_pick_1_r(10, 0.05), filter_place_1_r(10, 0.05),
                                          filter_pick_1_l(10, 0.05), filter_place_1_l(10, 0.05),
                                          filter_pick_2_r(10, 0.05), filter_place_2_r(10, 0.05),
                                          filter_pick_2_l(10, 0.05), filter_place_2_l(10, 0.05);
    if (msg->confidence < 0.5)
      return;
    // 在这里修改识别的标签名
    camera_x = msg->z;
    camera_y = -msg->x;
    camera_z = -msg->y;

    MovingAverageFilter<Position> *filter;
    if (msg->classification == "pick_1_r")
    {
      filter = &filter_pick_1_r;
    }
    else if (msg->classification == "place_1_r")
    {
      filter = &filter_place_1_r;
    }
    else if (msg->classification == "pick_1_l")
    {
      filter = &filter_pick_1_l;
    }
    else if (msg->classification == "place_1_l")
    {
      filter = &filter_place_1_l;
    }
    else if (msg->classification == "pick_2_r")
    {
      filter = &filter_pick_2_r;
    }
    else if (msg->classification == "place_2_r")
    {
      filter = &filter_place_2_r;
    }
    else if (msg->classification == "pick_2_l")
    {
      filter = &filter_pick_2_l;
    }
    else if (msg->classification == "place_2_l")
    {
      filter = &filter_place_2_l;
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

bool getPoseToBaseLink(geometry_msgs::Pose &target_pose, std::string classification)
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
    double yaw = 0.0 * M_PI / 180.0;   // 绕z轴旋转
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
    
    if (!classification.empty()) {
        // 获取最后一个字符
      char last_char = classification.back();

      if (last_char == 'r') {
        target_pose.position.x += right_x;
        target_pose.position.y += right_y;
        target_pose.position.z += right_z;
      }

      else if (last_char == 'l') {
        target_pose.position.x += left_x;
        target_pose.position.y += left_y;
        target_pose.position.z += left_z;
      }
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

  node_handle.getParam("/compensation_right/x", right_x);
  node_handle.getParam("/compensation_right/y", right_y);
  node_handle.getParam("/compensation_right/z", right_z);
  node_handle.getParam("/compensation_left/x", left_x);
  node_handle.getParam("/compensation_left/y", left_y);
  node_handle.getParam("/compensation_left/z", left_z);
  node_handle.getParam("/debug_type", debug_type);
  node_handle.getParam("/robot_name", robot_name);

  std::cout << "robot_name: " << robot_name << std::endl;

  Grav l_grav(node_handle, "left");
  Grav r_grav(node_handle);

  ros::AsyncSpinner spinner(3);
  spinner.start();

  Dual_moveit_plan dual_moveit_plan(debug_type, "dual_rizon");
  Moveit_plan r_moveit_plan(debug_type, "r_rizon");
  Moveit_plan l_moveit_plan(debug_type, "l_rizon");

  std_msgs::String msg;

  while (ros::ok())
  {

    r_moveit_plan.visual_tools.deleteAllMarkers();
    l_moveit_plan.visual_tools.deleteAllMarkers();


    sleep(0.5);

    r_grav.openGripper();
    l_grav.openGripper();

    dual_moveit_plan.plan_home();

    sleep(3);
    geometry_msgs::Pose pose_pick_1_r, pose_pick_1_l, pose_pick_2_r, pose_pick_2_l,
                        pose_place_1_r, pose_place_1_l, pose_place_2_r, pose_place_2_l;
    bool success;

    success = false;0; //移
    while (ros::ok() && !success)
    {
      if (getPoseToBaseLink(pose_pick_1_r, "pick_1_r"))
      {
        ROS_INFO("Successfully got pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }

    success = false;
    while (ros::ok() && !success)
    {
      if (getPoseToBaseLink(pose_pick_1_l, "pick_1_l"))
      {
        ROS_INFO("Successfully got pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }

    success = false;
    while (ros::ok() && !success)
    {
      if (getPoseToBaseLink(pose_place_1_r, "place_1_r"))
      {
        ROS_INFO("Successfully got pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }

    success = false;
    while (ros::ok() && !success)
    {
      if (getPoseToBaseLink(pose_place_1_l, "place_1_l"))
      {
        ROS_INFO("Successfully got pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }


    pose_place_1_l.position.z = pose_pick_1_l.position.z; //确定左右臂抓取点和放置点只有y轴不同
    pose_place_1_l.position.x = pose_pick_1_l.position.x;

    pose_place_1_r.position.z = pose_pick_1_r.position.z;
    pose_place_1_r.position.x = pose_pick_1_r.position.x;


    // pose_pick_1_r.position.z += 0.025;  //长袖加上这几行,短袖注释掉
    // pose_pick_1_l.position.z += 0.02;
    // pose_place_1_r.position.z += 0.03;
    // pose_place_1_l.position.z += 0.03;



    // /////////////////////////////////original code////////////////////////////////////////////
    // pose_pick_1_l.position.x += 0.10;
    // pose_pick_1_r.position.x += 0.10;
    // pose_pick_1_r.position.z += 0.09; //移动到抓取点上方,再下降,进行抓取
    // pose_pick_1_r.position.y += 0.04; 
    // pose_pick_1_l.position.z += 0.14;
    // pose_pick_1_l.position.y += -0.04; 

    // dual_moveit_plan.plan_to_pose(pose_pick_1_l, pose_pick_1_r);

    // pose_pick_1_r.position.z -= 0.03;
    // pose_pick_1_l.position.z -= 0.03;
    // dual_moveit_plan.plan_to_pose(pose_pick_1_l, pose_pick_1_r);

    // r_grav.closeGripper(20);
    // l_grav.closeGripper(20);
    // sleep(2);


    // pose_pick_1_r.position.y += 0.03;
    // pose_pick_1_r.position.z += 0.05;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");

    // pose_place_1_r.position.z += 0.08;
    // // pose_place_1_r.position.y -= 0.02; //往外


    // dual_moveit_plan.single_arm_pose(pose_place_1_r,"right");

    // r_grav.openGripper();
    // sleep(2);
    // pose_place_1_r.position.z += 0.05;
    // dual_moveit_plan.single_arm_pose(pose_place_1_r,"right");0; //移
    // r_moveit_plan.plan_home();


    // pose_pick_1_l.position.y -= 0.03;
    // pose_pick_1_l.position.z += 0.05;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");


    // pose_place_1_l.position.z += 0.13;
    // pose_place_1_l.position.x += 0.03;
    // // pose_place_1_r.position.y += 0.02; //往外
    // dual_moveit_plan.single_arm_pose(pose_place_1_l,"left");

    // l_grav.openGripper();
    // sleep(2);
    // pose_place_1_l.position.z += 0.05;
    // dual_moveit_plan.single_arm_pose(pose_place_1_l,"left");
    // l_moveit_plan.plan_home();

    // /////////////////////////////////////////////////////////////


    /////////////////////////////////error recovery copose_place_1_l_zde////////////////////////////////////////////
    pose_pick_1_l.position.x += 0.10;
    pose_pick_1_l.position.y += -0.04;
    // pose_pick_1_l.position.z += 0.18;
    pose_pick_1_l.position.z += 0.25;
    pose_pick_1_r.position.x += 0.10;
    pose_pick_1_r.position.y += 0.02;
    // pose_pick_1_r.position.z += 0.11; //移动到抓取点上方,再下降,进行抓取
    pose_pick_1_r.position.z += 0.18;

    // double pose_pick_1_l_x, pose_pick_1_l_y, pose_pick_1_l_z, pose_place_1_l_x, pose_place_1_l_y, pose_place_1_l_z;
    // pose_pick_1_l_x = pose_pick_1_l.position.x;
    // pose_pick_1_l_y = pose_pick_1_l.position.y;
    // pose_pick_1_l_z = pose_pick_1_l.position.z;
    // pose_place_1_l_x = pose_place_1_l.position.x;
    // pose_place_1_l_y = pose_place_1_l.position.y;
    // pose_place_1_l_z = pose_place_1_l.position.z;

    //// left





    ///////////////////////////////////////////////////////////////////////////
    // // ungrasp
    // pose_pick_1_l.position.z += 0.02;
    // // pose_place_1_l.position.z += 0.10;

    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // pose_pick_1_l.position.z -= 0.03;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // l_grav.closeGripper(20);
    // sleep(2);

    // pose_pick_1_l.position.y -= 0.03;
    // pose_pick_1_l.position.z += 0.05;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // pose_place_1_l.position.z += 0.13;
    // pose_place_1_l.position.x += 0.03;
    // // pose_place_1_r.position.y += 0.02; //往外
    // dual_moveit_plan.single_arm_pose(pose_place_1_l,"left");
    // l_grav.openGripper();
    // sleep(2);

    // pose_place_1_l.position.z += 0.05;
    // dual_moveit_plan.single_arm_pose(pose_place_1_l,"left");
    // l_moveit_plan.plan_home();



    // pose_pick_1_l.position.x -= 0.0;
    // pose_pick_1_l.position.y -= -0.03;
    // pose_pick_1_l.position.z -= 0.02-0.03+0.05;
    // pose_place_1_l.position.x -= 0.03;
    // pose_place_1_l.position.y -= 0.0;
    // pose_place_1_l.position.z -= 0.0+0.13+0.05;
    //////////////////////////////////////////////////////////////////////////








    // ///////////////////////////////////////////////////////////////////////////
    // // imcompletegrasp
    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // pose_pick_1_l.position.z -= 0.03;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // l_grav.closeGripper(20);
    // sleep(2);

    // pose_pick_1_l.position.y -= 0.03;
    // pose_pick_1_l.position.x -= 0.08;
    // pose_pick_1_l.position.z += 0.04;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");

    // // pose_pick_1_l.position.x -= 0.02;
    // // pose_pick_1_l.position.z -= 0.02;
    // // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // l_grav.openGripper();
    // sleep(2);
    // l_moveit_plan.plan_home();

    // pose_pick_1_l.position.z -= 0.035;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // l_grav.closeGripper(20);
    // sleep(2);

    // pose_pick_1_l.position.y -= 0.03;
    // pose_pick_1_l.position.z += 0.05;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // pose_place_1_l.position.z += 0.13;
    // pose_place_1_l.position.x += 0.03;
    // // pose_place_1_r.position.y += 0.02; //往外
    // dual_moveit_plan.single_arm_pose(pose_place_1_l,"left");
    // l_grav.openGripper();
    // sleep(2);

    // // home
    // pose_place_1_l.position.z += 0.05; ////////0107
    // dual_moveit_plan.single_arm_pose(pose_place_1_l,"left"); ////////0107
    // l_moveit_plan.plan_home();
    // //////////////////////////////////////////////////////////////////////////





    // grasp
    dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    pose_pick_1_l.position.z -= 0.03;
    dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    l_grav.closeGripper(20);
    sleep(2);

    // place
    pose_pick_1_l.position.y -= 0.04;
    pose_pick_1_l.position.z += 0.06;
    dual_moveit_plan.single_arm_pose(pose_pick_1_l,"left");
    // pose_place_1_l.position.z += 0.17;
    pose_place_1_l.position.z += 0.25;
    pose_place_1_l.position.x += 0.05;
    // pose_place_1_r.position.y += 0.02; //往外
    dual_moveit_plan.single_arm_pose(pose_place_1_l,"left");
    l_grav.openGripper();
    sleep(2);

    // home
    // pose_place_1_l.position.z += 0.02; ////////0107
    // dual_moveit_plan.single_arm_pose(pose_place_1_l,"left"); ////////0107
    l_moveit_plan.plan_home();






    //// right

    // //// overfold
    // dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");
    // pose_pick_1_r.position.z -= 0.03;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");
    // r_grav.closeGripper(20);
    // sleep(2);

    // pose_pick_1_r.position.y += 0.03;
    // pose_pick_1_r.position.z += 0.05;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");
    // pose_place_1_r.position.x -= 0.08; ////
    // pose_place_1_r.position.y += 0.18; ////
    // pose_place_1_r.position.z += 0.08; 
    // // pose_place_1_r.position.y -= 0.02; //往外
    // dual_moveit_plan.single_arm_pose(pose_place_1_r,"right");
    // r_grav.openGripper();
    // sleep(2);

    // pose_place_1_r.position.z += 0.05; ////////0107
    // dual_moveit_plan.single_arm_pose(pose_place_1_r,"right"); ////////0107
    // r_moveit_plan.plan_home();


    // //// overfold recover
    // dual_moveit_plan.single_arm_pose(pose_place_1_r,"right");
    // pose_place_1_r.position.z -= 0.06; ////////0107
    // dual_moveit_plan.single_arm_pose(pose_place_1_r,"right");
    // r_grav.closeGripper(20);
    // sleep(2);
    // pose_place_1_r.position.z -= 0.07;

    // pose_place_1_r.position.x += 0.08; ////0.13
    // pose_place_1_r.position.y -= 0.18; ////0.13

    // dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");
    // pose_pick_1_r.position.y -= 0.03;
    // pose_pick_1_r.position.z -= 0.05;
    // pose_pick_1_r.position.z += 0.03;
    // dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");
    // r_grav.openGripper(20);
    // sleep(2);
    // r_moveit_plan.plan_home();





    //right
    //grasp
    dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");
    pose_pick_1_r.position.z -= 0.02;
    dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");
    r_grav.closeGripper(20);
    sleep(2);

    // place
    pose_pick_1_r.position.y += 0.03;
    pose_pick_1_r.position.z += 0.05;
    dual_moveit_plan.single_arm_pose(pose_pick_1_r,"right");
    // pose_place_1_r.position.z += 0.15;
    pose_place_1_r.position.z += 0.22; 
    pose_place_1_r.position.x += 0.05;
    pose_place_1_r.position.y += 0.02; //wangli
    dual_moveit_plan.single_arm_pose(pose_place_1_r,"right");
    r_grav.openGripper();
    sleep(2);

    // home
    // pose_place_1_r.position.z += 0.02;  ////////0107
    // dual_moveit_plan.single_arm_pose(pose_place_1_r,"right"); ////////0107
    r_moveit_plan.plan_home();
    /////////////////////////////////////////////////////////////


    success = false;
    while (ros::ok() && !success)
    {
      if (getPoseToBaseLink(pose_pick_2_r, "pick_2_r"))
      {
        ROS_INFO("Successfully got pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }

    success = false;
    while (ros::ok() && !success)
    {
      if (getPoseToBaseLink(pose_pick_2_l, "pick_2_l"))
      {
        ROS_INFO("Successfully got pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试pose_place_2_l.position.z -= 0.05;
    dual_moveit_plan.plan_to_pose(pose_place_2_l, pose_place_2_r);
      }
    }

    success = false;
    while (ros::ok() && !success)
    {
      if (getPoseToBaseLink(pose_place_2_r, "place_2_r"))
      {
        ROS_INFO("Successfully got pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }

    success = false;
    while (ros::ok() && !success)
    {
      if (getPoseToBaseLink(pose_place_2_l, "place_2_l"))
      {
        ROS_INFO("Successfully got pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      }
      else
      {
        ROS_INFO("Waiting for pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }

    pose_pick_2_l.position.y -= 0.03;

    pose_place_2_l.position.z = pose_pick_2_l.position.z;
    pose_place_2_l.position.y = pose_pick_2_l.position.y;

    pose_place_2_r.position.z = pose_pick_2_r.position.z;
    pose_place_2_r.position.y = pose_pick_2_r.position.y;


    pose_pick_2_r.position.z += 0.10;
    pose_pick_2_l.position.z += 0.15;
   
    pose_pick_2_r.position.x += 0.12;
    pose_pick_2_l.position.x += 0.12;
    dual_moveit_plan.plan_to_pose(pose_pick_2_l, pose_pick_2_r);pose_place_2_l.position.z -= 0.05;
    dual_moveit_plan.plan_to_pose(pose_place_2_l, pose_place_2_r);

    pose_pick_2_r.position.z -= 0.03;
    pose_pick_2_l.position.z -= 0.03;
    dual_moveit_plan.plan_to_pose(pose_pick_2_l, pose_pick_2_r);

    r_grav.closeGripper(20);
    l_grav.closeGripper(20);
    sleep(2);

    pose_pick_2_r.position.z += 0.08; // lift 8cm
    pose_pick_2_r.position.x += 0.05;


    pose_pick_2_l.position.z += 0.08; //lift 8cm
    pose_pick_2_l.position.x += 0.05;
    dual_moveit_plan.plan_to_pose(pose_pick_2_l, pose_pick_2_r);

    pose_place_2_r.position.z += 0.13;
    pose_place_2_l.position.z += 0.18;
    pose_place_2_r.position.x += 0.05;
    pose_place_2_l.position.x += 0.05;
    dual_moveit_plan.plan_to_pose(pose_place_2_l, pose_place_2_r);

    // pose_place_2_r.position.z -= 0.02;
    // pose_place_2_l.position.z -= 0.02;
    // pose_place_2_r.position.x += 0.10;
    // pose_place_2_l.position.x += 0.10;
    // dual_moveit_plan.plan_to_pose(pose_place_2_l, pose_place_2_r);

    r_grav.openGripper();
    l_grav.openGripper();

    dual_moveit_plan.plan_home();
    // /////////////////////////////////////////////////////////////////////////////////

    // pose_place_2_r.position.z += 0.13;
    // pose_place_2_l.position.z += 0.19;
    // pose_place_2_r.position.x -= 0.05;
    // pose_place_2_l.position.x -= 0.05;
    // dual_moveit_plan.plan_to_pose(pose_place_2_l, pose_place_2_r);
    // r_grav.openGripper();
    // l_grav.openGripper();
    // dual_moveit_plan.plan_home();





    // pose_place_2_r.position.z -= 0.02;
    // pose_place_2_l.position.z -= 0.02;
    // dual_moveit_plan.plan_to_pose(pose_place_2_l, pose_place_2_r);
    // r_grav.closeGripper();
    // l_grav.closeGripper();




    // pose_place_2_r.position.z += 0.08;
    // pose_place_2_l.position.z += 0.08;
    // pose_place_2_r.position.x += 0.10;
    // pose_place_2_l.position.x += 0.10;
    // dual_moveit_plan.plan_to_pose(pose_place_2_l, pose_place_2_r);

    // // pose_place_2_r.position.z -= 0.02;
    // // pose_place_2_l.position.z -= 0.02;
    // // pose_place_2_r.position.x += 0.10;
    // // pose_place_2_l.position.x += 0.10;
    // // dual_moveit_plan.plan_to_pose(pose_place_2_l, pose_place_2_r);

    // r_grav.openGripper();
    // l_grav.openGripper();

    // dual_moveit_plan.plan_home();



    //  //////////////////////////////////////////////////////////////////////


    // waypoints.clear();
    // waypoints.push_back(pose_place_1_r);
    // pose_place_1_r.position.z -= 0.03;
    // waypoints.push_back(pose_place_1_r);
    // r_moveit_plan.plan_some_poses(waypoints);
    // sleep(1);
    // r_grav.openGripper();
    // sleep(1);
    // r_moveit_plan.plan_home();



    // pose_pick_1_l.position.z += 0.03;
    // l_moveit_plan.plan_to_pose(pose_pick_1_l);


    // waypoints.clear();
    // waypoints.push_back(pose_place_1_l);
    // pose_place_1_l.position.z -= 0.03;
    // waypoints.push_back(pose_place_1_l);
    // l_moveit_plan.plan_some_poses(waypoints);
    // sleep(1);
    // l_grav.openGripper();
    // sleep(1);
    // l_moveit_plan.plan_home();


    
    // waypoints.clear();
    // waypoints.push_back(pose_pick_2_r);
    // pose_pick_2_r.position.z -= 0.06;      //夹爪先移动到上方6cm处
    // waypoints.push_back(pose_pick_2_r);
    // r_moveit_plan.plan_some_poses(waypoints);

    // waypoints.clear();
    // waypoints.push_back(pose_pick_2_l);
    // pose_pick_2_l.position.z -= 0.06;      //夹爪先移动到上方6cm处
    // waypoints.push_back(pose_pick_2_l);
    // l_moveit_plan.plan_some_poses(waypoints);

    // r_grav.closeGripper();
    // l_grav.closeGripper();
    // sleep(1);

    // waypoints.clear();
    // waypoints.push_back(pose_place_2_r);
    // pose_place_2_r.position.z -= 0.06;
    // waypoints.push_back(pose_place_2_r);
    // r_moveit_plan.plan_some_poses(waypoints);
    // sleep(1);
    // r_grav.openGripper();
    // sleep(1);
    // r_moveit_plan.plan_home();


    // waypoints.clear();
    // waypoints.push_back(pose_place_2_l);
    // pose_place_2_l.position.z -= 0.06;
    // waypoints.push_back(pose_place_2_l);
    // l_moveit_plan.plan_some_poses(waypoints);
    // sleep(1);
    // l_grav.openGripper();
    // sleep(1);
    // l_moveit_plan.plan_home();

  }

  ros::shutdown();
  return 0;
}
