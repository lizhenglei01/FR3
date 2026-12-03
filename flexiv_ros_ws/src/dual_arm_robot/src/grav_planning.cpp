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

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/DisplayRobotState.h>
#include <moveit_msgs/DisplayTrajectory.h>

#include <moveit_msgs/AttachedCollisionObject.h>
#include <moveit_msgs/CollisionObject.h>

#include <moveit_visual_tools/moveit_visual_tools.h>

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

#include "grav.h"



// The circle constant tau = 2*pi. One tau is one rotation in radians.
const double tau = 2 * M_PI;

// 获取yolo检测结果，发布瓶子相对于相机的tf
void detectResultCallback(const rs_yolo::Info::ConstPtr& msg)
{
  printf("callback");
  // ROS_INFO("Received detection: x=%f, y=%f, z=%f, classification=%s, confidence=%f",
  //          msg->x, msg->y, msg->z, msg->classification.c_str(), msg->confidence);
  
  double camera_x, camera_y, camera_z;
  if(msg->classification == "bottle"){
    camera_x = msg->z;
    camera_y = - msg->x;
    camera_z = - msg->y;

    // 创建一个tf广播器
    static tf2_ros::TransformBroadcaster br;
    geometry_msgs::TransformStamped transformStamped;

    // 设置tf的头信息
    transformStamped.header.stamp = ros::Time::now();
    transformStamped.header.frame_id = "camera_link";  // 假设您想将其相对于世界坐标系发布
    transformStamped.child_frame_id = "bottle";

    // 设置变换的位置
    transformStamped.transform.translation.x = camera_x;
    transformStamped.transform.translation.y = camera_y;
    transformStamped.transform.translation.z = camera_z;
// xyzw
// wxyz

    Eigen::Quaterniond initial_quaternion(sqrt(2)/2, -sqrt(2)/2, 0, 0);
    Eigen::Quaterniond rotation_quaternion(0.5, 0, 0, 0.866);
    // 计算旋转后的四元数
    Eigen::Quaterniond rotated_quaternion =  initial_quaternion  * rotation_quaternion;
    rotated_quaternion = initial_quaternion;

    // // 旋转到指定位置
    transformStamped.transform.rotation.x = rotated_quaternion.x();
    transformStamped.transform.rotation.y = rotated_quaternion.y();
    transformStamped.transform.rotation.z = rotated_quaternion.z();
    transformStamped.transform.rotation.w = rotated_quaternion.w();

    // transformStamped.transform.rotation.x = 0;
    // transformStamped.transform.rotation.y = 1;
    // transformStamped.transform.rotation.z = 0;
    // transformStamped.transform.rotation.w = 0;

    // 发布tf
    br.sendTransform(transformStamped);
  }
}


// 将获取到的坐标转换为target_pose，并加上补偿值 bottle的补偿值
// const double compensation_x = -0.0034;
// const double compensation_y = -0.0099;
// const double compensation_z = 0.0915;

// cup的补偿值 [-0.021, 0.2093, -0.009]
// //手的正上方补偿
// const double compensation_x = -0.021;
// const double compensation_y = 0.25;
// const double compensation_z = -0.009;
// const double rotation_x = 0;
// const double rotation_y = 1;
// const double rotation_z = 0;
// const double rotation_w = 0;

//手的右方补偿
const double compensation_x = -0.025;
const double compensation_y = 0.18;
const double compensation_z = -0.025;
const double rotation_x = 0;
const double rotation_y = 1;
const double rotation_z = 0;
const double rotation_w = 0;

const double tag_x = 0.630866;
const double tag_y = -0.398471;
const double tag_z = 0.0786866;


bool getBottlePoseRelativeToBaseLink(geometry_msgs::Pose &target_pose) {
  tf2_ros::Buffer tfBuffer;
  tf2_ros::TransformListener tfListener(tfBuffer);
  ros::Time now = ros::Time::now();

  std::chrono::milliseconds dur(300);
  std::this_thread::sleep_for(dur);

  try {
    // 等待变换变得可用
    geometry_msgs::TransformStamped transformStamped = tfBuffer.lookupTransform("base_link", "bottle",
                                           ros::Time(0));

    // 定义欧拉角
    double roll = 90.0 * M_PI / 180.0;  // 绕x轴旋转
    double pitch = 0.0 * M_PI / 180.0; // 绕y轴旋转
    double yaw = 0.0 * M_PI / 180.0;   // 绕z轴旋转

    // 创建一个AngleAxis对象
    Eigen::AngleAxisd rollAngle(Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
    Eigen::AngleAxisd pitchAngle(Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));
    Eigen::AngleAxisd yawAngle(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));

    // 将AngleAxis对象相乘得到旋转矩阵
    Eigen::Matrix3d rotationMatrix = (yawAngle * pitchAngle * rollAngle).toRotationMatrix();

    // 将旋转矩阵转换为四元数
    Eigen::Quaterniond rotation_quaternion(rotationMatrix);

    Eigen::Quaterniond initial_quaternion(0, 0, 1, 0);

    // 计算旋转后的四元数
    Eigen::Quaterniond rotated_quaternion =  initial_quaternion  * rotation_quaternion;


    // 将获取到的坐标转换为target_pose，并加上补偿值
    target_pose.orientation.x = rotated_quaternion.x();
    target_pose.orientation.y = rotated_quaternion.y();
    target_pose.orientation.z = rotated_quaternion.z();
    target_pose.orientation.w = rotated_quaternion.w();
    target_pose.position.x = transformStamped.transform.translation.x;
    target_pose.position.y = transformStamped.transform.translation.y;
    target_pose.position.z = transformStamped.transform.translation.z;

    ROS_INFO_STREAM("Target position: " << "x: " << target_pose.position.x << ", y: " << target_pose.position.y << ", z: " << target_pose.position.z);
    ROS_INFO_STREAM("Target orientation: " << "x: " << target_pose.orientation.x << ", y: " << target_pose.orientation.y << ", z: " << target_pose.orientation.z << ", w: " << target_pose.orientation.w);

    target_pose.position.x = transformStamped.transform.translation.x + compensation_x;
    target_pose.position.y = transformStamped.transform.translation.y + compensation_y;
    target_pose.position.z = transformStamped.transform.translation.z + compensation_z;
 
    return true;
  } catch (tf2::TransformException &ex) {
    ROS_WARN("%s", ex.what());
    return false;
  }
}

void openGripper(ros::Publisher& force_control_pub, ros::Publisher& hand_position_pub) {
  std_msgs::String msg;
  msg.data = "50/10/0";
  sleep(0.5);

  force_control_pub.publish(msg);
  for (int i=0; i<5; i++){
      msg.data = "0/0/0/0/0/0";
      hand_position_pub.publish(msg);
      sleep(0.5);
  }
}
void executeForceControlledGrasp(ros::Publisher& force_control_pub, ros::Publisher& hand_position_pub) {
    std_msgs::String msg;

    msg.data = "50/10/0";
    force_control_pub.publish(msg);

    msg.data = "0/0/0/0/0/0";
    hand_position_pub.publish(msg);

    msg.data = "50/10/1";
    force_control_pub.publish(msg);
    sleep(5);
}

void applyRotationToPose(geometry_msgs::Pose& target_pose) {
    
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


int main(int argc, char** argv)
{
  ros::init(argc, argv, "grav_planning");
  ros::NodeHandle node_handle;

  ros::Publisher hand_position_pub = node_handle.advertise<std_msgs::String>("roscontrol", 1000);
  ros::Publisher force_control_pub = node_handle.advertise<std_msgs::String>("forcecontrol", 1000);
  ros::Subscriber detect_result_sub = node_handle.subscribe("/detect_result_out", 1000, detectResultCallback);
  // ros::Publisher finger_width_pub = node_handle.advertise<flexiv_msgs::GravCommand>("/grav_command_topic", 1000);
  Grav grav(node_handle);

  ros::AsyncSpinner spinner(3);
  spinner.start();

  static const std::string PLANNING_GROUP = "r_rizon_arm";

  moveit::planning_interface::MoveGroupInterface move_group_interface(PLANNING_GROUP);

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

  const moveit::core::JointModelGroup* joint_model_group =
      move_group_interface.getCurrentState()->getJointModelGroup(PLANNING_GROUP);

  move_group_interface.setMaxVelocityScalingFactor(1);
  move_group_interface.setMaxAccelerationScalingFactor(1);

  namespace rvt = rviz_visual_tools;
  moveit_visual_tools::MoveItVisualTools visual_tools("base_link");
  visual_tools.deleteAllMarkers();

  visual_tools.loadRemoteControl();

  Eigen::Isometry3d text_pose = Eigen::Isometry3d::Identity();
  text_pose.translation().z() = 1.0;
  visual_tools.publishText(text_pose, "MoveGroupInterface Demo", rvt::WHITE, rvt::XLARGE);
  visual_tools.trigger();

  ROS_INFO_NAMED("tutorial", "Planning frame: %s", move_group_interface.getPlanningFrame().c_str());

  ROS_INFO_NAMED("tutorial", "Available Planning Groups:");
  std::copy(move_group_interface.getJointModelGroupNames().begin(),
            move_group_interface.getJointModelGroupNames().end(), std::ostream_iterator<std::string>(std::cout, ", "));



  //修改从这里开始
  moveit_msgs::CollisionObject collision_object;
  collision_object.header.frame_id = move_group_interface.getPlanningFrame();

  // The id of the object is used to identify it.
  collision_object.id = "box1";

  // Define a box to add to the world.
  shape_msgs::SolidPrimitive primitive;
  primitive.type = primitive.BOX;
  primitive.dimensions.resize(3);
  primitive.dimensions[primitive.BOX_X] = 1;
  primitive.dimensions[primitive.BOX_Y] = 0.2;
  primitive.dimensions[primitive.BOX_Z] = 1;

  // Define a pose for the box (specified relative to frame_id)
  geometry_msgs::Pose box_pose;
  box_pose.orientation.w = 1.0;
  box_pose.position.x = 0.5;
  box_pose.position.y = -0.51;
  box_pose.position.z = 0;

  collision_object.primitives.push_back(primitive);
  collision_object.primitive_poses.push_back(box_pose);
  collision_object.operation = collision_object.ADD;

  std::vector<moveit_msgs::CollisionObject> collision_objects;
  collision_objects.push_back(collision_object);

  // Now, let's add the collision object into the world
  // (using a vector that could contain additional objects)
  ROS_INFO_NAMED("tutorial", "Add an object into the world");
  planning_scene_interface.addCollisionObjects(collision_objects);
  //修改从这里结束

  visual_tools.trigger();
  // visual_tools.prompt("all started!");

  // grav.closeGripper();
  // visual_tools.prompt("closed gripper!\n");

  // grav.openGripper();
  // visual_tools.prompt("opened gripper!\n");


  // grav_command_msg.control_mode = 1;
  // grav_command_msg.commands = {5, 0, 0};
  // finger_width_pub.publish(grav_command_msg);
  // visual_tools.prompt("closed gripper!\n");

  sleep(0.5);
  std_msgs::String msg;

  while(ros::ok()){

    grav.openGripper();

    moveit::planning_interface::MoveGroupInterface::Plan my_plan;

    // visual_tools.prompt("Press 'next' to plan home");
    bool success = false;

    move_group_interface.setNamedTarget("home");
    success = (move_group_interface.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    
    std::vector<std::string> link_names = joint_model_group -> getLinkModelNames();
    std::cout << "link_names: ";
    for (auto link_name : link_names)
    {
      std::cout << link_name << " ";
    }
    std::cout << std::endl;
    
    move_group_interface.setEndEffectorLink("tcp");

    std::cout << "end effector link: " << move_group_interface.getEndEffectorLink() << std::endl;
    // visual_tools.prompt("Press 'next' to plan home");


    visual_tools.publishTrajectoryLine(my_plan.trajectory_, joint_model_group->getLinkModel("flange"), joint_model_group, rviz_visual_tools::BLUE);

    visual_tools.trigger();
    // visual_tools.prompt("Press 'next' to execute the plan");

    move_group_interface.execute(my_plan);



    visual_tools.prompt("Press 'next' to start a new plan");



    // Planning to a Pose goal
    // ^^^^^^^^^^^^^^^^^^^^^^^
    // We can plan a motion for this group to a desired pose for the
    // end-effector.
    geometry_msgs::Pose target_pose1;
    success = false;

    while (ros::ok() && !success) {
      if (getBottlePoseRelativeToBaseLink(target_pose1)) {
        ROS_INFO("Successfully got bottle pose relative to base_link.");
        success = true;
        // 在这里可以继续使用target_pose1进行规划等操作
      } else {
        ROS_INFO("Waiting for bottle pose relative to base_link...");
        ros::Duration(0.1).sleep(); // 等待0.1秒后再次尝试
      }
    }

    // target_pose1.orientation.x = 1.0;
    // target_pose1.position.x = 0.65;
    // target_pose1.position.y = 0.12;
    // target_pose1.position.z = 0.43;
    
    // move_group_interface.setPoseTarget(target_pose1, "tcp");

    std::vector<geometry_msgs::Pose> waypoints;
    waypoints.push_back(target_pose1);
    target_pose1.position.y -= 0.06;
    waypoints.push_back(target_pose1);

    moveit_msgs::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.01;
    double fraction = move_group_interface.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
    // visual_tools.prompt("Press 'next' to execute the path");
    move_group_interface.execute(trajectory);


  /*
    success = (move_group_interface.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    ROS_INFO_NAMED("tutorial", "Visualizing plan 1 (pose goal) %s", success ? "" : "FAILED");
    // Visualizing plans
    // ^^^^^^^^^^^^^^^^^
    // We can also visualize the plan as a line with markers in RViz.
    ROS_INFO_NAMED("tutorial", "Visualizing plan 1 as trajectory line");
    visual_tools.publishAxisLabeled(target_pose1, "pose1");
    visual_tools.publishText(text_pose, "Pose Goal", rvt::WHITE, rvt::XLARGE);
    // visual_tools.publishTrajectoryLine(my_plan.trajectory_, joint_model_group);

    const std::vector<std::string>& joint_names = joint_model_group->getJointModelNames();
    std::string last_joint_name = joint_names.back();
    ROS_INFO_NAMED("tutorial", "joint_names");
    std::copy(joint_model_group->getJointModelNames().begin(),
            joint_model_group->getJointModelNames().end(), std::ostream_iterator<std::string>(std::cout, ", "));

    visual_tools.publishTrajectoryLine(my_plan.trajectory_, joint_model_group->getLinkModel("link7"), joint_model_group, rviz_visual_tools::BLUE);

    visual_tools.trigger();
    // visual_tools.prompt("Press 'next' to execute the plan");

    move_group_interface.execute(my_plan);
    // visual_tools.prompt("Press 'next' to move the arm");

    // move_group_interface.setStartStateToCurrentState();
    target_pose1.position.y -= 0.06;
    move_group_interface.setPoseTarget(target_pose1, "tcp");
    success = (move_group_interface.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    move_group_interface.execute(my_plan);
*/

    // visual_tools.prompt("Press 'next' to execute the manipulation");

    grav.closeGripper();

    sleep(1);


    // visual_tools.prompt("Press 'next' to plan home");

    move_group_interface.setNamedTarget("home");
    success = (move_group_interface.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    
    visual_tools.publishTrajectoryLine(my_plan.trajectory_, joint_model_group->getLinkModel("link7"), joint_model_group, rviz_visual_tools::BLUE);

    visual_tools.trigger();
    // visual_tools.prompt("Press 'next' to execute the plan");

    move_group_interface.execute(my_plan);

    // visual_tools.prompt("Press 'next' to plan home");
    

    // visual_tools.prompt("Press 'next' to plan to the initial pose");


    // 将当前的姿态设置为规划的起点姿态
    move_group_interface.setStartStateToCurrentState();
    target_pose1.position.z += 0.3;
    // applyRotationToPose(target_pose1);
    move_group_interface.setPoseTarget(target_pose1, "tcp");
    success = (move_group_interface.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    visual_tools.publishTrajectoryLine(my_plan.trajectory_, joint_model_group->getLinkModel("link7"), joint_model_group, rviz_visual_tools::BLUE);

    visual_tools.trigger();
    // visual_tools.prompt("Press 'next' to execute the plan");

    move_group_interface.execute(my_plan);
    
    // visual_tools.prompt("Press 'next' to open the gripper");
    grav.openGripper();
    sleep(1);
    target_pose1.position.y += 0.06;
    move_group_interface.setPoseTarget(target_pose1, "tcp");
    success = (move_group_interface.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    move_group_interface.execute(my_plan);
  }
  
  ros::shutdown();
  return 0;
}
