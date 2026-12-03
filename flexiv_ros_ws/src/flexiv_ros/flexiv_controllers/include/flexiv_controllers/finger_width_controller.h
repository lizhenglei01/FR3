/**
 * @file finger_width_controller.h
 * @brief Gravity compensation controller as a ROS controller. Adapted from
 * ros_controllers/position_controllers
 * @copyright Copyright (C) 2016-2021 Flexiv Ltd. All Rights Reserved.
 * @author Wang Ye 
 */

#ifndef FLEXIV_FINGER_WIDTH_CONTROLLER_HPP_ 
#define FLEXIV_FINGER_WIDTH_CONTROLLER_HPP_


#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>
#include <pluginlib/class_list_macros.h>
#include <realtime_tools/realtime_buffer.h>
// #include <control_msgs/GripperCommand.h>
#include <flexiv_msgs/GravCommand.h>
#include <std_msgs/Float64.h>

namespace flexiv_controllers {

class FingerWidthController : public controller_interface::Controller<hardware_interface::PositionJointInterface> {
private:
    hardware_interface::JointHandle joint_;
    realtime_tools::RealtimeBuffer<double> command_;
    double command_struct_;  // 最新的命令
    ros::Subscriber sub_command_;



    void setCommandCB(
        const std_msgs::Float64::ConstPtr& msg);

public:
    bool init(hardware_interface::PositionJointInterface* hw, ros::NodeHandle& nh) override;

    void starting(const ros::Time& time) override;

    void update(const ros::Time& time, const ros::Duration& period) override;

    void setCommand(double width_command);
};

} // namespace flexiv_controllers

#endif // FLEXIV_FINGER_WIDTH_CONTROLLER_HPP_
