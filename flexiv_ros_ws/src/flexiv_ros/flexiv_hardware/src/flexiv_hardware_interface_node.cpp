/**
 * @file flexiv_hardware_interface_node.cpp
 * @brief Hardware interface node to run the control loop.
 * @copyright Copyright (C) 2016-2021 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#include <ros/ros.h>
#include <controller_manager/controller_manager.h>

#include "flexiv_hardware/flexiv_hardware_interface.h"

std::unique_ptr<flexiv_hardware::FlexivHardwareInterface>
    flexiv_hardware_interface;


// void gravCommandCallback(const flexiv_msgs::GravCommand::ConstPtr& msg) {
//     // 处理接收到的消息
//     ROS_INFO_STREAM("Received GravCommand with data: " << msg->commands[0] << " " << msg->commands[1] << " " << msg->commands[2]);
// }



int main(int argc, char** argv)
{
    ros::init(argc, argv, "flexiv_hardware_interface_node");
    ros::AsyncSpinner spinner(4);
    spinner.start();

    ros::NodeHandle nh;
    ros::NodeHandle robot_hw_nh("~");


    // Set up timers
    ros::Time timestamp;
    ros::Duration period;
    auto stopwatch_last = std::chrono::steady_clock::now();
    auto stopwatch_now = stopwatch_last;

    // Set up the hardware interface
    flexiv_hardware_interface.reset(
        new flexiv_hardware::FlexivHardwareInterface());
    if (!flexiv_hardware_interface->init(nh, robot_hw_nh)) {
        ROS_ERROR("Failed to initialize Flexiv Hardware Interface.");
        exit(1);
    }

    // Create the controller manager
    controller_manager::ControllerManager cm(
        flexiv_hardware_interface.get(), nh);

    // Get current time and elapsed time since last read
    timestamp = ros::Time::now();
    stopwatch_now = std::chrono::steady_clock::now();
    period.fromSec(std::chrono::duration_cast<std::chrono::duration<double>>(
        stopwatch_now - stopwatch_last)
                       .count());
    stopwatch_last = stopwatch_now;
    
    //用ros消息控制夹爪
    auto grav_command_callback_bound = std::bind(&flexiv_hardware::FlexivHardwareInterface::gravCommandCallback, 
        flexiv_hardware_interface.get(), std::placeholders::_1);

    ros::Subscriber grav_command_sub = nh.subscribe<flexiv_msgs::GravCommand>(
        "grav_command_topic", 10, grav_command_callback_bound);
    //rostopic pub /grav_command_topic flexiv_msgs/GravCommand "commands: [0.0, 0.0, 9.81]"

    ros::Rate rate(1000.0);

    // Control loop - repeatedly calls read() and write() to the hardware
    // interface at a specified frequency
    while (ros::ok()) {
        // Read the current state from hardware
        flexiv_hardware_interface->read(timestamp, period);

        // Get current time and elapsed time since last read
        timestamp = ros::Time::now();
        stopwatch_now = std::chrono::steady_clock::now();
        period.fromSec(
            std::chrono::duration_cast<std::chrono::duration<double>>(
                stopwatch_now - stopwatch_last)
                .count());
        stopwatch_last = stopwatch_now;

        // Update the controller manager
        cm.update(timestamp, period);

        // Write the hardware
        flexiv_hardware_interface->write(timestamp, period);
        // if (period.toSec() > 0.001) {
        //     ROS_INFO("Actual frequency: %.3f Hz", 1.0 / period.toSec());
        // }
        rate.sleep();
    }

    // End the RDK real-time command stream cleanly before destroying Robot.
    // Disconnecting directly from RT_JOINT_POSITION can trigger the robot
    // server's Timeliness Monitor fault.
    flexiv_hardware_interface->stopRobot();
    spinner.stop();
    // flexiv_hardware_interface->stopGripper();
    ROS_INFO_STREAM_NAMED("flexiv_hardware_interface", "Shutting down.");
    return 0;
}
