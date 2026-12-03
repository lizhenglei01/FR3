#include <flexiv_controllers/finger_width_controller.h>


namespace flexiv_controllers {

void FingerWidthController::setCommandCB(
    const std_msgs::Float64::ConstPtr& msg)
{
    setCommand(msg->data);
}


bool FingerWidthController::init(hardware_interface::PositionJointInterface* hw, ros::NodeHandle& nh)  {
    // Get joint name from parameter server
    std::vector<std::string> joint_names;
    if (!nh.getParam("joints", joint_names)) {
        ROS_ERROR("Could not find joint name");
        return false;
    }
    if (joint_names.size() != 1) {
        ROS_ERROR_STREAM(
            "FingerWidthController: Wrong number of joint names, got "
            << joint_names.size() << " instead of 1 names!");
        return false;
    }

    try {
        joint_ = hw->getHandle(joint_names[0]);
    } catch (const hardware_interface::HardwareInterfaceException& e) {
        ROS_ERROR_STREAM("Could not find joint '" << joint_names[0] << "' in the hardware interface.");
        return false;
    }

    printf("starting command subscriber\n");
    // Start command subscriber
    sub_command_ = nh.subscribe<std_msgs::Float64>(
        "command", 1000, &FingerWidthController::setCommandCB, this);
        command_struct_ = 0;

    return true;
}

void FingerWidthController::starting(const ros::Time& time)  {
    command_struct_ = 0;
    command_.initRT(command_struct_);
}

// void update(const ros::Time& time, const ros::Duration& period)  {
//     joint_.setCommand(*command_.readFromRT());
// }

void FingerWidthController::update(const ros::Time& time, const ros::Duration& period)  {
    // 更新finger_width_joint的状态
    double new_command = *(command_.readFromRT()); // 设置一个新的状态值，这里假设为0.5
    joint_.setCommand(new_command);
}

void FingerWidthController::setCommand(double width_command) {
    command_struct_ = width_command;
    command_.writeFromNonRT(command_struct_);
}

} // namespace my_robot_controllers

PLUGINLIB_EXPORT_CLASS(flexiv_controllers::FingerWidthController, controller_interface::ControllerBase)