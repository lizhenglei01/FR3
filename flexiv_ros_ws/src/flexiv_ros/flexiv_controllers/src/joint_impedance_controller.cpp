

#include <flexiv_controllers/joint_impedance_controller.h>
#include <pluginlib/class_list_macros.hpp>

namespace flexiv_controllers {

JointImpedanceController::~JointImpedanceController()
{
    sub_command_.shutdown();
}

bool JointImpedanceController::init(
    hardware_interface::EffortJointInterface* hw, ros::NodeHandle& nh)
{
    // Get joint name from parameter server
    std::vector<std::string> joint_names;
    if (!nh.getParam("joints", joint_names)) {
        ROS_ERROR("JointImpedanceController: Could not parse joint names");
    }
    if (joint_names.size() != 7) {
        ROS_ERROR_STREAM(
            "JointImpedanceController: Wrong number of joint names, got "
            << joint_names.size() << " instead of 7 names!");
        return false;
    }

    // Get controller gains
    if (!nh.getParam("k_p", k_p_)) {
        ROS_ERROR("JointImpedanceController: No k_p parameters provided!");
        return false;
    }
    if (!nh.getParam("k_d", k_d_)) {
        ROS_ERROR("JointImpedanceController: No k_d parameters provided!");
        return false;
    }
    if (!nh.getParam("k_i", k_i_)) {
        ROS_ERROR("JointImpedanceController: No k_i parameters provided!");
        return false;
    }
    if (k_p_.size() != num_joints_) {
        ROS_ERROR("JointImpedanceController: k_p should be of size 7");
        return false;
    }
    if (k_d_.size() != num_joints_) {
        ROS_ERROR("JointImpedanceController: k_d should be of size 7");
        return false;
    }
    if (k_i_.size() != num_joints_) {
        ROS_ERROR("JointImpedanceController: k_i should be of size 7");
        return false;
    }
    resetIntegralError();
    for (auto i = 0ul; i < k_p_.size(); i++) {
        if (k_p_[i] < 0 || k_d_[i] < 0 || k_i_[i] < 0) {
            ROS_ERROR("JointImpedanceController: Wrong impedance parameters!");
            return false;
        }
    }

    // Start command subscriber
    sub_command_ = nh.subscribe<flexiv_msgs::JointPosVel>(
        "command", 1, &JointImpedanceController::setCommandCB, this);

    // Get joint handles from hardware interface
    joints_.resize(num_joints_);
    for (std::size_t i = 0; i < num_joints_; ++i) {
        try {
            joints_[i] = hw->getHandle(joint_names[i]);
        } catch (const hardware_interface::HardwareInterfaceException& e) {
            ROS_ERROR_STREAM(
                "JointImpedanceController: Exception getting joint handles: "
                << e.what());
            return false;
        }
    }

    // Get URDF info about joints
    urdf::Model urdf;
    if (!urdf.initParamWithNodeHandle("robot_description", nh)) {
        ROS_ERROR("JointImpedanceController: Failed to parse urdf file");
        return false;
    }
    joints_urdf_.resize(num_joints_);
    for (std::size_t i = 0; i < num_joints_; ++i) {
        joints_urdf_[i] = urdf.getJoint(joint_names[i]);
        if (!joints_urdf_[i]) {
            ROS_ERROR(
                "JointImpedanceController: Could not find joint '%s' in urdf",
                joint_names[i].c_str());
            return false;
        }
    }

    // 初始化 FollowJointTrajectory action server
    traj_as_ = std::make_unique<actionlib::SimpleActionServer<control_msgs::FollowJointTrajectoryAction>>(
        nh, "follow_joint_trajectory", false);
    traj_as_->registerGoalCallback(boost::bind(&JointImpedanceController::trajGoalCb, this));
    traj_as_->registerPreemptCallback(boost::bind(&JointImpedanceController::trajPreemptCb, this));
    traj_as_->start();

    return true;
}

void JointImpedanceController::setCommand(std::array<double, 7> pos_command)
{
    command_struct_.has_velocity_ = false;
    for (std::size_t i = 0; i < num_joints_; ++i) {
        command_struct_.positions_[i] = pos_command[i];
    }

    command_.writeFromNonRT(command_struct_);
}

void JointImpedanceController::setCommand(
    std::array<double, 7> pos_command, std::array<double, 7> vel_command)
{
    command_struct_.has_velocity_ = true;
    for (std::size_t i = 0; i < num_joints_; ++i) {
        command_struct_.positions_[i] = pos_command[i];
        command_struct_.velocities_[i] = vel_command[i];
    }

    command_.writeFromNonRT(command_struct_);
}

void JointImpedanceController::starting(const ros::Time& /*time*/)
{
    std::array<double, 7> pos_command;

    for (std::size_t i = 0; i < num_joints_; ++i) {
        pos_command[i] = joints_[i].getPosition();
        enforceJointLimits(i, pos_command[i]);
        command_struct_.positions_[i] = pos_command[i];
    }
    command_struct_.has_velocity_ = false;

    command_.initRT(command_struct_);

    traj_running_ = false;

    resetIntegralError();
}

void JointImpedanceController::update(
    const ros::Time& /*time*/, const ros::Duration& period)
{
    command_struct_ = *(command_.readFromRT());

    for (std::size_t i = 0; i < num_joints_; ++i) {
        // Get current joint positions and velocities
        double q = joints_[i].getPosition();        //这是关节的实际位置
        double dq = joints_[i].getVelocity();       //这是关节的实际速度

        // Get target positions and velocities
        double q_des = command_struct_.positions_[i];   //这是关节的目标位置
        double dq_des = 0;
        if (command_struct_.has_velocity_) {
            dq_des = command_struct_.velocities_[i];    //这是关节的目标速度
        }

        enforceJointLimits(i, q_des);
        double error = q_des - q;
        integral_error_[i] += error * period.toSec();
        // integral_error_[i] += error;
        // Compute torque
        double tau = k_p_[i] * (q_des - q) + k_d_[i] * (dq_des - dq) + k_i_[i] * integral_error_[i];
        // printf("joint i %d error x: %f\n", (int)i, q_des - q);
        joints_[i].setCommand(tau);         //输出力矩
    }

    if (traj_running_) {
        trajUpdate();
    }
}


void JointImpedanceController::trajGoalCb()
{
    auto goal = traj_as_->acceptNewGoal();
    trajectory_ = goal->trajectory;
    traj_start_ = ros::Time::now();
    traj_duration_ = trajectory_.points.back().time_from_start;
    traj_index_ = 0;
    traj_running_ = true;
}

void JointImpedanceController::trajPreemptCb()
{
    traj_as_->setPreempted();
    traj_running_ = false;
}

void JointImpedanceController::trajUpdate()
{
    ros::Time current_time = ros::Time::now();
    ros::Duration elapsed_time = current_time - traj_start_;

    if (elapsed_time > traj_duration_) {
        traj_running_ = false;
        traj_as_->setSucceeded();
        return;
    }

    while(ros::Time::now() > (traj_start_ + trajectory_.points[traj_index_+1].time_from_start)) {
        traj_index_++;
    }

    // 计算插值比例
    double t = elapsed_time.toSec();
    double t0 = trajectory_.points[traj_index_].time_from_start.toSec();
    double t1 = trajectory_.points[traj_index_ + 1].time_from_start.toSec();
    double dt = t1 - t0;
    double tau = (t - t0) / dt;
    double ratio = (t - t0) / (t1 - t0);


    // 插值计算位置和速度
    std::array<double, 7> pos_command;
    std::array<double, 7> vel_command;
    for (size_t i = 0; i < num_joints_; ++i) {
        double p0 = trajectory_.points[traj_index_].positions[i];
        double p1 = trajectory_.points[traj_index_ + 1].positions[i];
        double v0 = 0.0;
        double v1 = 0.0;

        if (!trajectory_.points[traj_index_].velocities.empty() &&
            !trajectory_.points[traj_index_ + 1].velocities.empty()) {
            v0 = trajectory_.points[traj_index_].velocities[i];
            v1 = trajectory_.points[traj_index_ + 1].velocities[i];

            // 三次多项式插值
            pos_command[i] = (2 * std::pow(tau, 3) - 3 * std::pow(tau, 2) + 1) * p0 +
                            (std::pow(tau, 3) - 2 * std::pow(tau, 2) + tau) * dt * v0 +
                            (-2 * std::pow(tau, 3) + 3 * std::pow(tau, 2)) * p1 +
                            (std::pow(tau, 3) - std::pow(tau, 2)) * dt * v1;

            vel_command[i] = (6 * std::pow(tau, 2) - 6 * tau) * p0 / dt +
                            (3 * std::pow(tau, 2) - 4 * tau + 1) * v0 +
                            (-6 * std::pow(tau, 2) + 6 * tau) * p1 / dt +
                            (3 * std::pow(tau, 2) - 2 * tau) * v1;

            setCommand(pos_command, vel_command);
        } else {
            pos_command[i] = p0 + ratio * (p1 - p0);
            setCommand(pos_command);
        }
    }
}

void JointImpedanceController::setCommandCB(
    const flexiv_msgs::JointPosVelConstPtr& msg)
{
    std::array<double, 7> command_positions;
    std::array<double, 7> command_velocities;
    if (msg->positions.size() == num_joints_
        && msg->velocities.size() == num_joints_) {
        memcpy(
            &command_positions, &msg->positions[0], sizeof(command_positions));
        memcpy(&command_velocities, &msg->velocities[0],
            sizeof(command_velocities));
        setCommand(command_positions, command_velocities);
    } else if (msg->positions.size() == num_joints_
               && msg->velocities.size() != num_joints_) {
        memcpy(
            &command_positions, &msg->positions[0], sizeof(command_positions));
        setCommand(command_positions);
    } else {
        ROS_ERROR(
            "JointImpedanceController: Invalid command message received!");
    }
}

void JointImpedanceController::enforceJointLimits(
    int joint_index, double& pos_command)
{
    if (joints_urdf_[joint_index]->type == urdf::Joint::REVOLUTE
        || joints_urdf_[joint_index]->type == urdf::Joint::PRISMATIC) {
        if (pos_command
            > joints_urdf_[joint_index]->limits->upper) // above upper limnit
        {
            pos_command = joints_urdf_[joint_index]->limits->upper;
        } else if (pos_command < joints_urdf_[joint_index]
                                     ->limits->lower) // below lower limit
        {
            pos_command = joints_urdf_[joint_index]->limits->lower;
        }
    }
}

} // namespace flexiv_controllers

PLUGINLIB_EXPORT_CLASS(flexiv_controllers::JointImpedanceController,
    controller_interface::ControllerBase)
