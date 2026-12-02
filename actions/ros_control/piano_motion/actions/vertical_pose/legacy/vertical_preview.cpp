#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <Eigen/Geometry>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <ros/ros.h>

namespace
{
constexpr double kHomeStartTolerance = 0.005;
const char* kGroup = "dual_rizon_arm";

std::map<std::string, double> readHome(const std::string& path)
{
  boost::property_tree::ptree data;
  boost::property_tree::read_json(path, data);
  std::map<std::string, double> result;
  for (const auto& arm : { std::string("left"), std::string("right") })
  {
    const std::string prefix = arm == "left" ? "l_" : "r_";
    int index = 1;
    for (const auto& value : data.get_child(arm + ".q_rad"))
    {
      const double q = value.second.get_value<double>();
      if (!std::isfinite(q))
        throw std::runtime_error("Home contains a non-finite joint angle");
      result[prefix + "joint" + std::to_string(index++)] = q;
    }
    if (index != 8)
      throw std::runtime_error("Home must contain seven joints for each arm");
  }
  return result;
}

geometry_msgs::Pose downwardPose(const Eigen::Isometry3d& home_flange,
                                 double x_offset, double z_offset)
{
  const Eigen::Vector3d down(0.0, 0.0, -1.0);
  Eigen::Vector3d x = home_flange.linear().col(0);
  x.z() = 0.0;
  if (x.norm() < 1e-6)
    x = Eigen::Vector3d::UnitX();
  x.normalize();
  Eigen::Vector3d y = down.cross(x).normalized();
  Eigen::Matrix3d rotation;
  rotation.col(0) = x;
  rotation.col(1) = y;
  rotation.col(2) = down;
  Eigen::Quaterniond q(rotation);

  geometry_msgs::Pose pose;
  pose.position.x = home_flange.translation().x() + x_offset;
  pose.position.y = home_flange.translation().y();
  pose.position.z = home_flange.translation().z() + z_offset;
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

bool planAndShow(moveit::planning_interface::MoveGroupInterface& group,
                 moveit_visual_tools::MoveItVisualTools& visuals,
                 const moveit::core::JointModelGroup* joint_group,
                 const moveit::core::RobotModelConstPtr& model,
                 moveit::planning_interface::MoveGroupInterface::Plan& plan,
                 const std::string& title)
{
  if (group.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS ||
      plan.trajectory_.joint_trajectory.points.empty())
  {
    ROS_ERROR_STREAM("Planning failed: " << title);
    return false;
  }
  visuals.deleteAllMarkers();
  visuals.publishText(Eigen::Isometry3d::Identity(), title, rviz_visual_tools::WHITE,
                      rviz_visual_tools::LARGE);
  visuals.publishTrajectoryLine(plan.trajectory_, model->getLinkModel("l_tcp"),
                                joint_group, rviz_visual_tools::BLUE);
  visuals.publishTrajectoryLine(plan.trajectory_, model->getLinkModel("r_tcp"),
                                joint_group, rviz_visual_tools::GREEN);
  visuals.trigger();
  ROS_INFO_STREAM("Planned " << title << " with " << plan.trajectory_.joint_trajectory.points.size()
                              << " trajectory points");
  return true;
}

void applyEndState(moveit::core::RobotState& state,
                   const moveit::planning_interface::MoveGroupInterface::Plan& plan)
{
  const auto& trajectory = plan.trajectory_.joint_trajectory;
  const auto& last = trajectory.points.back();
  if (trajectory.joint_names.size() != last.positions.size())
    throw std::runtime_error("Planned trajectory has mismatched joint names and positions");
  for (std::size_t i = 0; i < trajectory.joint_names.size(); ++i)
    state.setVariablePosition(trajectory.joint_names[i], last.positions[i]);
  state.update();
}
}  // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "vertical_preview");
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle private_nh("~");
  bool execute = false;
  private_nh.param("execute", execute, false);
  bool step = true;
  private_nh.param("step", step, true);
  std::string home_file;
  private_nh.param<std::string>("home_file", home_file, "");

  try
  {
    if (home_file.empty())
      throw std::runtime_error("home_file parameter is empty");
    const auto home = readHome(home_file);
    moveit::planning_interface::MoveGroupInterface group(kGroup);
    group.setPlanningTime(15.0);
    group.setNumPlanningAttempts(10);
    group.setMaxVelocityScalingFactor(0.1);
    group.setMaxAccelerationScalingFactor(0.1);
    const auto model = group.getRobotModel();
    const auto* joint_group = model->getJointModelGroup(kGroup);
    const auto* left_group = model->getJointModelGroup("l_rizon_arm");
    const auto* right_group = model->getJointModelGroup("r_rizon_arm");
    if (!joint_group || !left_group || !right_group ||
        !model->getLinkModel("l_flange") || !model->getLinkModel("r_flange") ||
        !model->getLinkModel("l_tcp") || !model->getLinkModel("r_tcp"))
      throw std::runtime_error("MoveIt model is missing dual_rizon_arm or Grav links");

    auto current = group.getCurrentState(10.0);
    if (!current)
      throw std::runtime_error("No current MoveIt robot state");
    if (execute)
    {
      for (const auto& joint : home)
      {
        if (std::abs(current->getVariablePosition(joint.first) - joint.second) > kHomeStartTolerance)
          throw std::runtime_error("Robot is not near recorded home; run backhome.py both home first");
      }
    }

    moveit::core::RobotState home_state(*current);
    for (const auto& joint : home)
      home_state.setVariablePosition(joint.first, joint.second);
    home_state.update();
    if (!home_state.satisfiesBounds(joint_group))
      throw std::runtime_error("Recorded home violates MoveIt joint bounds");

    moveit_visual_tools::MoveItVisualTools visuals(group.getPlanningFrame());
    visuals.loadRemoteControl();
    visuals.deleteAllMarkers();
    visuals.trigger();

    moveit::core::RobotState vertical_state(home_state);
    bool found_ik = false;
    for (const double dz : { 0.0, -0.06, -0.12, -0.18, -0.23 })
    {
      for (const double dx : { 0.0, -0.05, -0.10, -0.15 })
      {
        const auto left = downwardPose(home_state.getGlobalLinkTransform("l_flange"), dx, dz);
        const auto right = downwardPose(home_state.getGlobalLinkTransform("r_flange"), dx, dz);
        vertical_state = home_state;
        if (vertical_state.setFromIK(left_group, left, "l_flange", 0.2) &&
            vertical_state.setFromIK(right_group, right, "r_flange", 0.2))
        {
          ROS_INFO_STREAM("Candidate offset x=" << dx << " z=" << dz
                          << "; flange heights left=" << left.position.z
                          << " right=" << right.position.z);
          found_ik = true;
          break;
        }
      }
      if (found_ik)
        break;
    }
    if (!found_ik)
      throw std::runtime_error("No IK solution for vertical candidate in search region");
    vertical_state.update();
    if (!vertical_state.satisfiesBounds(joint_group))
      throw std::runtime_error("Vertical IK candidate exceeds joint bounds");
    for (const auto& side : { std::string("l"), std::string("r") })
    {
      const auto& tcp = vertical_state.getGlobalLinkTransform(side + "_tcp");
      const double down_alignment = tcp.linear().col(2).dot(Eigen::Vector3d(0.0, 0.0, -1.0));
      ROS_INFO_STREAM(side << " TCP height=" << tcp.translation().z()
                           << " m, down alignment=" << down_alignment);
      if (down_alignment < 0.99 || tcp.translation().z() < -0.45)
        throw std::runtime_error("Candidate TCP is not sufficiently vertical or is too low");
    }
    std::vector<double> vertical_joints;
    vertical_state.copyJointGroupPositions(joint_group, vertical_joints);
    group.setStartState(home_state);
    if (!group.setJointValueTarget(vertical_joints))
      throw std::runtime_error("Failed to set vertical joint goals");

    moveit::planning_interface::MoveGroupInterface::Plan down_plan;
    if (!planAndShow(group, visuals, joint_group, model, down_plan, "Preview: Grav down"))
      return 2;
    if (execute)
    {
      visuals.prompt("Review both paths, then press Next to move Grav down");
      if (group.execute(down_plan) != moveit::core::MoveItErrorCode::SUCCESS)
        throw std::runtime_error("Execution of downward plan failed; home return was not started");
      group.setStartStateToCurrentState();
    }
    else
    {
      if (step)
        visuals.prompt("Review downward plan; press Next to preview return home");
      applyEndState(home_state, down_plan);
      group.setStartState(home_state);
    }

    group.clearPoseTargets();
    if (!group.setJointValueTarget(home))
      throw std::runtime_error("Failed to set recorded home target");
    moveit::planning_interface::MoveGroupInterface::Plan home_plan;
    if (!planAndShow(group, visuals, joint_group, model, home_plan, "Preview: return home"))
      return 3;
    if (execute)
    {
      visuals.prompt("Review return path, then press Next to return home");
      if (group.execute(home_plan) != moveit::core::MoveItErrorCode::SUCCESS)
        throw std::runtime_error("Execution of home return failed");
    }
    else
    {
      ROS_INFO("Preview only: no robot command was sent. Use execute:=true only after reviewing paths.");
      if (step)
        visuals.prompt("Review return path; press Next to finish preview");
      else
        ros::Duration(5.0).sleep();
    }
    return 0;
  }
  catch (const std::exception& error)
  {
    ROS_ERROR_STREAM(error.what());
    return 1;
  }
}
