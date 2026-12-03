#include <ros/ros.h>
#include <moveit/move_group_interface/move_group_interface.h>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/DisplayRobotState.h>
#include <moveit_msgs/DisplayTrajectory.h>

#include <moveit_msgs/AttachedCollisionObject.h>
#include <moveit_msgs/CollisionObject.h>

#include <moveit_visual_tools/moveit_visual_tools.h>

namespace rvt = rviz_visual_tools;

class Dual_moveit_plan : public moveit::planning_interface::MoveGroupInterface{
public:
    #define MAX_JOINT7_ANGLE 2.9
    #define MIN_JOINT7_ANGLE -2.9
    std::string PLANNING_GROUP;
    moveit_visual_tools::MoveItVisualTools visual_tools;
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
    const moveit::core::JointModelGroup* joint_model_group;
    const moveit::core::JointModelGroup* r_grav_model_group;
    const moveit::core::JointModelGroup* l_grav_model_group;
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    moveit_msgs::RobotTrajectory l_trajectory;
    bool DEBUG = false;
    bool success;
    moveit::core::RobotStatePtr current_state;
    std::vector<double> joint_group_positions;

    Dual_moveit_plan(bool debug = false, std::string robot_name = "dual_rizon") : 
        MoveGroupInterface(robot_name + "_arm"), 
        visual_tools("base_link"),
        DEBUG(debug),
        PLANNING_GROUP(robot_name + "_arm")
    {
        printf("start0\n");

        //设置最大速度和加速度
        if (DEBUG)
        {
            setMaxVelocityScalingFactor(0.1);
            setMaxAccelerationScalingFactor(0.1);
        }
        else
        {
            setMaxVelocityScalingFactor(1);
            setMaxAccelerationScalingFactor(1);
        }

        joint_model_group = getCurrentState()->getJointModelGroup(PLANNING_GROUP);
        r_grav_model_group = getCurrentState()->getJointModelGroup("r_rizon_grav");
        l_grav_model_group = getCurrentState()->getJointModelGroup("l_rizon_grav");
        // 删除所有标记
        visual_tools.deleteAllMarkers();
        // 加载远程控制
        visual_tools.loadRemoteControl();

        // 添加标题
        Eigen::Isometry3d text_pose = Eigen::Isometry3d::Identity();
        text_pose.translation().z() = 1.0;
        visual_tools.publishText(text_pose, "rizon_arm control", rvt::WHITE, rvt::XLARGE);
        visual_tools.trigger();

        // 打印规划框架和可用规划组
        ROS_INFO_NAMED("tutorial", "Planning frame: %s", getPlanningFrame().c_str());
        ROS_INFO_NAMED("tutorial", "Available Planning Groups:");
        std::copy(getJointModelGroupNames().begin(),
            getJointModelGroupNames().end(), std::ostream_iterator<std::string>(std::cout, ", "));


        // 设置末端执行器
        //setEndEffectorLink({"l_tcp", "r_tcp"});
    }


    void plan_home(){
        // 设置双臂的home状态
        setNamedTarget("dual_home");  // 假设左臂的home状态
        bool dual_success = (plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, r_grav_model_group->getLinkModel("r_tcp"), joint_model_group, rviz_visual_tools::GREEN);
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, l_grav_model_group->getLinkModel("l_tcp"), joint_model_group, rviz_visual_tools::BLUE);
        visual_tools.trigger();
        // 可视化左臂轨迹
        if (!dual_success){
            ROS_ERROR_NAMED("cloth", "Dual arm plan_home failed");
        }

        if(DEBUG){
            visual_tools.prompt("Press 'next' to execute the plan_home");
        }
        if (dual_success)
            execute(my_plan);
    }

    void plan_to_pose(const geometry_msgs::Pose& l_pose, const geometry_msgs::Pose& r_pose){
        
        // 设置多个目标位姿
        bool l_success = (setPoseTarget(l_pose,"l_flange") == moveit::core::MoveItErrorCode::SUCCESS);
        if (l_success) {
            ;
        } else {
            ROS_ERROR_NAMED("l_set", " L_setEndEffectorLink failed");
        }

        bool r_success = (setPoseTarget(r_pose,"r_flange") == moveit::core::MoveItErrorCode::SUCCESS);
        if (r_success) {
            ;
        } else {
            ROS_ERROR_NAMED("r_set", " R_setEndEffectorLink failed");
        }

        // 规划轨迹
        bool success = (plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

        // 执行规划
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, l_grav_model_group->getLinkModel("l_tcp"), joint_model_group, rviz_visual_tools::BLUE);
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, r_grav_model_group->getLinkModel("r_tcp"), joint_model_group, rviz_visual_tools::GREEN);
        if (!success){
            ROS_ERROR_NAMED("Plan", " PLAN failed");
        }
        if(DEBUG){
                visual_tools.prompt("Press 'next' to execute the plan_to_pose");
        }

        if (success)
            execute(my_plan);
    }

    void single_arm_pose(const geometry_msgs::Pose& pose, std::string arm = "right"){
        
        if (arm == "right"){
            bool r_success = (setPoseTarget(pose,"r_flange") == moveit::core::MoveItErrorCode::SUCCESS);
            if (r_success) {
                ;
            } else {
                ROS_ERROR_NAMED("r_set", " R_setEndEffectorLink failed");
            }
            bool l_success = (setPoseTarget(getCurrentPose("l_flange"),"l_flange") == moveit::core::MoveItErrorCode::SUCCESS);
            if (l_success) {
                ;
            } else {
                ROS_ERROR_NAMED("l_set", " L_setEndEffectorLink failed");
            }
        }
        else if (arm == "left"){
            bool l_success = (setPoseTarget(pose,"l_flange") == moveit::core::MoveItErrorCode::SUCCESS);
            if (l_success) {
                ;
            } else {
                ROS_ERROR_NAMED("l_set", " L_setEndEffectorLink failed");
            }
            bool r_success = (setPoseTarget(getCurrentPose("r_flange"),"r_flange") == moveit::core::MoveItErrorCode::SUCCESS);
            if (r_success) {
                ;
            } else {
                ROS_ERROR_NAMED("r_set", " R_setEndEffectorLink failed");
            }
        }

        // 规划轨迹
        bool success = (plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

        // 执行规划
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, l_grav_model_group->getLinkModel("l_tcp"), joint_model_group, rviz_visual_tools::BLUE);
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, r_grav_model_group->getLinkModel("r_tcp"), joint_model_group, rviz_visual_tools::GREEN);
        if(!success) {
            ROS_ERROR_NAMED("Plan", " PLAN failed");
        }
        if(DEBUG){
            visual_tools.prompt("Press 'next' to execute the plan_to_pose");
        }

        if (success)
            execute(my_plan);
    }



    // void plan_some_poses(const std::vector<geometry_msgs::Pose>& l_waypoints, const std::vector<geometry_msgs::Pose>& r_waypoints){
    //     bool success;

    //     double l_fraction = computeCartesianPath(l_waypoints, 0.01, 0.0, l_trajectory);
    //     double r_fraction = computeCartesianPath(r_waypoints, 0.01, 0.0, r_trajectory);
    //     printf("%f\n",l_fraction);
    //     printf("%f\n",r_fraction);
    //     success = (fraction >= 0.9);

    //     visual_tools.publishTrajectoryLine(l_trajectory, l_grav_model_group->getLinkModel("l_tcp"), joint_model_group, rviz_visual_tools::BLUE);
    //     visual_tools.publishTrajectoryLine(r_trajectory, r_grav_model_group->getLinkModel("r_tcp"), joint_model_group, rviz_visual_tools::GREEN);
    //     visual_tools.trigger();
    //     if (!success)
    //     {
    //         ROS_ERROR_NAMED("bulb", "plan_some_poses failed");
    //     }
    //     if(DEBUG){
    //         visual_tools.publishAxisLabeled(waypoints.back(), "target_pose");
    //         visual_tools.prompt("Press 'next' to execute the plan_some_poses");
    //     }
    //     if (success)
    //         execute(trajectory);
    // }

    // void rotate_end_effector(bool clockwise = true, double angle =0.5*M_PI){
    //     current_state = getCurrentState();
    //     current_state->copyJointGroupPositions(joint_model_group, joint_group_positions);
    //     if(clockwise){
    //         joint_group_positions[6] -= angle;
    //         if(joint_group_positions[6] < MIN_JOINT7_ANGLE){
    //             joint_group_positions[6] = MIN_JOINT7_ANGLE;
    //         }
    //     }else{
    //         joint_group_positions[6] += angle;
    //         if(joint_group_positions[6] > MAX_JOINT7_ANGLE){
    //             joint_group_positions[6] = MAX_JOINT7_ANGLE;
    //         }
    //     }
    //     setJointValueTarget(joint_group_positions);
    //     success = (plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    //     visual_tools.publishTrajectoryLine(my_plan.trajectory_, grav_model_group->getLinkModel(tcp), joint_model_group, rviz_visual_tools::BLUE);
    //     visual_tools.trigger();
    //     if (!success)
    //     {
    //         ROS_ERROR_NAMED("bulb", "rotate_end_effector failed");
    //     }
    //     if(DEBUG){
    //         visual_tools.prompt("Press 'next' to execute the rotate_end_effector");
    //     }
    //     if (success)
    //         execute(my_plan);
    // }
private:
};
