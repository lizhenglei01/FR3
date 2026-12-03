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

class Moveit_plan : public moveit::planning_interface::MoveGroupInterface{
public:
    #define MAX_JOINT7_ANGLE 2.9
    #define MIN_JOINT7_ANGLE -2.9
    std::string PLANNING_GROUP;
    moveit_visual_tools::MoveItVisualTools visual_tools;
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
    const moveit::core::JointModelGroup* joint_model_group;
    const moveit::core::JointModelGroup* grav_model_group;
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    moveit_msgs::RobotTrajectory trajectory;
    bool DEBUG = false;
    bool success;
    moveit::core::RobotStatePtr current_state;
    std::vector<double> joint_group_positions;
    std::string tcp, prefix;

    Moveit_plan(bool debug = false, std::string robot_name = "r_rizon") : 
        MoveGroupInterface(robot_name + "_arm"), 
        visual_tools("base_link"),
        DEBUG(debug),
        PLANNING_GROUP(robot_name + "_arm")
    {
        printf("start0");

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
        grav_model_group = getCurrentState()->getJointModelGroup(robot_name + "_grav");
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


        /*
        //添加桌面障碍物
        moveit_msgs::CollisionObject collision_object;
        collision_object.header.frame_id = getPlanningFrame();
        collision_object.id = "box1";

        // 定义长宽高
        shape_msgs::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);
        primitive.dimensions[primitive.BOX_X] = 1;
        primitive.dimensions[primitive.BOX_Y] = 0.2;
        primitive.dimensions[primitive.BOX_Z] = 1;

        // 定义位置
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

        ROS_INFO_NAMED("tutorial", "Add an object into the world");
        planning_scene_interface.addCollisionObjects(collision_objects);
        visual_tools.trigger();
        */

        // 设置末端执行器
        prefix = robot_name.substr(0, 2);
        tcp = prefix + "tcp";
        setEndEffectorLink(tcp);
    }


    void plan_home(){
        setNamedTarget(prefix + "home");
        success = (plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
        
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, grav_model_group->getLinkModel(tcp), joint_model_group, rviz_visual_tools::BLUE);

        visual_tools.trigger();
        if (!success)
        {
            ROS_ERROR_NAMED("bulb", "plan_home failed");
        }
        if(DEBUG){
            visual_tools.prompt("Press 'next' to execute the plan_home");
        }
        if (success)
            execute(my_plan);
    }

    void plan_pan_home(){
        setNamedTarget(prefix + "pan_home");
        success = (plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
        
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, grav_model_group->getLinkModel(tcp), joint_model_group, rviz_visual_tools::BLUE);

        visual_tools.trigger();
        if (!success)
        {
            ROS_ERROR_NAMED("bulb", "plan_home failed");
        }
        if(DEBUG){
            visual_tools.prompt("Press 'next' to execute the plan_home");
        }
        if (success)
            execute(my_plan);
    }

    void plan_to_pose(const geometry_msgs::Pose& pose){
        setPoseTarget(pose);
        // setOrientationTarget(0,0,0,0);
        success = (plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, grav_model_group->getLinkModel(tcp), joint_model_group, rviz_visual_tools::BLUE);
        visual_tools.trigger();
        if (!success)
        {
            ROS_ERROR_NAMED("bulb", "plan_to_pose failed");
        }
        if(DEBUG){
            visual_tools.publishAxisLabeled(pose, "target_pose");
            visual_tools.prompt("Press 'next' to execute the plan_to_pose");
        }
        if (success)
            execute(my_plan);
    }

    void plan_some_poses(const std::vector<geometry_msgs::Pose>& waypoints){
        bool success;

        double fraction = computeCartesianPath(waypoints, 0.01, 0.0, trajectory);
        printf("%f",fraction);
        success = (fraction >= 0.9);

        visual_tools.publishTrajectoryLine(trajectory, grav_model_group->getLinkModel(tcp), joint_model_group, rviz_visual_tools::BLUE);
        visual_tools.trigger();
        if (!success)
        {
            ROS_ERROR_NAMED("bulb", "plan_some_poses failed");
        }
        if(DEBUG){
            visual_tools.publishAxisLabeled(waypoints.back(), "target_pose");
            visual_tools.prompt("Press 'next' to execute the plan_some_poses");
        }
        if (success)
            execute(trajectory);
    }

    void rotate_end_effector(bool clockwise = true, double angle =0.5*M_PI){
        current_state = getCurrentState();
        current_state->copyJointGroupPositions(joint_model_group, joint_group_positions);
        if(clockwise){
            joint_group_positions[6] -= angle;
            if(joint_group_positions[6] < MIN_JOINT7_ANGLE){
                joint_group_positions[6] = MIN_JOINT7_ANGLE;
            }
        }else{
            joint_group_positions[6] += angle;
            if(joint_group_positions[6] > MAX_JOINT7_ANGLE){
                joint_group_positions[6] = MAX_JOINT7_ANGLE;
            }
        }
        setJointValueTarget(joint_group_positions);
        success = (plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
        visual_tools.publishTrajectoryLine(my_plan.trajectory_, grav_model_group->getLinkModel(tcp), joint_model_group, rviz_visual_tools::BLUE);
        visual_tools.trigger();
        if (!success)
        {
            ROS_ERROR_NAMED("bulb", "rotate_end_effector failed");
        }
        if(DEBUG){
            visual_tools.prompt("Press 'next' to execute the rotate_end_effector");
        }
        if (success)
            execute(my_plan);
    }
private:
};
