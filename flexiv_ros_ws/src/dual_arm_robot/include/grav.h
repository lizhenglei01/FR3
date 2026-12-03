#include <ros/ros.h>
#include <flexiv_msgs/GravCommand.h>

class Grav{
public:
    Grav(ros::NodeHandle& node_handle, std::string arm = "right"){
        if (arm == "right"){
            finger_width_pub = node_handle.advertise<flexiv_msgs::GravCommand>
            ("right_arm/grav_command_topic", 1000);
        }
        else if (arm == "left"){
            finger_width_pub = node_handle.advertise<flexiv_msgs::GravCommand>
            ("left_arm/grav_command_topic", 1000);
        }
    };
    void ForceControl(double force){
        cmd.control_mode = 1;
        cmd.commands = {force, 0, 0};
        finger_width_pub.publish(cmd);
    };
    void openGripper(double force = 5){
        cmd.control_mode = 1;
        cmd.commands = {-force, 0, 0};
        finger_width_pub.publish(cmd);
    };
    void closeGripper(double force = 5){
        cmd.control_mode = 1;
        cmd.commands = {force, 0, 0};
        finger_width_pub.publish(cmd);
    };
    void moveGripper(double width, double velocity = 0.5, double forceLimit = 5){
        cmd.control_mode = 0;
        cmd.commands = {width, velocity, forceLimit};
        finger_width_pub.publish(cmd);
    };
    ~Grav(){};
private:
    flexiv_msgs::GravCommand cmd;
    ros::Publisher finger_width_pub;
};
