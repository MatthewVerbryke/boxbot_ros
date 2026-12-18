// Gazebo simulated-servo class.
//
// Copyright 2022-2026 University of Cincinnati
// All rights reserved. See LICENSE file at:
// https://github.com/MatthewVerbryke/rse_dam
// Additional copyright may be held by others, as reflected in the
// commit history.

#include <string>
#include <math.h>

#include "boxbot_driver/sim_servo.hpp"

SimServo::SimServo(
    std::string name_in,
    std::string side_in,
    rclcpp::Node * node_ptr,
    std::string robot_in)
  : id(-1),
    position(0.0),
    desired(0.0),
    velocity(0.0),
    opening(0.0)
{
    // Setup names
    side = side_in;
    robot = robot_in;
    name = name_in;
    full_name = side + "_" + name;
    //std::string param_name = "joints/" + name_in;
    
    // Set gripper flag
    if (name.find("gripper") != std::string::npos){
        is_gripper = true;
    }
    else {
        is_gripper = false;
    }
    
    // Build topic names
    command_topic = robot + "/" + side + "_" + name + "_controller/command";
    mimic_topic = robot + "/" + side + "_" + name + "_mimic_controller/command";
    
    // Setup publishers and subscribers
    ControlPub = node_ptr->create_publisher<std_msgs::msg::Float64>(command_topic, rclcpp::QoS(1));
    if (is_gripper){
		MimicPub = node_ptr->create_publisher<std_msgs::msg::Float64>(mimic_topic, rclcpp::QoS(1));
	}
}

void SimServo::setCommandOutput(){
    
    // Calculate desired gripper opening, if needed
    double desired_act;
    if (is_gripper){
        desired_act = -0.00566303*pow(desired, 2) - 0.00281567*desired + 0.0327;
    }
    else {
        desired_act = desired;
    }
    
    // Build command message
    std_msgs::msg::Float64 commandMsg;
    commandMsg.data = desired_act;
    
    // Publish commands
    this->ControlPub->publish(commandMsg);
    if (is_gripper){
        this->MimicPub->publish(commandMsg);
    }
}

void SimServo::setPosition(double pose_in){
    
    // Convert opening to notional angle for simulation
    if (is_gripper){
        position = -0.24860101 + sqrt((pose_in - 0.03304999) / -0.00566303);
    }
    else {
        position = pose_in;
    }
}
