// Dynamixel servo class header
//
// Copyright 2022-2025 University of Cincinnati
// All rights reserved. See LICENSE file at:
// https://github.com/MatthewVerbryke/boxbot_ros
// Additional copyright may be held by others, as reflected in the commit history.
//
// TODO: needs to be tested and debugged

#ifndef DYNAMIXEL_H
#define DYNAMIXEL_H

#include <cmath>
#include <string>

#include "hardware_interface/hardware_info.hpp"
#include "rclcpp/rclcpp.hpp"
//#include "sensor_msgs/msg/JointState.hpp"
//#include "std_msgs/msg/Float64.hpp"

class Dynamixel
{
private:

    // General parameters
    std::string name;
    std::string full_name;
    int id;
    int ticks;
    int neutral;
    double range;
    double rad_per_tick;
    bool check_inputs;
    
    // Limits
    double max_angle;
    double min_angle;
    double max_speed;
    double tolerance;
    
    // Flags
    bool invert;
    bool readable;
    bool dirty;
    bool enabled;
    bool active;
    
    // Variables
    std::string status;
    double position;
    double desired;
    double last_cmd;
    double speed;
    double velocity;
    int reads;
    int errors;
    double voltage;
    double temperature;
    int load;
    rclcpp::Time last;
    
    // Convert angle (in radians) into number of 'ticks'.
    int angleToTicks(double angle_in){
		
		int ticks_unadj = static_cast<int>(std::round(angle_in/rad_per_tick));
		if (invert == true){
			ticks_unadj = -1*ticks_unadj;
		}
		int ticks_in_angle = neutral + ticks_unadj;
		
	    // Keep value with in limits
	    if (ticks_in_angle >= ticks){
	        ticks_in_angle--;
	    }
	    else if (ticks_in_angle < 0){
	        ticks_in_angle = 0;
	    }
	    
	    return ticks_in_angle;
	}
    
	// Convert number of 'ticks' into angle (in radians).
	double ticksToAngle(int ticks_in){
		
	    double angle = static_cast<double>(ticks_in - neutral) * rad_per_tick;
	    
	    // Handle inverted control mode
	    if (invert == true){
	        angle = -1.0*angle;
	    }
	    
	    return angle;
	}
    
public:
    
	// Constructor
	Dynamixel(hardware_interface::ComponentInfo joint, rclcpp::Time now){
		
	    // Get main parameters
	    name = joint.name;
	    id = std::stoi(joint.parameters["id"]);
	    ticks = std::stoi(joint.parameters["ticks"]);
	    neutral = std::stoi(joint.parameters["neutral"]);
	    max_angle = std::stof(joint.parameters["max"]);
	    min_angle = std::stof(joint.parameters["min"]);
	    max_speed = std::stof(joint.parameters["max_speed"]);
		tolerance = 0.05f;
	    
	    // Set check inputs flag
	    check_inputs = true;
	    
	    // Determine angular range
	    if (ticks == 4096){
	        range = 360.0;
	    }
	    else{
	        range = 300.0;
	    }
	    
	    // Check what info node has recieved, if desired
	    if (check_inputs == true){
	        std::cout << name << " joint" << std::endl;
	        std::cout << "id: " << id << std::endl;
	        std::cout << "ticks: " << ticks << std::endl;
	        std::cout << "neutral: " << neutral << std::endl;
	        std::cout << "max angle: " << max_angle << std::endl;
	        std::cout << "min angle: " << min_angle << std::endl;
	        std::cout << "max speed: " << max_speed << std::endl;
	        std::cout << std::endl;
	    }
	    
	    // Determine radian to 'tick' conversion
	    double pi = 3.14159265359;
	    rad_per_tick = (pi*range/180.0) / static_cast<double>(ticks);
	    
	    // Intialize flags
	    invert = false;
	    readable = true;
	    dirty = false;
	    enabled = true;
	    active = true;
	    
	    // Initialize variables
	    status = "OK";
	    position = 0.0;
	    desired = 0.0;
	    last_cmd = 0.0;
	    speed = 0.0;
	    velocity = 0.0;
	    reads = 0;
	    errors = 0;
	    voltage = 0.0;
	    temperature = 0.0;
	    load = 0;
	    last = now;
	}
    
	// Determine new position to move to using interpolation.
	int interpolate(double frame){
	    
	    // Cap movement
	    if (std::abs(last_cmd - desired) < tolerance){
	        dirty = false;
	    }
	    
	    // Calculate new position while respecting velocity limits
	    double invert_frame = 1.0/frame;    
	    double cmd = desired - last_cmd;
	    double limit = max_speed / invert_frame;
	    if (cmd > limit){
	        cmd = limit;
	    }
	    else if (cmd < -limit){
	        cmd = -limit;
	    }
	    
	    // Get new goal angle/tick value
	    int ticks_out = angleToTicks(last_cmd + cmd);
	    last_cmd = ticksToAngle(ticks_out);
	    speed = cmd * invert_frame;
	    
	    return ticks_out;
	}
	
	// Update angle using current reading from servo.
	void setCurrentFeedback(int reading, rclcpp::Time now){
	    
	    // Handle invalid reading values
	    if (reading < -1){
	        return;
	    }
	    else if (reading >= ticks){
	        return;
	    }
	    
	    // Update positions
	    reads++;
	    double last_angle = position;
	    position = ticksToAngle(reading);
	    
	    // Update velocity estimate
	    rclcpp::Time t = now;
	    rclcpp::Duration delta_t = t - last;
	    velocity = (position - last_angle) / (delta_t.from_seconds());
	    last = t;
	    
	    // Loop last command if servo is inactive
	    if (active == false){
	        last_cmd = position;
	    }
	}
	
	// Set the goal position the dyanmixel controller is moving to
	int setControlOutput(double goal){
	    int tick_goal = angleToTicks(goal);
	    desired = goal;
	    
	    return tick_goal;
	}
    
    // Access functions
    std::string getName(){return name;};
    
    std::string getFullName(){return full_name;};
    
    int getID(){return id;};
    
    double getPosition(){return position;};
    
    double getVelocity(){return velocity;};
};

#endif
