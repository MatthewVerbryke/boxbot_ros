//

#ifndef ARBOTIX_HARDWARE_INTERFACE
#define ARBOTIX_HARDWARE_INTERFACE

#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

#include "boxbot_driver/control_table.hpp"
#include "boxbot_driver/dynamixel.hpp"
#include "boxbot_driver/interface.hpp"

namespace boxbot_driver
{
class ArbotiXSystem : public hardware_interface::SystemInterface
{

public:
	hardware_interface::CallbackReturn on_init(
		const hardware_interface::HardwareInfo& info) override;
	
	hardware_interface::CallbackReturn on_configure(
		const rclcpp_lifecycle::State& previous_state) override;
	
	//hardware_interface::CallbackReturn on_cleanup(
		//const rclcpp_lifecycle::State& previous_state);
	
	//hardware_interface::CallbackReturn on_activate(
		//const rclcpp_lifecycle::State& previous_state);
	
	//hardware_interface::CallbackReturn on_deactivate(
		//const rclcpp_lifecycle::State& previous_state);
	
	//hardware_interface::CallbackReturn on_shutdown(
		//const rclcpp_lifecycle::State& previous_state);
	
	//hardware_interface::CallbackReturn on_error(
		//const rclcpp_lifecycle::State& previous_state);
	
	//std::vector<StateInterface> export_state_interface() override;
	
	//std::vector<CommandInterface> export_command_interface() override;
	
	hardware_interface::return_type read(
		const rclcpp::Time& time, const rclcpp::Duration& period) override;
	
	hardware_interface::return_type write(
		const rclcpp::Time& time, const rclcpp::Duration& period) override;

	// Access functions
	//std::string getSide(){return side;};
	
	//// Callback functions
	//void jointCommandCB(const sensor_msgs::msg::JointState& msg)

private:
	
	// Serial port parameters
	std::string port_name;
	int baud_rate;
	int timeout;
	//SerialInterface Interface;
	
	// Other parameters
	double write_rate;
	double read_rate;
	double w_delta;
	double r_delta;
	bool check_inputs;
	std::vector<std::string> joints;
	
	// Topics
	std::string state_topic;
	std::string joint_command_topic;
	
	// Variables
	std::string robot;
	std::string subsystem;
	bool first_cmd;
	bool first_read;
	long iter;
	std::vector<Dynamixel> servo_vector;
	long unsigned int num_servos;
	std::vector<int> read_list;
	rclcpp::Time w_next;
	rclcpp::Time r_next;
	
	// Private functions
	int angleToTicks(float angle_in);
	float ticksToAngle(int ticks_in);
};

}

#endif
