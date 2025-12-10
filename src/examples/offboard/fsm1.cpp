/****************************************************************************
 *
 * Copyright 2020 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software without
 * specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @brief Offboard control example
 * @file offboard_control.cpp
 * @addtogroup examples
 * @author Mickey Cowden <info@cowden.tech>
 * @author Nuno Marques <nuno.marques@dronesolutions.io>
 */

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/template_match.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdint.h>
#include <algorithm>
#include <chrono>
#include <vector>
#include <iostream>

#define IMAGE_SIZE_X 1280
#define IMAGE_SIZE_Y 960

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace px4_msgs::msg;

enum class DroneState {
		IDLE,
		ARMING,
		TAKEOFF,
		SEARCH,
		CENTRALIZING,
		HUNT,
		WAIT,
		//CHECK_END,
		BACK_TO_ORIGIN,
		LAND,
		DISARM
};

class OffboardControl : public rclcpp::Node{
public:
	OffboardControl() : Node("offboard_control")
	{

		offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
		trajectory_setpoint_publisher_ = this->create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
		vehicle_command_publisher_ = this->create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
		battery_status_publisher_ = this->create_publisher<px4_msgs::msg::BatteryStatus>("/fmu/in/battery_status", 10);

		vehicle_local_position_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
		"/fmu/out/vehicle_local_position_v1",
		rclcpp::SensorDataQoS(),
		std::bind(&OffboardControl::vehicle_local_position_callback, this, std::placeholders::_1));

		sensor_combined_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
		"/fmu/out/sensor_combined",
		rclcpp::SensorDataQoS(),
		std::bind(&OffboardControl::sensor_combined_callback, this, std::placeholders::_1));

		vehicle_odometry_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
		"/fmu/out/vehicle_odometry",
		rclcpp::SensorDataQoS(),
		std::bind(&OffboardControl::vehicle_odometry_callback, this, std::placeholders::_1));

		template_match_sub_ = this->create_subscription<px4_msgs::msg::TemplateMatch>(
		"/template_match", 10,
		std::bind(&OffboardControl::template_match_callback, this, std::placeholders::_1));

		Ground.position = {0.0, 0.0, 0.0};
		Ground.yaw = 0.0;

		Origin.position = {0.0, 0.0, -5.0};
		Origin.yaw = 0.0;

		TrajectorySetpoint wp1;
		wp1.position = {10.0, 0.0, -5.0};
		wp1.yaw = 0.0;

		TrajectorySetpoint wp2;
		wp2.position = {10.0, 10.0, -5.0};
		wp2.yaw = 0.0;

		TrajectorySetpoint wp3;
		wp3.position = {0.0, 10.0, -5.0};
		wp3.yaw = 0.0;

		waypoints_.push_back(wp1);
		waypoints_.push_back(wp2);
		waypoints_.push_back(wp3);

		battery_timer_ = this->create_wall_timer(1s, std::bind(&OffboardControl::simulate_battery, this));

		offboard_setpoint_counter_ = 0;
		timer_ = this->create_wall_timer(100ms, std::bind(&OffboardControl::fsm_loop, this));
	}

	void arm();
	void disarm();

private:
	rclcpp::TimerBase::SharedPtr timer_;

	rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
	rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
	rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_publisher_;

	rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_sub_;

	rclcpp::Publisher<px4_msgs::msg::BatteryStatus>::SharedPtr battery_status_publisher_;
	rclcpp::TimerBase::SharedPtr battery_timer_;
	float simulated_voltage_ = 16.8; // Full 4S battery (4.2V * 4 cells)

	rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr sensor_combined_sub_;
	std::vector<float> accel_ = {0.0f, 0.0f, 0.0f};
	float acc_magnitude = 0.0;

	rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr vehicle_odometry_sub_;
	float yaw_sensor  = 0.0f;
	int side = 0;

	DroneState current_state_ = DroneState::IDLE;
	std::vector<TrajectorySetpoint> waypoints_;
	size_t current_waypoint_index_ = 0;

	std::vector<float> pos = {0.0f, 0.0f, 0.0f};

	std::atomic<uint64_t> timestamp_;   //!< common synced timestamped

	uint64_t offboard_setpoint_counter_;   //!< counter for the number of setpoints sent

	TrajectorySetpoint Ground;
	
	TrajectorySetpoint Origin;

	float yaw_ = 0.0f;          // yaw atual (rad)
	float yaw_speed_ = 1.0f;   // velocidade de rotação (rad/s)
	bool enable_rotation_ = false; // liga/desliga rotação (ex: quando objeto for detectado)

	std::vector<int> max_matches_loc = {0, 0};
	float max_matches_value = 0.0;
	float max_matches_scale = 0.0;
	float max_matches_yaw = 0.0;
	bool found = false;
	int side_match = 0;

	std::vector<int> match_loc = {0, 0};
	float match_value;
	float match_scale;
	bool is_match = false;
	bool altitude_reached = false;

	rclcpp::Subscription<px4_msgs::msg::TemplateMatch>::SharedPtr template_match_sub_;

	void publish_offboard_control_mode();
	void publish_trajectory_setpoint();
	void publish_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);

	void publish_setpoint(const TrajectorySetpoint &sp);
	void fsm_loop();

	void simulate_battery();
	void sensor_combined_callback(const px4_msgs::msg::SensorCombined::SharedPtr msg);
	void vehicle_local_position_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
	void template_match_callback(const px4_msgs::msg::TemplateMatch::SharedPtr msg);
	void vehicle_odometry_callback (const px4_msgs::msg::VehicleOdometry::SharedPtr msg);

	bool has_reached_waypoint(const TrajectorySetpoint &wp);
	
	float battery_remaining_ = 1.0f;
};
/**
 * @brief Send a command to Arm the vehicle
 */
void OffboardControl::arm()
{
	publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);

	RCLCPP_INFO(this->get_logger(), "Arm command send");
}

/**
 * @brief Send a command to Disarm the vehicle
 */
void OffboardControl::disarm()
{
	publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0);

	RCLCPP_INFO(this->get_logger(), "Disarm command send");
}

/**
 * @brief Publish the offboard control mode.
 *        For this example, only position and altitude controls are active.
 */
void OffboardControl::publish_offboard_control_mode()
{
	OffboardControlMode msg{};
	msg.position = true;
	msg.velocity = true;
	msg.acceleration = false;
	msg.attitude = false;
	msg.body_rate = false;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	offboard_control_mode_publisher_->publish(msg);
}
/**
 * @brief Publish vehicle commands
 * @param command   Command code (matches VehicleCommand and MAVLink MAV_CMD codes)
 * @param param1    Command parameter 1
 * @param param2    Command parameter 2
 */
void OffboardControl::publish_vehicle_command(uint16_t command, float param1, float param2)
{
	VehicleCommand msg{};
	msg.param1 = param1;
	msg.param2 = param2;
	msg.command = command;
	msg.target_system = 1;
	msg.target_component = 1;
	msg.source_system = 1;
	msg.source_component = 1;
	msg.from_external = true;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	vehicle_command_publisher_->publish(msg);
}

void OffboardControl::publish_setpoint(const TrajectorySetpoint &sp){
    TrajectorySetpoint msg = sp;

    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

    if (enable_rotation_) {
        msg.yawspeed = yaw_speed_;   // Isso faz o drone girar continuamente
        msg.yaw = NAN;
    } else {
        msg.yawspeed = 0.0f;
    }

    trajectory_setpoint_publisher_->publish(msg);
}

void OffboardControl::fsm_loop(){
	publish_offboard_control_mode();
	TrajectorySetpoint current_sp{};
	bool send_sp = false;

	//Condição de bateria
	if (battery_remaining_ < 0.10f) {
        RCLCPP_ERROR(this->get_logger(),
            "Battery critical (%.0f%%). Landing immediately!",
            battery_remaining_ * 100.0f);
        	current_state_ = DroneState::LAND;
    }

    // nível baixo: voltar à origem se não estiver pousando já
    if (battery_remaining_ < 0.30f &&
        current_state_ != DroneState::BACK_TO_ORIGIN &&
        current_state_ != DroneState::LAND &&
        current_state_ != DroneState::DISARM &&
		current_state_ != DroneState::WAIT) {

        RCLCPP_WARN(this->get_logger(),
            "Battery low (%.0f%%). Returning to origin!",
            battery_remaining_ * 100.0f);

        current_state_ = DroneState::BACK_TO_ORIGIN;
    }

	switch (current_state_) {
		case DroneState::IDLE:
			enable_rotation_ = false;
			if (offboard_setpoint_counter_++ > 10) {
				publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6); // Enter Offboard
				arm();
				current_state_ = DroneState::ARMING;
				offboard_setpoint_counter_ = 0;
			}
			break;
		case DroneState::ARMING:
			enable_rotation_ = false;
			if (offboard_setpoint_counter_++ > 20) {
				current_state_ = DroneState::TAKEOFF;
				offboard_setpoint_counter_ = 0;
			}
			break;
		case DroneState::TAKEOFF:
			current_sp = Origin;
			send_sp = true;
			enable_rotation_ = false;
			if (has_reached_waypoint(current_sp)) { 
				current_state_ = DroneState::SEARCH;
				current_waypoint_index_ = 0;
				offboard_setpoint_counter_ = 0;
				found = 0;
				RCLCPP_INFO(this->get_logger(), "Reached takeoff waypoint. Starting search.");
			}
			break;
		case DroneState::SEARCH:
			current_sp = Origin;
			send_sp = true;
			enable_rotation_ = true;
			yaw_speed_ = 1.0f;
			if(is_match && match_value > max_matches_value){
				max_matches_loc = match_loc;
				max_matches_value = match_value;
				max_matches_scale = match_scale;
				max_matches_yaw = yaw_sensor;
				found = 1;
				side_match = side;
			}

			if(offboard_setpoint_counter_++ > 50 && yaw_sensor < 0.1) { 
				enable_rotation_ = true;
				offboard_setpoint_counter_ = 0;
				if(found != 1){
					current_state_ = DroneState::LAND;
					RCLCPP_INFO(this->get_logger(), "Failed to find baloon");
				}
				else{
					current_state_ = DroneState::CENTRALIZING;
					RCLCPP_INFO(this->get_logger(), "Found ballon. Initializing centralization");
					RCLCPP_INFO(this->get_logger(), "Balloon detected at image coordinates (x=%d, y=%d), scale=%.2f, value=%.2f, yaw=%.2f",
					max_matches_loc[0],
					max_matches_loc[1],
					max_matches_scale,
					max_matches_value,
					max_matches_yaw);
				}
			}
			break;
		case DroneState::CENTRALIZING:
			current_sp = Origin;
			send_sp = true;
			enable_rotation_ = true;
			yaw_speed_ = side_match * 1.0f;
			if(abs(yaw_sensor - max_matches_yaw) <= 0.01){
				current_state_ = DroneState::HUNT;
				enable_rotation_ = false;
				offboard_setpoint_counter_ = 0;
				RCLCPP_INFO(this->get_logger(), "Reached waypoint %zu. Start Hunting.", current_waypoint_index_);
				send_sp = false;
				enable_rotation_ = false;
			}
			break;
		case DroneState::HUNT:
			send_sp = true;
    		enable_rotation_ = false;
			if (is_match){
				if(!altitude_reached){
				 // Move in Z to match balloon height
				float k_z = 0.02;
        		float target_z = pos[2] - (match_loc[1]* k_z);  
        		// k_z: scale factor from image pixels to meters
				current_sp.position[0] = pos[0];
				current_sp.position[1] = pos[1];
        		current_sp.position[2] = target_z;
				current_sp.yaw = yaw_sensor;

        		RCLCPP_INFO(this->get_logger(),
            	"[HUNT] Adjusting altitude. Target Z=%.2f, Current Z=%.2f",
            	current_sp.position[2], pos[2]);
				}

				if(has_reached_waypoint(current_sp)){
					altitude_reached = true;
					if (match_scale < 0.9f)
					{
						// Move forward (in drone yaw direction)
						current_sp.position[0] = pos[0] + 1.0;  
						current_sp.position[1] = pos[1] + 1.0;
						current_sp.position[2] = pos[2];
						current_sp.yaw = yaw_sensor;

						RCLCPP_INFO(this->get_logger(),
							"[HUNT:SCALE] Approaching balloon... scale=%.2f", match_scale);
					}
					else
					{
						current_state_ = DroneState::WAIT;
						offboard_setpoint_counter_ = 0;
						RCLCPP_INFO(this->get_logger(),
							"[HUNT:SCALE] Balloon close (scale=%.2f). Switching to WAIT.", match_scale);
					}
				}
			} else {
				current_state_ = DroneState::SEARCH;
				RCLCPP_WARN(this->get_logger(), "[HUNT:SCALE] Lost balloon. Returning to SEARCH.");
			}	
			break;
			
			// if (has_reached_waypoint(current_sp)) {
			// 	current_state_ = DroneState::WAIT;
			// 	offboard_setpoint_counter_ = 0;
			// 	RCLCPP_INFO(this->get_logger(), "Reached waypoint %zu. Started Waiting.", current_waypoint_index_);
			// }
		case DroneState::WAIT:
			if (offboard_setpoint_counter_++ > 100) {
				current_state_ = DroneState::BACK_TO_ORIGIN;
				offboard_setpoint_counter_ = 0;
				send_sp = false;
				current_waypoint_index_++;
			}
			break;
			
		//case DroneState::CHECK_END:
		//	if (current_waypoint_index_ < waypoints_.size()) {
		//		current_state_ = DroneState::NAVIGATE;
		//		offboard_setpoint_counter_ = 0;
		//		RCLCPP_INFO(this->get_logger(), "Finished Waiting. Moving to next waypoint");				
		//	}else{
		//		current_state_ = DroneState::BACK_TO_ORIGIN;
		//		offboard_setpoint_counter_ = 0;
		//		RCLCPP_INFO(this->get_logger(), "Finished Waiting. End of Route, going back to Origin");
		//	}
		//	break;
		case DroneState::BACK_TO_ORIGIN:
			current_sp = Origin;
			send_sp = true;
			if (has_reached_waypoint(current_sp)) {
				current_state_ = DroneState::LAND;
				offboard_setpoint_counter_ = 0;
				send_sp = false;
				RCLCPP_INFO(this->get_logger(), "Reached Origin. Starting Landing");				
			}
			break;
		case DroneState::LAND:
			publish_vehicle_command(VehicleCommand::VEHICLE_CMD_NAV_LAND);
			if (offboard_setpoint_counter_++ > 100) {
				current_state_ = DroneState::DISARM;
				RCLCPP_INFO(this->get_logger(), "Landing complete, disarming.");
			}
			break;
		case DroneState::DISARM:
			disarm();
			current_state_ = DroneState::IDLE;
			break;
	}
	if (send_sp) {
		publish_setpoint(current_sp);
	}
}

void OffboardControl::simulate_battery(){
    px4_msgs::msg::BatteryStatus battery_msg{};

    battery_msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    battery_msg.voltage_v = simulated_voltage_;
    battery_msg.current_a = 10.0f;
    battery_msg.discharged_mah = 1200.0f;
    battery_msg.remaining = simulated_voltage_ / 16.8f;

    // Define warnings manually (PX4 doesn't export them in ROS 2)
    constexpr uint8_t BATTERY_WARNING_NONE = 0;
    constexpr uint8_t BATTERY_WARNING_LOW = 1;
    constexpr uint8_t BATTERY_WARNING_CRITICAL = 2;

    if (battery_msg.remaining < 0.2f) {
        battery_msg.warning = BATTERY_WARNING_CRITICAL;
    } else if (battery_msg.remaining < 0.3f) {
        battery_msg.warning = BATTERY_WARNING_LOW;
    } else {
        battery_msg.warning = BATTERY_WARNING_NONE;
    }

    battery_msg.connected = true;
    battery_msg.id = 0;
    battery_msg.source = battery_msg.SOURCE_POWER_MODULE;

    battery_status_publisher_->publish(battery_msg);

	float base_drain = 0.002f; // consumo parado (eletrônicos)
	float accel_factor = 0.0015f;      // Fator de consumo por m/s²
	float total_drain = base_drain + accel_factor * acc_magnitude;
	simulated_voltage_ -= total_drain;

	/*RCLCPP_INFO(this->get_logger(),
		"Battery: %.2f V | Remaining: %.0f %% | Acceleration: %.2f m2/s | Drain: %.4f V/s",
		simulated_voltage_,
		battery_msg.remaining * 100.0f,
		acc_magnitude,
		total_drain
	);*/
	battery_remaining_ = battery_msg.remaining;
}


void OffboardControl::sensor_combined_callback(const px4_msgs::msg::SensorCombined::SharedPtr msg){
    accel_[0] = msg->accelerometer_m_s2[0];
    accel_[1] = msg->accelerometer_m_s2[1];
    accel_[2] = msg->accelerometer_m_s2[2];

	acc_magnitude = std::sqrt(accel_[0]*accel_[0] + accel_[1]*accel_[1] + accel_[2]*accel_[2]);
}

void OffboardControl::vehicle_odometry_callback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg){
	side = abs(abs(msg->q[3])-yaw_sensor) > 0 ? 1 : -1;
	yaw_sensor = abs(msg->q[3]);
}

void OffboardControl::vehicle_local_position_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
    pos[0] = msg->x;
    pos[1] = msg->y;
    pos[2] = msg->z;
}

void OffboardControl::template_match_callback(const px4_msgs::msg::TemplateMatch::SharedPtr msg){
	is_match = msg->match;
	match_loc = {msg->x, msg->y};
	match_value = msg->value;
	match_scale = msg->scale;
}


bool OffboardControl::has_reached_waypoint(const TrajectorySetpoint &wp) {
    const float position_tolerance = 0.15f; // Tolerância de 1 metro
    float distance = std::sqrt(
        std::pow(pos[0] - wp.position[0], 2) + 
        std::pow(pos[1] - wp.position[1], 2) + 
        std::pow(pos[2] - wp.position[2], 2)
    );
    return distance < position_tolerance;
}


int main(int argc, char *argv[])
{
	std::cout << "Starting offboard control node..." << std::endl;
	setvbuf(stdout, NULL, _IONBF, BUFSIZ);
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<OffboardControl>());

	rclcpp::shutdown();
	return 0;
}