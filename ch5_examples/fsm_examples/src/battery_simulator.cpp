// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

/**
 * Battery simulator node for the FSM examples
 * 
 * Publishes the battery state on /battery_state with a configurable drain.
 * The 'drain_time' parameter sets how many seconds it takes to drain from 100% to 0%.
 */
class BatterySimulator : public rclcpp::Node
{
public:
  BatterySimulator()
  : Node("battery_simulator"),
    battery_percentage_(100.0)
  {
    // Declare the drain time parameter (seconds)
    this->declare_parameter<double>("drain_time", 60.0);
    drain_time_ = this->get_parameter("drain_time").as_double();
    
    // Publishing rate (Hz)
    double publish_rate = 10.0;  // 10 Hz
    
    // Compute the percentage to drain per cycle
    // drain_rate = 100% / (drain_time * publish_rate)
    drain_rate_ = 100.0 / (drain_time_ * publish_rate);
    
    RCLCPP_INFO(
      this->get_logger(),
      "Battery simulator started - Drain time: %.1f seconds (%.4f%%/cycle)",
      drain_time_, drain_rate_
    );
    
    // Battery state publisher
    battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>(
      "/battery_state", 10
    );
    
    // Timer to publish periodically
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / publish_rate)),
      std::bind(&BatterySimulator::publish_battery_state, this)
    );
  }

private:
  void publish_battery_state()
  {
    // Drain the battery gradually
    battery_percentage_ -= drain_rate_;
    
    // Clamp to the range [0, 100]
    if (battery_percentage_ < 0.0) {
      battery_percentage_ = 0.0;
    }
    
    // Create the battery state message
    sensor_msgs::msg::BatteryState msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "battery";
    
    // Main data
    msg.percentage = battery_percentage_ / 100.0;  // Normalized [0.0, 1.0]
    msg.voltage = 12.0 * (battery_percentage_ / 100.0);  // Simulated voltage
    msg.current = -0.5;  // Negative current = draining
    msg.charge = battery_percentage_;  // In this simulator, charge = percentage
    msg.capacity = 100.0;  // Maximum capacity
    msg.design_capacity = 100.0;
    msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
    msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
    msg.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
    msg.present = true;
    
    // Publish
    battery_pub_->publish(msg);
    
    // Log every 10% change
    static int last_log_percentage = 100;
    int current_percentage_int = static_cast<int>(battery_percentage_);
    if (current_percentage_int % 10 == 0 && current_percentage_int != last_log_percentage) {
      RCLCPP_INFO(
        this->get_logger(),
        "Battery: %.1f%% (%.2fV)",
        battery_percentage_, msg.voltage
      );
      last_log_percentage = current_percentage_int;
    }
    
    // Warning when it reaches critical levels
    if (battery_percentage_ <= 20.0 && battery_percentage_ > 19.5) {
      RCLCPP_WARN_ONCE(this->get_logger(), "Battery LOW: %.1f%%", battery_percentage_);
    }
    if (battery_percentage_ <= 10.0 && battery_percentage_ > 9.5) {
      RCLCPP_ERROR_ONCE(this->get_logger(), "Battery CRITICAL: %.1f%%", battery_percentage_);
    }
    if (battery_percentage_ <= 0.01) {
      RCLCPP_FATAL_ONCE(this->get_logger(), "Battery DEPLETED - Robot stopped");
    }
  }

  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  
  double battery_percentage_;  // Current battery percentage [0, 100]
  double drain_time_;          // Total drain time in seconds
  double drain_rate_;          // Percentage to drain per cycle
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BatterySimulator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
