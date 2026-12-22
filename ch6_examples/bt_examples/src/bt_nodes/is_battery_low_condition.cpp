#include "bt_examples/bt_nodes/is_battery_low_condition.hpp"

IsBatteryLowCondition::IsBatteryLowCondition(
    const std::string& name,
    const BT::NodeConfiguration& config)
  : BT::ConditionNode(name, config) {
  if (!config.blackboard->get("node", node_)) {
    throw BT::RuntimeError("Missing required node in blackboard");
  }
  battery_sub_ = node_->create_subscription<sensor_msgs::msg::BatteryState>(
    "battery_state", 10,
    [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
      last_battery_ = msg;
    });
}

BT::PortsList IsBatteryLowCondition::providedPorts() {
  return { 
    BT::InputPort<double>("threshold", 0.10, "Battery percentage threshold (0.0-1.0)")
  };
}

BT::NodeStatus IsBatteryLowCondition::tick() {
  double threshold;
  getInput("threshold", threshold);
  
  if (!last_battery_) {
    // If there is no battery data, we assume it's fine
    return BT::NodeStatus::FAILURE;
  }
  
  // BatteryState.percentage ranges from 0.0 to 1.0 (0% to 100%)
  bool is_low = last_battery_->percentage < threshold;
  
  if (is_low) {
    RCLCPP_WARN(node_->get_logger(), 
                "Battery low: %.1f%% (threshold: %.1f%%)", 
                last_battery_->percentage * 100.0,
                threshold * 100.0);
    return BT::NodeStatus::SUCCESS;
  }
  
  return BT::NodeStatus::FAILURE;
}
