// bt_nodes/return_to_charger_action.hpp
#ifndef BT_EXAMPLES__BT_NODES__RETURN_TO_CHARGER_ACTION_HPP_
#define BT_EXAMPLES__BT_NODES__RETURN_TO_CHARGER_ACTION_HPP_

#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "navigation_client/navigation_client.hpp"

// Navigates to the charger using the navigation capability (NavigationClient).
// On arrival, it publishes /robot_in_charger, which the battery simulator uses to recharge.
class ReturnToChargerAction : public BT::StatefulActionNode {
public:
  ReturnToChargerAction(const std::string& name,
                        const BT::NodeConfiguration& config);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<NavigationClient> nav_client_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr robot_in_charger_pub_;

  double charger_x_ = 0.0;
  double charger_y_ = 0.0;
  bool goal_sent_ = false;
};

#endif  // BT_EXAMPLES__BT_NODES__RETURN_TO_CHARGER_ACTION_HPP_
