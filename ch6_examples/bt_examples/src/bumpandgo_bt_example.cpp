#include <rclcpp/rclcpp.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <behaviortree_cpp/decorators/retry_node.h>
#include <behaviortree_cpp/decorators/timeout_node.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "bt_examples/bt_nodes/bt_node_registration.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("bumpandgo_bt");
  
  // Factory for registering custom nodes
  BT::BehaviorTreeFactory factory;
  
  // Register custom nodes
  register_bt_nodes(factory);
  
  // Read ROS parameters
  node->declare_parameter("charger_x", 0.0);
  node->declare_parameter("charger_y", 0.0);
  
  double charger_x = node->get_parameter("charger_x").as_double();
  double charger_y = node->get_parameter("charger_y").as_double();
  
  // Create the blackboard and set resources BEFORE creating the tree
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);
  blackboard->set("charger_x", charger_x);
  blackboard->set("charger_y", charger_y);
  
  // Get the path to the XML file
  std::string package_share_dir = ament_index_cpp::get_package_share_directory("bt_examples");
  std::string tree_path = package_share_dir + "/config/bumpandgo_tree.xml";
  
  // Load the tree from XML using the blackboard containing the resources
  auto tree = factory.createTreeFromFile(tree_path, blackboard);
  
  // Logger for debugging
  BT::StdCoutLogger logger(tree);
  
  RCLCPP_INFO(node->get_logger(), "Bump-and-go behavior tree started");
  RCLCPP_INFO(node->get_logger(), "Charger position: (%.2f, %.2f)", 
              charger_x, charger_y);
  
  // Node executor (action and service futures complete when it spins)
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  // Main loop: tree tick at 10 Hz
  rclcpp::Rate rate(10);
  BT::NodeStatus status = BT::NodeStatus::IDLE;
  
  while (rclcpp::ok() && status != BT::NodeStatus::FAILURE) {
    RCLCPP_DEBUG(node->get_logger(), "Ticking the behavior tree...");
    
    // Process ALL pending ROS callbacks. spin_some() runs only one event per action
    // client in each call: with Nav2's feedback, the response, result, or cancellation
    // of a goal would arrive late
    executor.spin_all(std::chrono::milliseconds(10));
    
    // Evaluate the tree
    status = tree.tickOnce();
    rate.sleep();
    
  }
  
  if (status == BT::NodeStatus::SUCCESS) {
    RCLCPP_INFO(node->get_logger(), "Mission completed successfully");
  } else {
    RCLCPP_ERROR(node->get_logger(), "Mission failed");
  }
  
  rclcpp::shutdown();
  return 0;
}
