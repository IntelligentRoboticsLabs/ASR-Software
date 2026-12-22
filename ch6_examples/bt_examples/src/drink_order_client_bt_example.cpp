// Copyright 2025 Intelligent Robotics Lab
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

#include <rclcpp/rclcpp.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "hri_client/hri_client.hpp"
#include "bt_examples/bt_nodes/bt_node_registration.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("drink_order_client_bt");
  
  // Create the HRI client using the composition pattern
  // Use of node.get(): we get the raw pointer from the shared_ptr
  // - Necessary because HRIClient takes an rclcpp::Node* (raw pointer)
  // - Safe because the node (node) lives for the whole execution
  auto hri_client = std::make_shared<HRIClient>(node.get());
  
  // Wait for the services to be available
  RCLCPP_INFO(node->get_logger(), "Waiting for HRI services...");
  if (!hri_client->wait_until_ready(std::chrono::seconds(10))) {
    RCLCPP_ERROR(node->get_logger(), "HRI services not available. Exiting.");
    rclcpp::shutdown();
    return 1;
  }
  RCLCPP_INFO(node->get_logger(), "HRI services ready!");
  
  // Factory for registering custom nodes
  BT::BehaviorTreeFactory factory;
  
  // Register all the nodes
  register_bt_nodes(factory);
  
  // Create the blackboard and set resources BEFORE creating the tree
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);
  blackboard->set("hri_client", hri_client);
  
  // Get the path to the XML file
  std::string package_share_dir = ament_index_cpp::get_package_share_directory("bt_examples");
  std::string tree_path = package_share_dir + "/config/drink_order_client_tree.xml";
  
  // Load the tree from XML using the blackboard containing the resources
  auto tree = factory.createTreeFromFile(tree_path, blackboard);
  
  // Logger for debugging
  BT::StdCoutLogger logger(tree);
  
  RCLCPP_INFO(node->get_logger(), "Drink order behavior tree (with HRIClient) started");
  RCLCPP_INFO(
    node->get_logger(), "The robot will ask what you want to drink, listen, and repeat it back");
  
  // Node executor (action and service futures complete when it spins)
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  // Main loop: tree tick at 10 Hz
  rclcpp::Rate rate(10);
  BT::NodeStatus status = BT::NodeStatus::IDLE;
  
  while (rclcpp::ok()) {
    // Process ALL pending ROS callbacks. spin_some() runs only one event per action
    // client in each call: with simple_hri's feedback at 10 Hz, the response, result, or
    // cancellation of a goal would arrive late
    executor.spin_all(std::chrono::milliseconds(10));
    
    // Evaluate the tree
    status = tree.tickOnce();
    
    if (status == BT::NodeStatus::RUNNING) {
      // The tree is still running
      rate.sleep();
    } else if (status == BT::NodeStatus::SUCCESS) {
      RCLCPP_INFO(node->get_logger(), "Interaction completed successfully!");
      break;
    } else if (status == BT::NodeStatus::FAILURE) {
      RCLCPP_ERROR(node->get_logger(), "Interaction failed");
      break;
    }
  }
  
  rclcpp::shutdown();
  return 0;
}
