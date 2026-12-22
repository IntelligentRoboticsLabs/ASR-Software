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

#include <memory>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "mission_task_example/mission_executor.hpp"
#include "mission_task_example/bt_task_node.hpp"
#include "mission_task_example/bt_nodes/say_action.hpp"

using mission_task_example::BTTaskNode;

// Creates a task: a BTTaskNode that runs the BT of the given XML file
std::shared_ptr<BTTaskNode> create_task(const std::string & name, const std::string & xml_file)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"bt_xml_file", xml_file}});
  auto task = std::make_shared<BTTaskNode>(name, options);

  // Custom BT nodes that its tree can use
  task->get_factory().registerNodeType<mission_task_example::SayAction>("Say");
  return task;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<rclcpp::Node>("mission_fsm_node");
  RCLCPP_INFO(node->get_logger(), "Initializing Mission FSM Node");
  
  // BT XML files of tasks A, B and C, in config/. They are parameters: declare_parameter()
  // returns the default value or the one given in the launch file or the command line
  std::string task_a_xml = node->declare_parameter("task_a", std::string("task_a.xml"));
  std::string task_b_xml = node->declare_parameter("task_b", std::string("task_b.xml"));
  std::string task_c_xml = node->declare_parameter("task_c", std::string("task_c.xml"));
  std::string config_dir =
    ament_index_cpp::get_package_share_directory("mission_task_example") + "/config/";

  // Create lifecycle nodes for each task with its BT XML file
  RCLCPP_INFO(node->get_logger(), "Creating BT task lifecycle nodes...");
  auto task_a_node = create_task("task_a_node", config_dir + task_a_xml);
  auto task_b_node = create_task("task_b_node", config_dir + task_b_xml);
  auto task_c_node = create_task("task_c_node", config_dir + task_c_xml);

  RCLCPP_INFO(node->get_logger(), "Creating Mission Executor");
  auto mission_executor = std::make_unique<mission_task_example::MissionExecutor>(
    node, task_a_node, task_b_node, task_c_node);
  
  RCLCPP_INFO(node->get_logger(), "Initializing Mission Executor");
  mission_executor->initialize();
  
  RCLCPP_INFO(node->get_logger(), "Mission FSM Node ready");
  
  // Create executor for spinning multiple nodes
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(task_a_node->get_node_base_interface());
  executor.add_node(task_b_node->get_node_base_interface());
  executor.add_node(task_c_node->get_node_base_interface());
  
  executor.spin();
  
  rclcpp::shutdown();
  return 0;
}
