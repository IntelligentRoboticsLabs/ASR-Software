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

#ifndef MISSION_TASK_EXAMPLE__BT_TASK_NODE_HPP_
#define MISSION_TASK_EXAMPLE__BT_TASK_NODE_HPP_

#include <string>
#include <memory>
#include "mission_task_example/task_lifecycle_node.hpp"
#include <behaviortree_cpp/bt_factory.h>

namespace mission_task_example
{

/**
 * @brief Generic Behavior Tree task node
 * 
 * This lifecycle node loads and executes a Behavior Tree from an XML file.
 * The XML file path is specified via the "bt_xml_file" ROS parameter.
 *
 * The leaves of Chapter 6 (and NavigationClient, HRIClient) take a regular
 * rclcpp::Node from the blackboard key "node", and a lifecycle node is not one.
 * So, as Nav2's BT Navigator does, the task creates its own auxiliary node
 * (<task name>_bt) in on_configure, puts it in the blackboard as "node",
 * spins it before each tick, and destroys it in on_cleanup.
 */
class BTTaskNode : public TaskLifecycleNode
{
public:
  explicit BTTaskNode(
    const std::string & node_name,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // Factory where custom BT nodes are registered (before the task is configured),
  // for example: register_bt_nodes(task_node->get_factory());
  BT::BehaviorTreeFactory & get_factory() {return factory_;}

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State & previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

protected:
  bool do_task_work() override;
  void do_task_reset() override;

private:
  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;
  std::string bt_xml_file_;
  BT::NodeStatus last_bt_status_;

  // Auxiliary node for the BT leaves, with its own executor (from configure to cleanup)
  rclcpp::Node::SharedPtr bt_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr bt_executor_;
  BT::Blackboard::Ptr blackboard_;
};

}  // namespace mission_task_example

#endif  // MISSION_TASK_EXAMPLE__BT_TASK_NODE_HPP_
