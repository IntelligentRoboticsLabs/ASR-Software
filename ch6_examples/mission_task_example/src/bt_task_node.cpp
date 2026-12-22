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

#include "mission_task_example/bt_task_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include <filesystem>

namespace mission_task_example
{

BTTaskNode::BTTaskNode(
  const std::string & node_name,
  const rclcpp::NodeOptions & options)
: TaskLifecycleNode(node_name, options),
  last_bt_status_(BT::NodeStatus::IDLE)
{
  // Declare parameter for BT XML file
  this->declare_parameter("bt_xml_file", "");
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
BTTaskNode::on_configure(const rclcpp_lifecycle::State & previous_state)
{
  auto ret = TaskLifecycleNode::on_configure(previous_state);
  if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS) {
    return ret;
  }

  // Auxiliary node for the BT leaves, named after the task. The __node remap keeps
  // its name even if the process is launched with another node name; the other
  // command-line remaps (for example, scan:=/scan_raw) also apply to it
  const bool use_sim_time = get_parameter("use_sim_time").as_bool();
  rclcpp::NodeOptions options;
  options.arguments({
    "--ros-args",
    "-r", std::string("__node:=") + get_name() + "_bt",
    "-p", std::string("use_sim_time:=") + (use_sim_time ? "true" : "false")});
  bt_node_ = std::make_shared<rclcpp::Node>("_", get_namespace(), options);

  // Its own executor: the task spins the node itself before each tick
  bt_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  bt_executor_->add_node(bt_node_);

  // Resources for the leaves, set BEFORE the tree is created
  blackboard_ = BT::Blackboard::create();
  blackboard_->set("node", bt_node_);

  RCLCPP_INFO(get_logger(), "[%s] Created BT node %s", get_name(), bt_node_->get_name());
  return ret;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
BTTaskNode::on_cleanup(const rclcpp_lifecycle::State & previous_state)
{
  // The base class destroys the tree (do_task_reset) before the node its leaves use
  auto ret = TaskLifecycleNode::on_cleanup(previous_state);

  blackboard_.reset();
  if (bt_executor_ && bt_node_) {
    bt_executor_->remove_node(bt_node_);
  }
  bt_executor_.reset();
  bt_node_.reset();

  return ret;
}

bool BTTaskNode::do_task_work()
{
  // Load BT on first execution (lazy loading in activate)
  if (!tree_) {
    bt_xml_file_ = this->get_parameter("bt_xml_file").as_string();
    
    if (bt_xml_file_.empty()) {
      RCLCPP_ERROR(get_logger(), "[%s] Parameter 'bt_xml_file' not set!", get_name());
      set_task_complete(false);
      return false;
    }
    
    try {
      RCLCPP_INFO(get_logger(), "[%s] Loading BT from: %s", get_name(), bt_xml_file_.c_str());
      
      // Load and create tree from XML file (BehaviorTree.CPP v4 API)
      tree_ = std::make_unique<BT::Tree>(
        factory_.createTreeFromFile(bt_xml_file_, blackboard_));
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "[%s] Failed to load BT: %s", get_name(), e.what());
      set_task_complete(false);
      return false;
    }
  }
  
  // Process all pending callbacks of the BT node (subscriptions, action responses)
  bt_executor_->spin_all(std::chrono::milliseconds(10));

  // Tick the behavior tree
  last_bt_status_ = tree_->tickOnce();
  
  // Check if BT completed
  if (last_bt_status_ == BT::NodeStatus::SUCCESS) {
    RCLCPP_INFO(get_logger(), "[%s] BT completed successfully", get_name());
    set_task_complete(true);
    return true;
  } else if (last_bt_status_ == BT::NodeStatus::FAILURE) {
    RCLCPP_WARN(get_logger(), "[%s] BT failed", get_name());
    set_task_complete(false);
    return false;
  }
  
  // Still running
  return false;
}

void BTTaskNode::do_task_reset()
{
  RCLCPP_INFO(get_logger(), "[%s] Resetting BT task", get_name());
  
  if (tree_) {
    tree_->haltTree();
    tree_.reset();
  }
  
  last_bt_status_ = BT::NodeStatus::IDLE;
}

}  // namespace mission_task_example
