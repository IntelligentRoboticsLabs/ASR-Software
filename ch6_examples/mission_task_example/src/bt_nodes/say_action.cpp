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

#include "mission_task_example/bt_nodes/say_action.hpp"

namespace mission_task_example
{

SayAction::SayAction(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  if (!config.blackboard->get("node", node_)) {
    throw BT::RuntimeError("Missing required node in blackboard");
  }
  hri_client_ = std::make_shared<HRIClient>(node_.get());
}

BT::NodeStatus SayAction::onStart()
{
  std::string text;
  if (!getInput("text", text)) {
    RCLCPP_ERROR(node_->get_logger(), "Say: 'text' input port is required");
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(node_->get_logger(), "Saying: '%s'", text.c_str());
  hri_client_->start_speaking(text, 10.0);  // timeout: 10 s
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SayAction::onRunning()
{
  if (!hri_client_->is_speaking_done()) {
    return BT::NodeStatus::RUNNING;
  }
  // COMPLETED, ERROR, TIMEOUT or CANCELED
  auto state = hri_client_->get_speaking_state();
  if (state != OperationState::COMPLETED) {
    RCLCPP_ERROR(node_->get_logger(), "Say failed (%s)", to_string(state));
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

void SayAction::onHalted()
{
  hri_client_->cancel_speaking();  // The robot stops speaking
}

}  // namespace mission_task_example
