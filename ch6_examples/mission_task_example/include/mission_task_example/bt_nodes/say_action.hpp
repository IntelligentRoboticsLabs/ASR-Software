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

#ifndef MISSION_TASK_EXAMPLE__BT_NODES__SAY_ACTION_HPP_
#define MISSION_TASK_EXAMPLE__BT_NODES__SAY_ACTION_HPP_

#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include "rclcpp/rclcpp.hpp"
#include "hri_client/hri_client.hpp"

namespace mission_task_example
{

/**
 * @brief BT action node that says a text with the HRI capability (simple_hri's /tts_action)
 *
 * It takes the task's auxiliary node from the blackboard ("node") and creates its own
 * HRIClient on it, as the navigation leaves of Chapter 6 create their NavigationClient.
 */
class SayAction : public BT::StatefulActionNode
{
public:
  SayAction(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("text", "Text to say")};
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<HRIClient> hri_client_;  // Lives as long as this BT node
};

}  // namespace mission_task_example

#endif  // MISSION_TASK_EXAMPLE__BT_NODES__SAY_ACTION_HPP_
