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


#include "bt_examples/bt_nodes/extract_info_action.hpp"

ExtractInfoAction::ExtractInfoAction(
  const std::string & name,
  const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  if (!config.blackboard->get("node", node_)) {
    throw BT::RuntimeError("Missing required node in blackboard");
  }
  extract_client_ = node_->create_client<Extract>("/extract_service");
}

BT::NodeStatus ExtractInfoAction::onStart()
{
  // Get the interest from the input port
  std::string interest;
  if (!getInput("interest", interest)) {
    RCLCPP_ERROR(node_->get_logger(), "ExtractInfoAction: 'interest' input port is required");
    return BT::NodeStatus::FAILURE;
  }

  // Get the full text from the input port (Extract does not record audio: the text
  // comes from ListenText)
  std::string full_text;
  if (!getInput("full_text", full_text)) {
    RCLCPP_ERROR(node_->get_logger(), "ExtractInfoAction: 'full_text' input port is required");
    return BT::NodeStatus::FAILURE;
  }

  // Wait for the service server to be available
  if (!extract_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_ERROR(node_->get_logger(), "Extract service not available");
    return BT::NodeStatus::FAILURE;
  }

  // Create the service request
  auto request = std::make_shared<Extract::Request>();
  request->interest = interest;
  request->text = full_text;

  RCLCPP_INFO(
    node_->get_logger(), "Extracting '%s' from: '%s'", interest.c_str(), full_text.c_str());

  // Send an asynchronous request
  future_ = extract_client_->async_send_request(request);
  start_time_ = std::chrono::steady_clock::now();

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ExtractInfoAction::onRunning()
{
  // Check the timeout (30 seconds: a local LLM running on a CPU can be slow)
  auto elapsed = std::chrono::steady_clock::now() - start_time_;
  if (elapsed > std::chrono::seconds(30)) {
    RCLCPP_ERROR(node_->get_logger(), "Extract service timeout");
    onHalted();
    return BT::NodeStatus::FAILURE;
  }

  // Check whether the future is ready
  if (future_ && future_->future.valid() &&
    future_->future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
  {
    auto response = future_->future.get();
    future_.reset();

    // simple_hri returns "NONE" if there is nothing relevant and "ERROR..." if it fails
    if (response->result.empty() || response->result == "NONE" ||
      response->result.rfind("ERROR", 0) == 0)
    {
      RCLCPP_WARN(
        node_->get_logger(), "Extract found nothing: '%s'", response->result.c_str());
      return BT::NodeStatus::FAILURE;
    }

    RCLCPP_INFO(node_->get_logger(), "Extracted: '%s'", response->result.c_str());
    setOutput("extracted_info", response->result);

    return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;
}

void ExtractInfoAction::onHalted()
{
  // A service cannot be canceled: the request is forgotten (the late response is ignored)
  if (future_) {
    extract_client_->remove_pending_request(*future_);
    future_.reset();
  }
}
