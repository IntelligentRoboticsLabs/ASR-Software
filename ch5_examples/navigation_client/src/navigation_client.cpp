// Copyright 2024 Intelligent Robotics Lab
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

#include "navigation_client/navigation_client.hpp"

#include "tf2/LinearMath/Quaternion.hpp"

const char * to_string(NavigationState state)
{
  switch (state) {
    case NavigationState::IDLE: return "IDLE";
    case NavigationState::IN_PROGRESS: return "IN_PROGRESS";
    case NavigationState::COMPLETED: return "COMPLETED";
    case NavigationState::ERROR: return "ERROR";
    case NavigationState::TIMEOUT: return "TIMEOUT";
    case NavigationState::CANCELED: return "CANCELED";
  }
  return "UNKNOWN";
}

NavigationClient::NavigationClient(rclcpp::Node * node)
: node_(node)
{
  // Nav2 action client: encapsulates the asynchronous communication
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
  RCLCPP_DEBUG(node_->get_logger(), "Navigation client initialized");
}

bool NavigationClient::wait_until_ready(std::chrono::seconds timeout)
{
  // PHASE 1: check that the capability is available before sending
  if (!nav_client_->wait_for_action_server(timeout)) {
    RCLCPP_WARN(node_->get_logger(), "Navigation action (navigate_to_pose) not available");
    return false;
  }
  RCLCPP_DEBUG(node_->get_logger(), "Navigation action available");
  return true;
}

void NavigationClient::start_navigation(
  const geometry_msgs::msg::PoseStamped & target_pose, double timeout_sec)
{
  // PHASE 2: send the goal WITHOUT BLOCKING. The callbacks handle the response,
  // the feedback and the result; the application checks is_navigation_done()

  // If a goal was in progress, cancel it: the new one replaces it
  if (state_ == NavigationState::IN_PROGRESS) {
    RCLCPP_DEBUG(node_->get_logger(), "Canceling the previous goal");
    finish(NavigationState::CANCELED);
  }

  goal_handle_.reset();
  last_feedback_.reset();
  cancel_requested_ = false;
  state_ = NavigationState::IN_PROGRESS;

  // Deadline in ROBOT time (node clock): with use_sim_time it is the simulator time,
  // so a goal does not expire early because the simulator runs slowly
  deadline_.reset();
  if (timeout_sec > 0.0) {
    deadline_ = node_->now() + rclcpp::Duration::from_seconds(timeout_sec);
  }

  const uint64_t seq = ++goal_seq_;

  NavigateToPose::Goal goal_msg;
  goal_msg.pose = target_pose;  // Copy of the pose: the caller's is not modified
  goal_msg.pose.header.stamp = node_->now();
  if (goal_msg.pose.header.frame_id.empty()) {
    goal_msg.pose.header.frame_id = "map";
  }

  RCLCPP_DEBUG(
    node_->get_logger(), "Sending goal: (%.2f, %.2f)",
    target_pose.pose.position.x, target_pose.pose.position.y);

  auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

  // Callback 1: response to the request (goal accepted/rejected)
  send_goal_options.goal_response_callback =
    [this, seq](const GoalHandleNav::SharedPtr & goal_handle) {
      goal_response_callback(goal_handle, seq);
    };

  // Callback 2: periodic feedback during navigation
  send_goal_options.feedback_callback =
    [this, seq](GoalHandleNav::SharedPtr,
      const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      feedback_callback(feedback, seq);
    };

  // Callback 3: final navigation result
  send_goal_options.result_callback =
    [this, seq](const GoalHandleNav::WrappedResult & result) {
      result_callback(result, seq);
    };

  nav_client_->async_send_goal(goal_msg, send_goal_options);
}

void NavigationClient::goal_response_callback(
  const GoalHandleNav::SharedPtr & goal_handle, uint64_t seq)
{
  if (seq != goal_seq_) {
    // Goal from an earlier start_navigation(): if it was accepted, cancel it and ignore it
    if (goal_handle) {
      cancel_goal(goal_handle);
    }
    return;
  }

  if (!goal_handle) {
    RCLCPP_ERROR(node_->get_logger(), "Goal rejected by the server");
    state_ = NavigationState::ERROR;
    return;
  }

  goal_handle_ = goal_handle;
  if (cancel_requested_) {
    // cancel_navigation() or a timeout came before Nav2 accepted the goal
    cancel_goal(goal_handle);
    return;
  }

  RCLCPP_DEBUG(node_->get_logger(), "Goal accepted, navigation started");
}

void NavigationClient::feedback_callback(
  const std::shared_ptr<const NavigateToPose::Feedback> feedback, uint64_t seq)
{
  // PHASE 3: progress information for monitoring (distance, time...)
  if (seq != goal_seq_) {
    return;
  }
  last_feedback_ = feedback;
  RCLCPP_DEBUG(
    node_->get_logger(), "Distance remaining: %.2f m | Time: %.1f s",
    feedback->distance_remaining, rclcpp::Duration(feedback->navigation_time).seconds());
}

void NavigationClient::result_callback(const GoalHandleNav::WrappedResult & result, uint64_t seq)
{
  // PHASE 4: the goal has finished on the server
  if (seq != goal_seq_ || state_ != NavigationState::IN_PROGRESS) {
    // Earlier goal, or the client already considered it finished (timeout or cancellation)
    return;
  }

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_DEBUG(node_->get_logger(), "Navigation completed SUCCESSFULLY");
      state_ = NavigationState::COMPLETED;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_WARN(node_->get_logger(), "Navigation ABORTED (obstacle, no plan...)");
      state_ = NavigationState::ERROR;
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_WARN(node_->get_logger(), "Navigation CANCELED");
      state_ = NavigationState::CANCELED;
      break;
    default:
      RCLCPP_ERROR(
        node_->get_logger(), "Unknown result code: %d", static_cast<int>(result.code));
      state_ = NavigationState::ERROR;
      break;
  }
}

void NavigationClient::cancel_goal(const GoalHandleNav::SharedPtr & goal_handle)
{
  try {
    nav_client_->async_cancel_goal(goal_handle);
  } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
    // The goal had already finished: nothing to cancel
  }
}

void NavigationClient::finish(NavigationState state)
{
  cancel_requested_ = true;  // If not accepted yet, it is canceled once accepted
  if (goal_handle_) {
    cancel_goal(goal_handle_);
  }
  state_ = state;
}

void NavigationClient::cancel_navigation()
{
  // Useful when the application changes plans (emergency, new mission...)
  if (state_ == NavigationState::IN_PROGRESS) {
    RCLCPP_INFO(node_->get_logger(), "Navigation canceled");
    finish(NavigationState::CANCELED);
  }
}

bool NavigationClient::is_navigation_done()
{
  if (state_ == NavigationState::IN_PROGRESS && deadline_ && node_->now() > *deadline_) {
    RCLCPP_WARN(node_->get_logger(), "Navigation: timeout, canceling the goal");
    finish(NavigationState::TIMEOUT);
  }
  return state_ != NavigationState::IDLE && state_ != NavigationState::IN_PROGRESS;
}

bool NavigationClient::wait_for_navigation_result()
{
  // BLOCKING method: processes callbacks until the goal finishes.
  // The timeout is the one from start_navigation() (checked by is_navigation_done())
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());
  rclcpp::WallRate rate(10);
  while (rclcpp::ok() && !is_navigation_done()) {
    // spin_all: all pending events (spin_some runs one per action client)
    executor.spin_all(std::chrono::milliseconds(10));
    rate.sleep();
  }
  executor.remove_node(node_->get_node_base_interface());
  RCLCPP_DEBUG(node_->get_logger(), "Goal finished: %s", to_string(state_));
  return state_ == NavigationState::COMPLETED;
}

geometry_msgs::msg::PoseStamped NavigationClient::create_pose_stamped(
  double x, double y, double yaw)
{
  // Makes it easy to create poses without handling quaternions by hand
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp = node_->now();
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = 0.0;

  // Rotation in yaw only (roll = pitch = 0)
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();

  return pose;
}
