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

#ifndef NAVIGATION_CLIENT__NAVIGATION_CLIENT_HPP_
#define NAVIGATION_CLIENT__NAVIGATION_CLIENT_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

// Goal state. Same states as OperationState (HRIClient):
// every capability fulfills the same contract
enum class NavigationState
{
  IDLE,         // No goal has been sent yet
  IN_PROGRESS,  // Goal sent, not finished
  COMPLETED,    // Nav2 reached the goal
  ERROR,        // Nav2 rejected or aborted the goal
  TIMEOUT,      // Time ran out (the client canceled the goal)
  CANCELED      // Canceled by cancel_navigation() or by the server
};

// State name, for the logs
const char * to_string(NavigationState state);

// NavigationClient: simplified client for interacting with Nav2 (NavigateToPose)
//
// CAPABILITY CONTRACT (same as HRIClient), NON-BLOCKING:
//   wait_until_ready()          is Nav2 available?
//   start_navigation(pose, t)   sends the goal and returns immediately
//   is_navigation_done()        checked on every control cycle
//   get_navigation_state()      how it finished: COMPLETED, ERROR, TIMEOUT, or CANCELED
//   get_navigation_feedback()   progress (distance remaining, time...)
//   cancel_navigation()         finishes it with the CANCELED state
//
// DESIGN DECISION - Composition with a raw pointer:
// - It keeps a raw pointer to its node (rclcpp::Node*), which must outlive the client
//   (for example, because the client is a member of the node).
// - So the node can pass 'this' from its constructor (where
//   shared_from_this() cannot be used).
//
// The node is assumed to run in a single-threaded executor (rclcpp::spin or spin_some):
// the callbacks and the control loop never run at the same time.
class NavigationClient
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit NavigationClient(rclcpp::Node * node);

  // Checks that the navigation server is available
  bool wait_until_ready(std::chrono::seconds timeout = std::chrono::seconds(5));

  // Sends a goal ASYNCHRONOUSLY (returns immediately).
  // timeout_sec: if it has not finished in that time, is_navigation_done() cancels it and
  // the state becomes TIMEOUT. It counts ROBOT time (node clock: with use_sim_time, the
  // simulator's). 0 = no limit
  void start_navigation(const geometry_msgs::msg::PoseStamped & target_pose,
    double timeout_sec = 0.0);

  // true when the goal has finished (for any reason). It also checks the timeout
  bool is_navigation_done();

  // How the goal finished: COMPLETED, ERROR, TIMEOUT, or CANCELED
  NavigationState get_navigation_state() const {return state_;}

  // Latest feedback received (nullptr before the first one)
  std::shared_ptr<const NavigateToPose::Feedback> get_navigation_feedback() const
  {
    return last_feedback_;
  }

  // Cancels the goal in progress (even if Nav2 has not accepted it yet)
  void cancel_navigation();

  // BLOCKING wait until the current goal finishes; true if it arrived (COMPLETED).
  // It spins the node (spin_all()): it can only be used if the node is NOT already in an
  // executor (e.g., in the constructor, before rclcpp::spin). Useful in simple sequences.
  bool wait_for_navigation_result();

  // Helper method to create poses in the "map" frame
  geometry_msgs::msg::PoseStamped create_pose_stamped(double x, double y, double yaw);

private:
  // Callbacks. 'seq' identifies the goal they belong to: the callbacks of an earlier
  // goal (e.g., its result, which arrives after a timeout) must not change the state
  // of the new goal
  void goal_response_callback(const GoalHandleNav::SharedPtr & goal_handle, uint64_t seq);
  void feedback_callback(
    const std::shared_ptr<const NavigateToPose::Feedback> feedback, uint64_t seq);
  void result_callback(const GoalHandleNav::WrappedResult & result, uint64_t seq);

  // Asks Nav2 to cancel (even if not accepted yet) and considers the goal finished
  void finish(NavigationState state);
  void cancel_goal(const GoalHandleNav::SharedPtr & goal_handle);

  // Node for the communication
  // NOTE: raw pointer; the node must outlive the client
  rclcpp::Node * node_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandleNav::SharedPtr goal_handle_;

  NavigationState state_ = NavigationState::IDLE;
  std::optional<rclcpp::Time> deadline_;   // Deadline (robot time)
  bool cancel_requested_ = false;          // Cancel once accepted
  uint64_t goal_seq_ = 0;                  // Current goal

  std::shared_ptr<const NavigateToPose::Feedback> last_feedback_;
};

#endif  // NAVIGATION_CLIENT__NAVIGATION_CLIENT_HPP_
