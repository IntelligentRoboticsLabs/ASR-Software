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

#include "nav2_example/simple_navigation_app.hpp"

SimpleNavigationApp::SimpleNavigationApp()
: Node("simple_navigation_app")
{
  // 1. Composition: the app HAS A NavigationClient (no inheritance)
  //    Pattern: use capabilities as components instead of multiple inheritance
  //    Passing 'this': we pass the node pointer directly to the client
  //    - It is safe: the client lives in the node (same lifetime)
  //    - shared_from_this() cannot be used in the constructor
  //    - The client uses this node to create clients, timers, logging, etc.
  nav_client_ = std::make_shared<NavigationClient>(this);
  
  // 2. Goal (map frame) and maximum time to reach it as PARAMETERS:
  //    they can change without recompiling (--ros-args -p x:=... -p goal_timeout:=...)
  //    create_pose_stamped(): builds the goal without handling quaternions by hand
  //    declare_parameter() returns the value (default or given on the command line)
  target_pose_ = nav_client_->create_pose_stamped(
    declare_parameter("x", 6.0), declare_parameter("y", -2.0), declare_parameter("yaw", 0.0));
  // Seconds of ROBOT time to reach the goal; after that, the goal is canceled (TIMEOUT)
  goal_timeout_ = declare_parameter("goal_timeout", 120.0);

  RCLCPP_INFO(get_logger(), "Navigation application started");
  
  // 3. Periodic timer: NON-BLOCKING pattern
  //    The node keeps processing callbacks while it checks the state
  timer_ = create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&SimpleNavigationApp::control_cycle, this));
}

void SimpleNavigationApp::control_cycle()
{
  // PHASE 1: Check that the CAPABILITY is ready
  // Uses: wait_until_ready(timeout)
  // Purpose: make sure Nav2 is ready before sending goals
  if (!navigation_ready_) {
    if (nav_client_->wait_until_ready(std::chrono::seconds(1))) {
      RCLCPP_INFO(get_logger(), "Navigation ready");
      navigation_ready_ = true;
    }
    return;  // Keep waiting in the next iteration
  }
  
  // PHASE 2: Activate the CAPABILITY (send the goal)
  // Uses: start_navigation(target_pose, timeout)
  // Purpose: request navigation asynchronously (non-blocking)
  if (!goal_sent_) {
    RCLCPP_INFO(get_logger(), "Sending navigation goal...");
    nav_client_->start_navigation(target_pose_, goal_timeout_);
    goal_sent_ = true;
    return;
  }

  // PHASE 3: Monitor the PROGRESS of the capability
  // Uses: is_navigation_done() to check whether the capability finished (it also checks
  //       the timeout: if it runs out, it cancels the goal)
  // Uses: get_navigation_feedback() to get progress information
  if (!nav_client_->is_navigation_done()) {
    // Goal in progress: check the feedback (optional but useful)
    auto feedback = nav_client_->get_navigation_feedback();
    if (feedback) {
      RCLCPP_INFO(get_logger(), 
                  "\t-Distance remaining: %.2f m | Time: %.1f s",
                  feedback->distance_remaining,
                  rclcpp::Duration(feedback->navigation_time).seconds());
    }
    return;
  }
  
  // PHASE 4: Process the RESULT of the capability
  // Uses: get_navigation_state() to know HOW it ended
  // Purpose: make decisions based on the result (continue, retry, etc.)
  auto state = nav_client_->get_navigation_state();
  if (state == NavigationState::COMPLETED) {
    RCLCPP_INFO(get_logger(), "Navigation completed successfully");
  } else {
    // ERROR (Nav2 aborted or rejected it), TIMEOUT, or CANCELED
    RCLCPP_WARN(get_logger(), "Navigation failed (%s)", to_string(state));
  }

  // Task completed: stop the timer and finish (rclcpp::spin() returns in main)
  timer_->cancel();
  RCLCPP_INFO(get_logger(), "Application finished");
  rclcpp::shutdown();
}
