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

#include "nav2_example/simple_navigation_app_wait.hpp"

SimpleNavigationAppWait::SimpleNavigationAppWait()
: Node("simple_navigation_app_wait")
{
    // 1. Composition: the app HAS A NavigationClient
    //    Passing 'this': we pass the node pointer directly
    //    - Safe because the client lives in the node (same lifetime)
    //    - shared_from_this() cannot be used in the constructor
    nav_client_ = std::make_shared<NavigationClient>(this);
    
    RCLCPP_INFO(get_logger(), "=== BLOCKING navigation application started ===");
    
    // 2. PHASE 1: Check that Nav2 is available
    RCLCPP_INFO(get_logger(), "Waiting for Nav2 to be available...");
    if (!nav_client_->wait_until_ready(std::chrono::seconds(10))) {
      RCLCPP_ERROR(get_logger(), "Nav2 not available after 10 seconds");
      return;
    }
    RCLCPP_INFO(get_logger(), "✓ Nav2 available");
    
    // 3. Define the waypoint sequence
    // Pattern: list of poses the robot will visit in order
    std::vector<std::tuple<double, double, double>> waypoints = {
      {6.0, -2.0, 0.0},      // Waypoint 1: (x, y, yaw)
      {3.7, 0.7, 1.57},      // Waypoint 2
      {-5.5, 0.0, 3.14},      // Waypoint 3
      {0.0, 0.0, 0.0}        // Waypoint 4: back to the origin
    };
    
    RCLCPP_INFO(get_logger(), "Navigating through %zu waypoints...", waypoints.size());
    
    // 4. PHASES 2-4: Iterate over the waypoints using wait_for_navigation_result()
    // SIMPLE BLOCKING pattern: send -> wait -> process -> next
    for (size_t i = 0; i < waypoints.size(); i++) {
      auto [x, y, yaw] = waypoints[i];
      
      // Create the goal
      auto goal = nav_client_->create_pose_stamped(x, y, yaw);
      
      RCLCPP_INFO(get_logger(), 
                  "\n[Waypoint %zu/%zu] Navigating to (%.2f, %.2f, %.2f rad)...",
                  i + 1, waypoints.size(), x, y, yaw);
      
      // Send the goal with a maximum time (robot time) of 300 s
      // (if an earlier goal were in progress, it is canceled)
      nav_client_->start_navigation(goal, 300.0);
      
      // KEY: BLOCKING wait until it finishes
      // wait_for_navigation_result() internally processes callbacks and checks the state
      // Returns: true on success, false if it failed/timed out/was canceled
      bool success = nav_client_->wait_for_navigation_result();
      
      // Process the result
      if (success) {
        RCLCPP_INFO(get_logger(), 
                    "✓ Waypoint %zu completed SUCCESSFULLY",
                    i + 1);
      } else {
        RCLCPP_ERROR(get_logger(), 
                     "✗ Waypoint %zu FAILED (%s)",
                     i + 1, to_string(nav_client_->get_navigation_state()));
        RCLCPP_ERROR(get_logger(), "Aborting navigation sequence");
        return;  // Exit if any waypoint fails
      }
    }
    
    // 5. Sequence completed successfully
    RCLCPP_INFO(get_logger(), 
                "\n=== ✓ Sequence completed successfully: %zu/%zu waypoints ===",
                waypoints.size(), waypoints.size());
}
