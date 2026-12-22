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

#include "rclcpp/rclcpp.hpp"
#include "nav2_example/simple_navigation_app_wait.hpp"

int main(int argc, char** argv)
{
  // Initialize ROS 2
  rclcpp::init(argc, argv);
  
  // Create the navigation application (navigation runs in the constructor)
  // Pattern: blocking code in the constructor is acceptable for simple apps
  auto app = std::make_shared<SimpleNavigationAppWait>();
  
  // We only need one node in the executor
  // NavigationClient is now a component that uses the app's node
  // Spin to keep the node alive and process leftover callbacks
  // In this case it is not strictly necessary because wait_for_navigation_result()
  // already processes callbacks internally, but it is good practice
  rclcpp::spin(app);
  
  // Cleanup
  rclcpp::shutdown();
  return 0;
}
