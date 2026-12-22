/**
 * @file fsm_basic_example.cpp
 * @brief Example 1: Basic FSM with the switch-case pattern - Implementation
 * 
 * This example illustrates the simplest implementation of an FSM in ROS 2.
 * Advantages: Direct, easy to understand
 * Limitations: No on_entry/on_exit, actions may repeat
 * 
 * Based on the ASR book: Chapter 11 (Lab 4, Mission coordination with FSMs),
 * section "Basic pattern: switch-case"
 */

#include "fsm_examples/fsm_basic_example.hpp"

namespace fsm_examples
{

// ============================================================================
// IMPLEMENTATION OF BasicFSMRobot
// ============================================================================

BasicFSMRobot::BasicFSMRobot() : Node("basic_fsm_robot"), current_state_(State::IDLE)
  {
    // Subscriptions
    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", 10,
      std::bind(&BasicFSMRobot::laser_callback, this, std::placeholders::_1));
    
    // Publishers
    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    
    // Timer for the control loop (100 ms = 10 Hz)
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&BasicFSMRobot::control_cycle, this));
    
    RCLCPP_INFO(this->get_logger(), "Basic FSM started in state IDLE");
    RCLCPP_INFO(this->get_logger(), "Waiting for the START button (simulated after 5 s)...");
  }

void BasicFSMRobot::laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  // Sensor callback: ONLY updates memory, DOES NOT make decisions
  if (!msg->ranges.empty()) {
    min_distance_ = *std::min_element(msg->ranges.begin(), msg->ranges.end());
  }
}

void BasicFSMRobot::control_cycle()
{
  // Called periodically (every 100 ms): THIS is where the FSM decides
  
  switch (current_state_) {
      case State::IDLE:
        // Action: stop motors (runs on every cycle - not ideal)
        publish_velocity(0.0, 0.0);
        
        // Transition: if start is pressed, move to MOVING
        if (start_button_pressed_) {
          RCLCPP_INFO(this->get_logger(), "Transition: IDLE -> MOVING");
          current_state_ = State::MOVING;
          start_button_pressed_ = false;
        }
        break;

      case State::MOVING:
        // Action: move forward (runs on every cycle)
        publish_velocity(0.3, 0.0);
        
        // Transition: obstacle detected -> OBSTACLE_DETECTED
        if (min_distance_ < OBSTACLE_THRESHOLD) {
          RCLCPP_WARN(this->get_logger(), 
                      "Obstacle detected at %.2f m! Transition: MOVING -> OBSTACLE_DETECTED",
                      min_distance_);
          current_state_ = State::OBSTACLE_DETECTED;
        }
        break;

      case State::OBSTACLE_DETECTED:
        // Action: brake (runs on every cycle - not ideal)
        publish_velocity(0.0, 0.0);
        
        // Immediate transition to STOPPED
        RCLCPP_INFO(this->get_logger(), "Transition: OBSTACLE_DETECTED -> STOPPED");
        current_state_ = State::STOPPED;
        stopped_time_ = this->now();
        break;

      case State::STOPPED:
        // Action: remain stopped
        publish_velocity(0.0, 0.0);
        
        // Transition: if the obstacle disappears after 2 seconds, back to MOVING
        auto elapsed = (this->now() - stopped_time_).seconds();
        if (min_distance_ > OBSTACLE_THRESHOLD && elapsed > 2.0) {
          RCLCPP_INFO(this->get_logger(), 
                      "Obstacle cleared. Transition: STOPPED -> MOVING");
          current_state_ = State::MOVING;
        }
        break;
    }
  }

void BasicFSMRobot::publish_velocity(double linear, double angular)
{
  auto msg = geometry_msgs::msg::Twist();
  msg.linear.x = linear;
  msg.angular.z = angular;
  vel_pub_->publish(msg);
}

void BasicFSMRobot::simulate_start_button()
{
  start_button_pressed_ = true;
}

// ============================================================================
// IMPLEMENTATION OF SimulatedInput
// ============================================================================

SimulatedInput::SimulatedInput(std::shared_ptr<BasicFSMRobot> robot) 
  : Node("simulated_input"), robot_(robot)
{
  timer_ = this->create_wall_timer(
    std::chrono::seconds(5),
    [this]() { 
      RCLCPP_INFO(this->get_logger(), "Simulating START button press...");
      robot_->simulate_start_button();
      timer_->cancel();
    });
}

}  // namespace fsm_examples

// ============================================================================
// MAIN
// ============================================================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  
  auto robot_node = std::make_shared<fsm_examples::BasicFSMRobot>();
  auto input_node = std::make_shared<fsm_examples::SimulatedInput>(robot_node);
  
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(robot_node);
  executor.add_node(input_node);
  
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  RCLCPP_INFO(robot_node->get_logger(), 
              "EXAMPLE 1: FSM with the switch-case pattern");
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  RCLCPP_INFO(robot_node->get_logger(), 
              "This node simulates a robot that:");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  - Starts in IDLE");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  - Moves forward on 'start'");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  - Stops at obstacles");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  - Resumes moving when the way is clear");
  RCLCPP_INFO(robot_node->get_logger(), " ");
  RCLCPP_INFO(robot_node->get_logger(), 
              "Limitation: Actions repeat on every cycle");
  RCLCPP_INFO(robot_node->get_logger(), 
              "(there is no on_entry/on_exit)");
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
