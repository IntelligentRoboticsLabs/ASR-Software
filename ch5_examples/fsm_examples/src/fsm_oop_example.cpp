/**
 * @file fsm_oop_example.cpp
 * @brief Example 2: FSM with the object-oriented pattern - Implementation
 * 
 * This example illustrates a more robust architecture where each state is a class
 * that correctly implements on_entry, on_do and on_exit.
 * 
 * Based on the ASR book: Chapter 5 (Finite state machines), section "Anatomy of a state
 * in robotics", and Chapter 11 (Lab 4, Mission coordination with FSMs), section
 * "Object-oriented pattern"
 */

#include "fsm_examples/fsm_oop_example.hpp"

namespace fsm_examples
{

// ============================================================================
// IMPLEMENTATION OF StateMachine
// ============================================================================

StateMachine::StateMachine(State* initial_state, rclcpp::Logger logger)
  : current_state_(initial_state), logger_(logger)
{
  RCLCPP_INFO(logger_, "FSM started in state: %s", 
              current_state_->get_name().c_str());
  current_state_->on_entry();
}

StateMachine::~StateMachine()
{
  delete current_state_;
}

void StateMachine::step()
{
  // 1. Execute current-state logic
  current_state_->on_do();
  
  // 2. Check transitions
  State* next_state = current_state_->check_transitions();
  
  // 3. On a transition: exit, switch, and enter the new state
  if (next_state != nullptr) {
    RCLCPP_INFO(logger_, "Transition: %s -> %s",
                current_state_->get_name().c_str(),
                next_state->get_name().c_str());
    
    current_state_->on_exit();
    delete current_state_;
    current_state_ = next_state;
    current_state_->on_entry();
  }
}

// ============================================================================
// IMPLEMENTATION OF OOPFSMRobot
// ============================================================================

OOPFSMRobot::OOPFSMRobot() : Node("oop_fsm_robot")
  {
    // Subscriptions
    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", 10,
      std::bind(&OOPFSMRobot::laser_callback, this, std::placeholders::_1));
    
    // Publishers
    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    
    // Timer for the control loop
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&OOPFSMRobot::control_cycle, this));
    
    // Initialize FSM in the IDLE state
    fsm_ = new StateMachine(new IdleState(this), this->get_logger());
  }

OOPFSMRobot::~OOPFSMRobot()
{
  delete fsm_;
}

void OOPFSMRobot::publish_velocity(double linear, double angular)
{
  auto msg = geometry_msgs::msg::Twist();
  msg.linear.x = linear;
  msg.angular.z = angular;
  vel_pub_->publish(msg);
}

void OOPFSMRobot::simulate_start_button()
{
  start_button_pressed_ = true;
}

void OOPFSMRobot::laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  if (!msg->ranges.empty()) {
    min_distance_ = *std::min_element(msg->ranges.begin(), msg->ranges.end());
  }
}

void OOPFSMRobot::control_cycle()
{
  // The FSM advances one step. It must be fast and return.
  fsm_->step();
}

// ============================================================================
// IMPLEMENTATION OF THE STATES
// ============================================================================

// IDLE state
IdleState::IdleState(OOPFSMRobot* r) : robot_(r) {}

void IdleState::on_entry()
{
  RCLCPP_INFO(robot_->get_logger(), "[IDLE] Entering state - Stopping motors");
  robot_->publish_velocity(0.0, 0.0);
}

void IdleState::on_do()
{
  // Does nothing, just waits
}

State* IdleState::check_transitions()
{
  if (robot_->is_start_pressed()) {
    robot_->clear_start_button();
    return new MovingState(robot_);
  }
  return nullptr;  // No transition
}

void IdleState::on_exit()
{
  RCLCPP_INFO(robot_->get_logger(), "[IDLE] Exiting state - Preparing to move");
}

// MOVING state
MovingState::MovingState(OOPFSMRobot* r) : robot_(r) {}

void MovingState::on_entry()
{
  RCLCPP_INFO(robot_->get_logger(), "[MOVING] Entering state - Starting movement");
}

void MovingState::on_do()
{
  // Execute continuous action: move forward
  robot_->publish_velocity(0.3, 0.0);
}

State* MovingState::check_transitions()
{
  if (robot_->get_min_distance() < robot_->get_obstacle_threshold()) {
    RCLCPP_WARN(robot_->get_logger(), 
                "[MOVING] Obstacle detected at %.2f m!",
                robot_->get_min_distance());
    return new StoppedState(robot_);
  }
  return nullptr;
}

void MovingState::on_exit()
{
  RCLCPP_INFO(robot_->get_logger(), "[MOVING] Exiting state - Starting to brake");
  // CRITICAL: Stop motors before changing states
  robot_->publish_velocity(0.0, 0.0);
}

// STOPPED state
StoppedState::StoppedState(OOPFSMRobot* r) : robot_(r) {}

void StoppedState::on_entry()
{
  RCLCPP_INFO(robot_->get_logger(), "[STOPPED] Entering state - Robot stopped for safety");
  entry_time_ = robot_->get_clock()->now();
  robot_->publish_velocity(0.0, 0.0);
}

void StoppedState::on_do()
{
  // Keep zero velocity
  robot_->publish_velocity(0.0, 0.0);
}

State* StoppedState::check_transitions()
{
  auto elapsed = (robot_->get_clock()->now() - entry_time_).seconds();
  
  // If the obstacle disappears after 2 seconds, move again
  if (robot_->get_min_distance() > robot_->get_obstacle_threshold() && elapsed > 2.0) {
    RCLCPP_INFO(robot_->get_logger(), 
                "[STOPPED] Obstacle cleared after %.1f seconds", elapsed);
    return new MovingState(robot_);
  }
  return nullptr;
}

void StoppedState::on_exit()
{
  RCLCPP_INFO(robot_->get_logger(), "[STOPPED] Exiting state - Resuming operation");
}

// ============================================================================
// IMPLEMENTATION OF SimulatedInputOOP
// ============================================================================

SimulatedInputOOP::SimulatedInputOOP(std::shared_ptr<OOPFSMRobot> robot) 
  : Node("simulated_input_oop"), robot_(robot)
{
  timer_ = this->create_wall_timer(
    std::chrono::seconds(5),
    [this]() { 
      RCLCPP_INFO(this->get_logger(), ">>> Simulating START button press...");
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
  
  auto robot_node = std::make_shared<fsm_examples::OOPFSMRobot>();
  auto input_node = std::make_shared<fsm_examples::SimulatedInputOOP>(robot_node);
  
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(robot_node);
  executor.add_node(input_node);
  
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  RCLCPP_INFO(robot_node->get_logger(), 
              "EXAMPLE 2: FSM with the object-oriented pattern");
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  RCLCPP_INFO(robot_node->get_logger(), 
              "This node implements the same behavior");
  RCLCPP_INFO(robot_node->get_logger(), 
              "but with a robust OOP architecture:");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  - on_entry: runs ONCE when entering");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  - on_do: runs every cycle");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  - on_exit: runs ONCE when leaving");
  RCLCPP_INFO(robot_node->get_logger(), " ");
  RCLCPP_INFO(robot_node->get_logger(), 
              "Notice how the transitions are cleaner");
  RCLCPP_INFO(robot_node->get_logger(), 
              "and each state manages its own resources");
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
