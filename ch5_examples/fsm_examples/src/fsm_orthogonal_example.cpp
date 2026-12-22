/**
 * @file fsm_orthogonal_example.cpp
 * @brief Example 3: FSM with orthogonal decomposition - Implementation
 * 
 * This example illustrates how to avoid the combinatorial explosion of states
 * through the orthogonal decomposition proposed by Harel (Statecharts).
 * 
 * Based on the ASR book: Chapter 5 (Finite state machines), section "The concurrency
 * problem", and Chapter 11 (Lab 4, Mission coordination with FSMs), section "Orthogonal
 * decomposition"
 */

#include "fsm_examples/fsm_orthogonal_example.hpp"

namespace fsm_examples
{

// ============================================================================
// IMPLEMENTATION OF OrthogonalRobot
// ============================================================================

OrthogonalRobot::OrthogonalRobot() : Node("orthogonal_robot")
  {
    // Subscriptions
    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", 10,
      std::bind(&OrthogonalRobot::laser_callback, this, std::placeholders::_1));
    
    battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
      "/battery_state", 10,
      std::bind(&OrthogonalRobot::battery_callback, this, std::placeholders::_1));
    
    // Publishers
    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    
    // Timer for the control loop
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&OrthogonalRobot::control_cycle, this));
    
    // Timer to show the combined state
    status_timer_ = this->create_wall_timer(
      std::chrono::seconds(3),
      std::bind(&OrthogonalRobot::print_status, this));
    
    // Initialize both FSMs in their initial states
    nav_fsm_ = new GenericStateMachine<NavState>(
      new NavIdleState(this), this->get_logger(), "NAVIGATION");
    
    battery_fsm_ = new GenericStateMachine<BatteryState>(
      new BatteryOKState(this), this->get_logger(), "BATTERY");
    
    RCLCPP_INFO(this->get_logger(), 
                "Orthogonal FSM started: %s + %s",
                nav_fsm_->get_current_state_name().c_str(),
                battery_fsm_->get_current_state_name().c_str());
  }

OrthogonalRobot::~OrthogonalRobot()
{
  delete nav_fsm_;
  delete battery_fsm_;
}

void OrthogonalRobot::publish_velocity(double linear, double angular)
{
  auto msg = geometry_msgs::msg::Twist();
  msg.linear.x = linear;
  msg.angular.z = angular;
  vel_pub_->publish(msg);
}

void OrthogonalRobot::simulate_start_button()
{
  start_button_pressed_ = true;
}

void OrthogonalRobot::laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  if (!msg->ranges.empty()) {
    min_distance_ = *std::min_element(msg->ranges.begin(), msg->ranges.end());
  }
}

void OrthogonalRobot::battery_callback(const sensor_msgs::msg::BatteryState::SharedPtr msg)
{
  battery_percentage_ = msg->percentage * 100.0;
}

void OrthogonalRobot::control_cycle()
{
  // ARCHITECTURAL KEY: Both FSMs run in the same cycle
  // Each one manages its orthogonal dimension of the behavior
  // 
  // COORDINATION WITHOUT BREAKING ORTHOGONALITY:
  // - Battery FSM: modulates top_speed_ according to charge level (system constraint)
  // - Navigation FSM: decides movement, publishing velocity <= top_speed_
  // - No direct coupling: they share a robot state variable
  // 
  // KEY: Battery executes first to update constraints (top_speed_)
  // before navigation generates commands
  battery_fsm_->step();
  nav_fsm_->step();
}

void OrthogonalRobot::print_status()
{
  RCLCPP_INFO(this->get_logger(), 
              "Combined state: [%s] + [%s] | Battery: %.1f%% | Obstacle: %.2fm",
              nav_fsm_->get_current_state_name().c_str(),
              battery_fsm_->get_current_state_name().c_str(),
              battery_percentage_,
              min_distance_);
}

// ============================================================================
// IMPLEMENTATION OF THE NAVIGATION STATES
// ============================================================================

NavIdleState::NavIdleState(OrthogonalRobot* r) : robot_(r) {}

void NavIdleState::on_entry()
{
  RCLCPP_INFO(robot_->get_logger(), "[NAV] Entering IDLE - Stopping motors");
  robot_->publish_velocity(0.0, 0.0);
}

void NavIdleState::on_do()
{
  // Remain stopped
  robot_->publish_velocity(0.0, 0.0);
}

NavState* NavIdleState::check_transitions()
{
  if (robot_->is_start_pressed()) {
    robot_->clear_start_button();
    return new NavMovingState(robot_);
  }
  return nullptr;
}

NavMovingState::NavMovingState(OrthogonalRobot* r) : robot_(r) {}

void NavMovingState::on_entry()
{
  RCLCPP_INFO(robot_->get_logger(), "[NAV] Entering MOVING - Starting movement");
}

void NavMovingState::on_do()
{
  // COORDINATION BETWEEN ORTHOGONAL REGIONS WITHOUT BREAKING ORTHOGONALITY:
  // The navigation FSM publishes the maximum speed allowed by the system
  // The battery FSM modulates top_speed according to the charge level
  // If the battery is critical, top_speed will be 0.0 and the robot stops automatically
  robot_->publish_velocity(robot_->get_top_speed(), 0.0);
}

NavState* NavMovingState::check_transitions()
{
  if (robot_->get_min_distance() < robot_->get_obstacle_threshold()) {
    return new NavStoppedState(robot_);
  }
  return nullptr;
}

void NavMovingState::on_exit()
{
  RCLCPP_INFO(robot_->get_logger(), "[NAV] Exiting MOVING - Braking");
  robot_->publish_velocity(0.0, 0.0);
}

NavStoppedState::NavStoppedState(OrthogonalRobot* r) : robot_(r) {}

void NavStoppedState::on_entry()
{
  RCLCPP_WARN(robot_->get_logger(), "[NAV] Entering STOPPED - Obstacle detected");
  entry_time_ = robot_->get_clock()->now();
  robot_->publish_velocity(0.0, 0.0);
}

void NavStoppedState::on_do()
{
  // Remain stopped
  robot_->publish_velocity(0.0, 0.0);
}

NavState* NavStoppedState::check_transitions()
{
  auto elapsed = (robot_->get_clock()->now() - entry_time_).seconds();
  
  if (robot_->get_min_distance() > robot_->get_obstacle_threshold() && elapsed > 2.0) {
    return new NavMovingState(robot_);
  }
  return nullptr;
}

// ============================================================================
// IMPLEMENTATION OF THE BATTERY STATES
// ============================================================================

BatteryOKState::BatteryOKState(OrthogonalRobot* r) : robot_(r) {}

void BatteryOKState::on_entry()
{
  RCLCPP_INFO(robot_->get_logger(), "[BAT] Battery at optimal level - Maximum speed allowed");
  robot_->set_top_speed(0.3);  // Normal speed
}

void BatteryOKState::on_do()
{
  // Keep the normal maximum speed
  robot_->set_top_speed(0.3);
}

BatteryState* BatteryOKState::check_transitions()
{
  if (robot_->get_battery_percentage() < robot_->get_battery_low_threshold()) {
    return new BatteryLowState(robot_);
  }
  return nullptr;
}

BatteryLowState::BatteryLowState(OrthogonalRobot* r) : robot_(r) {}

void BatteryLowState::on_entry()
{
  RCLCPP_WARN(robot_->get_logger(), "[BAT] Low battery - Reducing maximum speed to 0.15 m/s");
  robot_->set_top_speed(0.15);  // Reduce speed to save energy
}

void BatteryLowState::on_do()
{
  // Keep the reduced speed
  robot_->set_top_speed(0.15);
}

BatteryState* BatteryLowState::check_transitions()
{
  if (robot_->get_battery_percentage() > robot_->get_battery_low_threshold()) {
    return new BatteryOKState(robot_);
  }
  if (robot_->get_battery_percentage() < robot_->get_battery_critical_threshold()) {
    return new BatteryCriticalState(robot_);
  }
  return nullptr;
}

BatteryCriticalState::BatteryCriticalState(OrthogonalRobot* r) : robot_(r) {}

void BatteryCriticalState::on_entry()
{
  RCLCPP_ERROR(robot_->get_logger(), "[BAT] BATTERY CRITICAL - Stopping operations");
  robot_->set_top_speed(0.0);  // Set maximum speed to zero for safety
}

void BatteryCriticalState::on_do()
{
  // Maintain zero speed limit
  robot_->set_top_speed(0.0);
}

BatteryState* BatteryCriticalState::check_transitions()
{
  if (robot_->get_battery_percentage() > robot_->get_battery_critical_threshold() + 5.0) {
    return new BatteryLowState(robot_);
  }
  return nullptr;
}

// ============================================================================
// IMPLEMENTATION OF SimulatedInputOrthogonal
// ============================================================================

SimulatedInputOrthogonal::SimulatedInputOrthogonal(std::shared_ptr<OrthogonalRobot> robot) 
  : Node("simulated_input_orthogonal"), robot_(robot)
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
  
  auto robot_node = std::make_shared<fsm_examples::OrthogonalRobot>();
  auto input_node = std::make_shared<fsm_examples::SimulatedInputOrthogonal>(robot_node);
  
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(robot_node);
  executor.add_node(input_node);
  
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  RCLCPP_INFO(robot_node->get_logger(), 
              "EXAMPLE 3: FSM with orthogonal decomposition");
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  RCLCPP_INFO(robot_node->get_logger(), 
              "This node implements TWO independent FSMs:");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  1. NavigationFSM (IDLE/MOVING/STOPPED)");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  2. BatteryFSM (OK/LOW/CRITICAL)");
  RCLCPP_INFO(robot_node->get_logger(), " ");
  RCLCPP_INFO(robot_node->get_logger(), 
              "Architectural advantage:");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  Without orthogonality: 3×3 = 9 combined states");
  RCLCPP_INFO(robot_node->get_logger(), 
              "  With orthogonality: 3+3 = 6 independent states");
  RCLCPP_INFO(robot_node->get_logger(), " ");
  RCLCPP_INFO(robot_node->get_logger(), 
              "Notice how both FSMs operate simultaneously");
  RCLCPP_INFO(robot_node->get_logger(), 
              "without interfering with each other");
  RCLCPP_INFO(robot_node->get_logger(), 
              "===========================================");
  
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
