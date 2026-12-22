/**
 * @file fsm_oop_example.hpp
 * @brief Declarations for the FSM example with the object-oriented pattern
 */

#ifndef FSM_EXAMPLES__FSM_OOP_EXAMPLE_HPP_
#define FSM_EXAMPLES__FSM_OOP_EXAMPLE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <memory>
#include <string>

namespace fsm_examples
{

// Forward declarations
class OOPFSMRobot;

// ============================================================================
// BASE INTERFACE FOR ALL STATES
// ============================================================================
class State
{
public:
  virtual void on_entry() {}
  virtual void on_do() = 0;
  virtual void on_exit() {}
  virtual State* check_transitions() = 0;
  virtual ~State() = default;
  
  virtual std::string get_name() const = 0;
};

// ============================================================================
// CONCRETE STATES
// ============================================================================
// Each concrete state keeps a pointer to the robot (context) to:
//   1. Read sensors and make decisions in check_transitions()
//   2. Execute actions (publish velocities) in on_entry/on_do/on_exit
//   3. Access the logger for debugging
// This follows the State pattern: states have access to the context.
// ============================================================================

class IdleState : public State
{
  OOPFSMRobot* robot_;  // Context: robot data and actions

public:
  explicit IdleState(OOPFSMRobot* r);
  
  void on_entry() override;
  void on_do() override;
  State* check_transitions() override;
  void on_exit() override;
  std::string get_name() const override { return "IDLE"; }
};

class MovingState : public State
{
  OOPFSMRobot* robot_;  // Context: robot data and actions

public:
  explicit MovingState(OOPFSMRobot* r);
  
  void on_entry() override;
  void on_do() override;
  State* check_transitions() override;
  void on_exit() override;
  std::string get_name() const override { return "MOVING"; }
};

class StoppedState : public State
{
  OOPFSMRobot* robot_;  // Context: robot data and actions
  rclcpp::Time entry_time_;

public:
  explicit StoppedState(OOPFSMRobot* r);
  
  void on_entry() override;
  void on_do() override;
  State* check_transitions() override;
  void on_exit() override;
  std::string get_name() const override { return "STOPPED"; }
};

// ============================================================================
// STATE MACHINE
// ============================================================================

class StateMachine
{
  State* current_state_;
  rclcpp::Logger logger_;

public:
  StateMachine(State* initial_state, rclcpp::Logger logger);
  ~StateMachine();

  void step();
};

// ============================================================================
// ROBOT NODE WITH AN OBJECT-ORIENTED FSM
// ============================================================================
// OOPFSMRobot acts as the CONTEXT in the State pattern:
//   - Contains the FSM (StateMachine) that manages the states
//   - Provides access to sensors, actuators and configuration
//   - Concrete states receive a pointer to this context
//   - Sensor callbacks only update variables (min_distance_)
//   - The timer calls fsm_->step() so that the FSM makes decisions
// ============================================================================

class OOPFSMRobot : public rclcpp::Node
{
  StateMachine* fsm_;
  
  // State variables (shared memory between states)
  double min_distance_ = 10.0;
  const double OBSTACLE_THRESHOLD = 0.5;
  bool start_button_pressed_ = false;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

public:
  OOPFSMRobot();
  ~OOPFSMRobot();

  // Public interface so states can access robot information
  double get_min_distance() const { return min_distance_; }
  double get_obstacle_threshold() const { return OBSTACLE_THRESHOLD; }
  bool is_start_pressed() const { return start_button_pressed_; }
  void clear_start_button() { start_button_pressed_ = false; }
  
  void publish_velocity(double linear, double angular);
  void simulate_start_button();

private:
  void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void control_cycle();

  friend class SimulatedInputOOP;
};

// ============================================================================
// INPUT SIMULATION
// ============================================================================

class SimulatedInputOOP : public rclcpp::Node
{
public:
  explicit SimulatedInputOOP(std::shared_ptr<OOPFSMRobot> robot);

private:
  std::shared_ptr<OOPFSMRobot> robot_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace fsm_examples

#endif  // FSM_EXAMPLES__FSM_OOP_EXAMPLE_HPP_
