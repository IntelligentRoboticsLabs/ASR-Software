#include "bt_examples/bt_nodes/return_to_charger_action.hpp"

ReturnToChargerAction::ReturnToChargerAction(
  const std::string& name,
  const BT::NodeConfiguration& config)
: BT::StatefulActionNode(name, config)
{
  if (!config.blackboard->get("node", node_)) {
    throw BT::RuntimeError("Missing required node in blackboard");
  }
  // La capacidad de navegación: el cliente vive mientras viva este nodo del árbol
  nav_client_ = std::make_shared<NavigationClient>(node_.get());
  robot_in_charger_pub_ =
    node_->create_publisher<std_msgs::msg::Bool>("/robot_in_charger", 1);
}

BT::PortsList ReturnToChargerAction::providedPorts() {
  return {
    BT::InputPort<double>("charger_x", 0.0, "Charger X coordinate"),
    BT::InputPort<double>("charger_y", 0.0, "Charger Y coordinate")
  };
}

BT::NodeStatus ReturnToChargerAction::onStart() {
  // Leer la posición del cargador cada vez que el nodo empieza
  if (!getInput("charger_x", charger_x_) ||
      !getInput("charger_y", charger_y_)) {
    RCLCPP_ERROR(node_->get_logger(), "Missing charger position");
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(node_->get_logger(), "Returning to charger at (%.2f, %.2f)",
              charger_x_, charger_y_);
  goal_sent_ = false;
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ReturnToChargerAction::onRunning() {
  // 1. Esperar a que Nav2 esté disponible
  if (!nav_client_->wait_until_ready(std::chrono::seconds(1))) {
    return BT::NodeStatus::RUNNING;
  }

  // 2. Enviar el objetivo (la pose del cargador) una sola vez
  if (!goal_sent_) {
    auto target_pose = nav_client_->create_pose_stamped(
      charger_x_, charger_y_, 0.0);
    nav_client_->start_navigation(target_pose, 120.0);  // timeout: 120 s
    goal_sent_ = true;
    return BT::NodeStatus::RUNNING;
  }

  // 3. Objetivo terminado (COMPLETED, ERROR, TIMEOUT o CANCELED)
  if (nav_client_->is_navigation_done()) {
    auto state = nav_client_->get_navigation_state();
    if (state != NavigationState::COMPLETED) {
      RCLCPP_ERROR(node_->get_logger(), "Failed to reach charger (%s)",
                   to_string(state));
      return BT::NodeStatus::FAILURE;
    }
    RCLCPP_INFO(node_->get_logger(), "Reached charger! Ready to recharge.");
    std_msgs::msg::Bool msg;
    msg.data = true;
    robot_in_charger_pub_->publish(msg);
    return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::RUNNING;  // Sigue navegando
}

void ReturnToChargerAction::onHalted() {
  // Detenido por el árbol: cancelar el objetivo (si hay uno en curso)
  nav_client_->cancel_navigation();
  goal_sent_ = false;
}
