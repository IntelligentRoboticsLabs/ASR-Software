# navigation_client

Reusable client for the Nav2 `NavigateToPose` action.

## Description

The `NavigationClient` class wraps Nav2 navigation for use in applications
(FSMs) and behavior trees. It fulfills the same **capability contract** as `HRIClient`
(`hri_client`): `start_*()`, `is_*_done()`, `get_*_state()`, `cancel_*()`.

## Features

- Asynchronous (non-blocking) action client for `NavigateToPose`.
- Goal state (`NavigationState`): `IDLE`, `IN_PROGRESS`, `COMPLETED`, `ERROR`,
  `TIMEOUT`, `CANCELED`. `to_string(state)` returns the name, for the logs.
- Per-goal *timeout*, in **robot** time (node clock: with `use_sim_time` it is the
  simulator's, so a goal does not expire early because the simulator runs slowly).
- Cancellation also before Nav2 accepts the goal.
- Each goal has a sequence number: the callbacks of an earlier goal (e.g., its
  result, which arrives after a *timeout*) do not change the state of the new one.
- Blocking method for simple sequences (`wait_for_navigation_result`).
- Helper method to create poses (`create_pose_stamped`).

## Usage

```cpp
#include "navigation_client/navigation_client.hpp"

// In the node constructor (composition: the client uses this node)
nav_client_ = std::make_shared<NavigationClient>(this);

// In the control loop (timer), without blocking:
if (!nav_client_->wait_until_ready(std::chrono::seconds(1))) {
  return;  // Nav2 is not available yet
}
nav_client_->start_navigation(nav_client_->create_pose_stamped(1.0, 2.0, 0.0), 120.0);
// ... following cycles:
if (nav_client_->is_navigation_done()) {
  if (nav_client_->get_navigation_state() == NavigationState::COMPLETED) {
    // Arrived
  } else {
    // ERROR (Nav2 aborted or rejected it), TIMEOUT, or CANCELED
  }
}
```

| Method | Description |
| --- | --- |
| `wait_until_ready(timeout)` | Is the navigation server available? |
| `start_navigation(pose, timeout_sec)` | Sends the goal (asynchronous). `timeout_sec` in robot time; `0` = no limit. If another goal was in progress, it cancels it |
| `is_navigation_done()` | `true` when the goal has finished. If the *timeout* runs out, it cancels the goal (`TIMEOUT`) |
| `get_navigation_state()` | How it finished: `COMPLETED`, `ERROR`, `TIMEOUT`, or `CANCELED` |
| `get_navigation_feedback()` | Latest *feedback* (distance remaining, time...) or `nullptr` |
| `cancel_navigation()` | Cancels the goal → `CANCELED` |
| `wait_for_navigation_result()` | **Blocking**: processes callbacks until the goal finishes; `true` if `COMPLETED`. Only if the node is not already in an executor (e.g., in the constructor) |
| `create_pose_stamped(x, y, yaw)` | Pose in the `map` frame |

## Dependencies

- rclcpp
- rclcpp_action
- nav2_msgs
- geometry_msgs
- tf2
- tf2_geometry_msgs
