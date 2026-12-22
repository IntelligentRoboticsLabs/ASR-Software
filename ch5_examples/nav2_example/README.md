# nav2_example

Examples of using the Nav2 `NavigateToPose` action through `NavigationClient`
(`navigation_client` package).

## Contents

**`simple_navigation_app`** (NON-BLOCKING pattern):

- Uses `NavigationClient` from a timer, in 4 phases:
  1. Check that Nav2 is available (`wait_until_ready`)
  2. Send the goal (`start_navigation`, with a *timeout*)
  3. Monitor the progress (`is_navigation_done`, `get_navigation_feedback`)
  4. Process the result (`get_navigation_state`: `COMPLETED`, `ERROR`, `TIMEOUT`, or
     `CANCELED`)
- The goal and the *timeout* are parameters: `x`, `y`, `yaw` (`map` frame) and
  `goal_timeout` (seconds of robot time; 120 by default).
- It exits when the navigation finishes.

**`simple_navigation_app_wait`** (BLOCKING pattern):

- Visits 4 waypoints in sequence with `wait_for_navigation_result()`.
- Simpler code for sequences, but the node does nothing else while it waits.

## Package structure

```text
nav2_example/
├── include/nav2_example/
│   ├── simple_navigation_app.hpp
│   └── simple_navigation_app_wait.hpp
├── src/
│   ├── simple_navigation_app.cpp
│   ├── simple_navigation_app_main.cpp
│   ├── simple_navigation_app_wait.cpp
│   └── simple_navigation_app_wait_main.cpp
├── CMakeLists.txt
└── package.xml
```

`NavigationClient` is in the `navigation_client` package (see its README).

## Building

```bash
cd ~/ros2_ws
python3 -m colcon build --symlink-install --packages-up-to nav2_example
source install/setup.bash
```

## Usage

With Nav2 running, a map loaded and the robot localized:

```bash
# One goal (non-blocking); the goal and the timeout can be changed
ros2 run nav2_example simple_navigation_app
ros2 run nav2_example simple_navigation_app --ros-args -p x:=2.0 -p y:=1.5 -p goal_timeout:=60.0

# Several waypoints in sequence (blocking)
ros2 run nav2_example simple_navigation_app_wait
```

In simulation, add `-p use_sim_time:=true`: the *timeout* counts robot time.

With the TurtleBot 4, start its simulator with localization, Nav2 and a map, and undock the
robot (see the main [README](../../README.md#turtlebot-4)). Then give a goal on that map,
for example in the maze:

```bash
ros2 run nav2_example simple_navigation_app --ros-args -p use_sim_time:=true -p x:=-2.0 -p y:=0.0
```

The waypoints of `simple_navigation_app_wait` are written in its code for the map of the
Kobuki's house, so they do not fit the TurtleBot 4's maps.

## Using NavigationClient in your own package

`package.xml`:

```xml
<depend>navigation_client</depend>
```

`CMakeLists.txt`:

```cmake
find_package(navigation_client REQUIRED)
target_link_libraries(my_application navigation_client::navigation_client)
```

Code:

```cpp
#include "navigation_client/navigation_client.hpp"

// In the node constructor (composition: the client uses this node)
nav_client_ = std::make_shared<NavigationClient>(this);
```
