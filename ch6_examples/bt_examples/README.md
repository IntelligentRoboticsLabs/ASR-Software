# bt_examples

Behavior tree examples with BehaviorTree.CPP v4 (`BTCPP_format="4"`) on ROS 2 Jazzy (branch
`main`) or Lyrical (branch `lyrical`). They accompany the book:

- Chapter 6, "Behavior trees" (theory).
- Chapter 12, Lab 5, "Mission coordination with behavior trees", which shows this code in its
  sections "Reference example: bump-and-go with behavior trees" and "Example of an
  interaction capability". The snippets in the book are taken from this package; some are
  excerpts.

The examples:

- **Bump-and-go** (`bumpandgo_bt_example`): the robot moves forward, backs up and turns when
  it finds an obstacle, and returns to its charger with Nav2 when the battery runs low.
- **Drink order** (`drink_order_client_bt_example` and `drink_order_bt_example`): the robot
  asks what you want to drink, listens to the answer, extracts the drink and repeats it,
  with `simple_hri`.

## Package contents

```text
bt_examples/
├── config/
│   ├── bumpandgo_tree.xml              # Bump-and-go tree
│   ├── drink_order_client_tree.xml     # Drink order tree, nodes that use HRIClient
│   └── drink_order_tree.xml            # Drink order tree, nodes that use the actions/service directly
├── include/bt_examples/
│   ├── bt_nodes/                       # Headers of the BT nodes
│   ├── battery_simulator.hpp
│   └── text_utils.hpp
├── src/
│   ├── bt_nodes/                       # BT nodes and register_bt_nodes()
│   ├── bumpandgo_bt_example.cpp        # Main program of bump-and-go
│   ├── drink_order_client_bt_example.cpp
│   ├── drink_order_bt_example.cpp
│   ├── battery_simulator.cpp           # Simulated battery
│   └── text_utils.cpp                  # formatText(): {key} expansion and lists
├── launch/
│   ├── bumpandgo_bt_example.launch.py
│   └── drink_order_bt_example.launch.py
```

The BT nodes are built into the `bt_nodes` library. `register_bt_nodes()`
(`src/bt_nodes/bt_node_registration.cpp`) registers them in the factory with the IDs used in
the XML files. Every node gets the ROS 2 node from the blackboard entry `node`, which the
main program sets before creating the tree; the `*Client` nodes also get the shared
`HRIClient` from the entry `hri_client`.

## Dependencies and building

- BehaviorTree.CPP v4: installed by `rosdep` (package `ros-<distro>-behaviortree-cpp`).
- `navigation_client` (this repository): used by `ReturnToCharger` to send goals to Nav2.
- `hri_client` (this repository) and `simple_hri` / `simple_hri_interfaces` (downloaded with
  `vcs import < thirdparty.repos` at the root of the repository): used by the interaction nodes.

The installation (rosdep, `vcs`, Python virtual environment) and the first build of the
whole workspace are described in the [repository README](../../README.md). After that, to
rebuild only this package:

```bash
cd ~/ros2_ws
source .venv/bin/activate
python3 -m colcon build --symlink-install --packages-select bt_examples
source install/setup.bash
```

## Bump-and-go

### Running it

```bash
# Terminal 1: Kobuki simulator
ros2 launch kobuki simulation.launch.py

# Terminal 2: Nav2, needed only when the robot returns to the charger
ros2 launch kobuki navigation_sim.launch.py

# Terminal 3: the example
ros2 launch bt_examples bumpandgo_bt_example.launch.py
```

The launch file starts two nodes:

- `bumpandgo_bt` (executable `bumpandgo_bt_example`), with the topic `/scan` remapped to
  `/scan_raw`, where the Kobuki publishes its laser.
- `battery_simulator`, with `drain_time` = 120 s.

Launch arguments (`ros2 launch bt_examples bumpandgo_bt_example.launch.py --show-args`):

| Argument | Default | Meaning |
| --- | --- | --- |
| `use_sim_time` | `true` | Use the simulation clock (`false` with the real robot) |
| `charger_x` | `0.0` | X coordinate of the charger, in the `map` frame |
| `charger_y` | `0.0` | Y coordinate of the charger, in the `map` frame |

`charger_x` and `charger_y` are ROS 2 parameters of type double: write them with a decimal
point (`charger_x:=1.0`, not `charger_x:=1`).

### Tree (`config/bumpandgo_tree.xml`)

```text
ReactiveFallback (MainLoop)
├─ Sequence (BatteryManagement)
│  ├─ IsBatteryLow (threshold=0.10)
│  └─ ReturnToCharger (charger_x={charger_x}, charger_y={charger_y})
└─ ReactiveFallback (BumpAndGoLoop)
   ├─ Sequence (ObstacleRecovery)
   │  ├─ IsObstacleNear (threshold=0.5, obstacle_distance -> {obstacle_dist})
   │  └─ Sequence (RecoveryManeuver)
   │     ├─ BackUp (obstacle_distance <- {obstacle_dist}, base_distance=0.3)
   │     └─ Spin (obstacle_distance <- {obstacle_dist}, base_angle=1.57)
   └─ MoveForward (speed=0.3)
```

- The root is a `ReactiveFallback`, so `IsBatteryLow` is evaluated at every tick: if the
  battery runs low during a recovery maneuver, the maneuver is halted and `ReturnToCharger`
  takes over.
- Inside `BumpAndGoLoop`, the obstacle branch has priority. If there is no obstacle,
  `IsObstacleNear` fails, the sequence fails, and `MoveForward` runs.

The main program ticks the tree at 10 Hz until it returns `FAILURE` or is stopped with
Ctrl+C. `MoveForward` always succeeds, so in practice it runs until it is stopped.

### Communication through the blackboard

1. **Global mission data**: the main program reads the parameters `charger_x` and
   `charger_y` and writes them to the blackboard entries of the same name.
   `ReturnToCharger` reads them through its input ports every time it starts.
2. **Direct connection between nodes**: `IsObstacleNear` writes the minimum laser distance
   through its output port `obstacle_distance` to the entry `{obstacle_dist}`; `BackUp` and
   `Spin` read it through their input ports `obstacle_distance`.
3. **Parameters with defaults**: `threshold`, `base_distance`, `base_angle` and `speed` are
   input ports with default values, set in the XML.

### Nodes

| ID (class) | Type | Ports | Behavior |
| --- | --- | --- | --- |
| `IsBatteryLow` (`IsBatteryLowCondition`) | Condition | in `threshold` (0.10) | Subscribes to `battery_state` (`sensor_msgs/msg/BatteryState`). SUCCESS if `percentage` (0.0-1.0) < `threshold`; FAILURE if not, or if no message has arrived |
| `ReturnToCharger` (`ReturnToChargerAction`) | StatefulAction | in `charger_x`, `charger_y` (0.0) | Waits for Nav2 and sends a goal to the charger (`map` frame, 120 s timeout) with `NavigationClient` (`navigate_to_pose`). On arrival, publishes `true` on `/robot_in_charger` (`std_msgs/msg/Bool`) and returns SUCCESS. `onHalted()` cancels the goal |
| `IsObstacleNear` (`IsObstacleNearCondition`) | Condition | in `threshold` (0.5); out `obstacle_distance` | Subscribes to `scan` (`sensor_msgs/msg/LaserScan`). Writes the minimum finite range; SUCCESS if it is < `threshold`. FAILURE if no scan has arrived |
| `BackUp` (`BackUpAction`) | StatefulAction | in `obstacle_distance`, `base_distance` (0.3) | Backs up `max(base_distance, obstacle_distance + 0.2)` m at 0.2 m/s on `cmd_vel` (`geometry_msgs/msg/Twist`) |
| `Spin` (`SpinAction`) | StatefulAction | in `obstacle_distance`, `base_angle` (1.57) | Turns at 0.5 rad/s: 180 degrees if `obstacle_distance` < 0.3 m, otherwise `base_angle` |
| `MoveForward` (`MoveForwardAction`) | SyncAction | in `speed` (0.3) | Publishes `speed` (m/s) on `cmd_vel` and returns SUCCESS |

`BackUp` and `Spin` are timed (distance / speed, angle / angular speed) with the node's
clock, and publish zero velocity when they finish or are halted.

### Battery simulator

`battery_simulator` publishes `/battery_state` (`sensor_msgs/msg/BatteryState`) at 10 Hz.
The charge goes from 100% to 0% in `drain_time` seconds (parameter, default 120). A `true`
message on `/robot_in_charger` sets it back to 100%. With the launch file, the battery
drops below the 10% threshold about 108 s after starting.

## Drink order (interaction)

### Running it

```bash
# Terminal 1: simple_hri (the examples speak English)
ros2 launch simple_hri simple_hri.launch.py language:=en

# Terminal 2: the example (it has no launch arguments)
ros2 launch bt_examples drink_order_bt_example.launch.py
```

The launch file runs `drink_order_client_bt_example` (node name `drink_order_bt`), the
variant with `HRIClient` that the book shows. It waits up to 10 s for `simple_hri`
(`/stt_action`, `/tts_action`, `/extract_service` and `/yesno_service`) and exits if it is not
available. The other variant, with nodes that use the actions and the service directly, has
no launch file:

```bash
ros2 run bt_examples drink_order_bt_example
```

You need a microphone and speakers. The engines of `simple_hri` and their models are
described in its README.

### Tree

`config/drink_order_client_tree.xml` (`drink_order_tree.xml` is the same with `SayText`,
`ListenText` and `ExtractInfo`):

```text
Sequence (DrinkOrderClientSequence)
├─ SayTextClient (text="What would you like to drink?")
├─ ListenTextClient (recognized_text -> {order})
├─ ExtractInfoClient (interest="drink", full_text <- {order}, extracted_info -> {drink_order})
└─ SayTextClient (text="You said you want {drink_order}. Perfect.")
```

For example, if you say "I'd like a coffee with milk, please", `ExtractInfoClient` writes
the drink to `{drink_order}` and the robot says "You said you want coffee with milk.
Perfect." (the exact words depend on the language model). If any node fails (nobody speaks,
no drink found), the sequence fails and the program logs "Interaction failed".

`SayText` and `SayTextClient` expand `{key}` references inside the text with
`bt_examples::formatText()` (BehaviorTree.CPP does not do it inside a longer string), and
turn values separated by `;` into a list: `water;coffee` is said as "water and coffee".

### Nodes

In `simple_hri`, listening (`/stt_action`, `simple_hri_interfaces/action/Listen`) and
speaking (`/tts_action`, `simple_hri_interfaces/action/Say`) are actions; extracting
information (`/extract_service`, `simple_hri_interfaces/srv/Extract`) is a service that works
on a text and does not record audio. All the nodes are `StatefulActionNode`: `onStart()`
launches the operation, `onRunning()` checks whether it has finished, and `onHalted()`
cancels it (for a service, the late response is discarded).

| ID | Ports | Result |
| --- | --- | --- |
| `SayText` / `SayTextClient` | in `text`; `timeout` (Client only, s, 0 = no limit) | SUCCESS when the audio has finished; FAILURE if it fails (or times out) |
| `ListenText` / `ListenTextClient` | in `max_wait` (10 s for the person to start speaking); out `recognized_text` | SUCCESS with the text; FAILURE if nobody speaks or it fails |
| `ExtractInfo` / `ExtractInfoClient` | in `interest`, `full_text`; `timeout` (Client only, default 30 s); out `extracted_info` | SUCCESS with the values (several are separated by `;`); FAILURE if the answer is `NONE` (nothing of that category), it fails, or it times out (`ExtractInfo`: fixed 30 s) |

The nodes without `Client` use `rclcpp_action` clients (with `hri_client::ActionCall`, which
does not block) and an `rclcpp` service client; they wait 1 s for the server in `onStart()`
and fail if it is not available. The `*Client` nodes use the shared `HRIClient`, with the
same contract as `NavigationClient`.

When extracting several categories from the same sentence, use categories that do not
overlap: "food" also includes dessert, so ask for "main course" and "dessert".

## Other code in the library

- `AbortMission` (`AbortMissionAction`) is registered but no tree uses it: it logs an error
  and returns FAILURE.
- `register_bt_nodes()` also registers BehaviorTree.CPP's `RetryNode` decorator with the ID
  `RetryNode`; no tree uses it.
- `HasGoalCondition` (ports `goal_x`, `goal_y`) and `MoveTowardsGoalAction` (ports `goal_x`,
  `goal_y`, `goal_theta`; proportional control towards the goal from the `map` ->
  `base_link` transform) are compiled into the library but are not registered and no tree
  uses them. Their constructors take the ROS 2 node as an extra argument.

## Troubleshooting

The robot does not avoid obstacles (bump-and-go): if no scan arrives, `IsObstacleNear`
fails and the robot simply moves forward. Check the laser topic:

```bash
ros2 topic echo /scan_raw --once
```

The robot does not return to the charger: `ReturnToCharger` waits for Nav2
(`navigate_to_pose`). Check that it is running:

```bash
ros2 action list | grep navigate_to_pose
```

"HRI services not available. Exiting." or "TTS action (/tts_action) not available" (drink
order): `simple_hri` is not running or has not finished loading its models. Check it:

```bash
ros2 action list    # /stt_action, /tts_action
ros2 service list   # /extract_service, /yesno_service
```

Speech is not recognized: check the microphone and test `simple_hri` directly:

```bash
arecord -l
ros2 action send_goal /stt_action simple_hri_interfaces/action/Listen "{max_wait: 8.0}"
ros2 action send_goal /tts_action simple_hri_interfaces/action/Say "{text: 'Hello'}"
```

## Behavior trees and FSMs

Lab 5 compares this tree with an equivalent state machine: it would need states for moving
forward, backing up, spinning and going to the charger, a transition to the charger state
from every other state, and shared variables for the obstacle distance. State machines are
covered in Chapter 11, Lab 4, "Mission coordination with FSMs".
