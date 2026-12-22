# fsm_examples

Three progressive examples of finite state machines (FSMs) in ROS 2, plus a battery simulator:

| Executable | Pattern |
| --- | --- |
| `fsm_basic_example` | Example 1: FSM with a `switch-case` |
| `fsm_oop_example` | Example 2: object-oriented FSM, one class per state, with `on_entry`, `on_do` and `on_exit` |
| `fsm_orthogonal_example` | Example 3: two orthogonal regions (navigation and battery) running in the same control cycle |
| `battery_simulator` | Publishes a battery that drains over time, for Example 3 |

## Relation to the book

- Chapter 5 (Finite state machines) presents the theory: the phases of a state (`on_entry`,
  `on_do`, `on_exit`), the combinatorial explosion of states, and Harel's statecharts with
  orthogonal regions.
- Chapter 11 (Lab 4, Mission coordination with FSMs) shows the code of these examples in its
  section "Implementing an FSM in C++ for ROS 2": "Basic pattern: switch-case" (Example 1),
  "Object-oriented pattern" (Example 2) and "Orthogonal decomposition" (Example 3). The book's
  listings are simplified versions of the code in this package.

## Package structure

```text
fsm_examples/
├── include/fsm_examples/
│   ├── fsm_basic_example.hpp
│   ├── fsm_oop_example.hpp
│   └── fsm_orthogonal_example.hpp
├── src/
│   ├── battery_simulator.cpp
│   ├── fsm_basic_example.cpp
│   ├── fsm_oop_example.cpp
│   └── fsm_orthogonal_example.cpp
├── launch/
│   ├── fsm_basic_example.launch.py
│   ├── fsm_oop_example.launch.py
│   └── fsm_orthogonal_example.launch.py
├── CMakeLists.txt
└── package.xml
```

## Building

The package is part of the course repository, cloned in `~/ros2_ws/src/ASR-Software` (see the
repository's README). Use ROS 2 Jazzy (branch `main`) or ROS 2 Lyrical (branch `lyrical`):

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash   # or /opt/ros/lyrical/setup.bash
source .venv/bin/activate
python3 -m colcon build --symlink-install --packages-select fsm_examples
source install/setup.bash
```

## Common behavior

The three FSM examples control the same simple robot:

- It subscribes to `/scan` (`sensor_msgs/msg/LaserScan`) and keeps the minimum of all the
  ranges (10.0 m until a scan arrives).
- It publishes velocity commands on `/cmd_vel` (`geometry_msgs/msg/Twist`).
- The sensor callbacks only store data; the decisions are taken in `control_cycle()`, called by
  a timer every 100 ms (10 Hz).
- It starts in `IDLE`. There is no real start button: a second node in the same process
  simulates pressing it 5 seconds after start-up (log `Simulating START button press...`).
- An obstacle is anything closer than 0.5 m. The robot moves forward at 0.3 m/s, stops when it
  detects an obstacle, and moves again when the obstacle is farther than 0.5 m and at least
  2 seconds have passed since it stopped.

## Example 1: `fsm_basic_example`

States (`enum class State`) and transitions, in `BasicFSMRobot::control_cycle()`:

| State | Action (every cycle) | Transition |
| --- | --- | --- |
| `IDLE` | velocity 0 | start pressed → `MOVING` |
| `MOVING` | 0.3 m/s forward | distance < 0.5 m → `OBSTACLE_DETECTED` |
| `OBSTACLE_DETECTED` | velocity 0 | always (next cycle) → `STOPPED` |
| `STOPPED` | velocity 0 | distance > 0.5 m and more than 2 s stopped → `MOVING` |

The actions of a state are repeated in every cycle, and there is no `on_entry`/`on_exit`: for
example, the time at which the robot stopped is stored in the `OBSTACLE_DETECTED` case.

## Example 2: `fsm_oop_example`

The same behavior with three states (`IDLE`, `MOVING`, `STOPPED`), each one a class derived from
`State` with `on_entry()`, `on_do()`, `on_exit()` and `check_transitions()`. `StateMachine::step()`
runs `on_do()` of the current state, then `check_transitions()`; if it returns a new state, it
logs `Transition: A -> B`, runs `on_exit()` of the old state and `on_entry()` of the new one.

| State | `on_entry` | `on_do` | `on_exit` | Transition |
| --- | --- | --- | --- | --- |
| `IDLE` | velocity 0 | nothing | log | start pressed → `MOVING` |
| `MOVING` | log | 0.3 m/s forward | velocity 0 | distance < 0.5 m → `STOPPED` |
| `STOPPED` | stores the entry time, velocity 0 | velocity 0 | log | distance > 0.5 m and more than 2 s since entry → `MOVING` |

Each state logs when it is entered and exited (`[MOVING] Entering state - Starting movement`,
`[MOVING] Exiting state - Starting to brake`...): compare these logs with those of Example 1.

## Example 3: `fsm_orthogonal_example`

Two independent FSMs (orthogonal regions), each a `GenericStateMachine<T>`:

- Region `NAVIGATION` (`NavState`): `NAV:IDLE`, `NAV:MOVING`, `NAV:STOPPED`, with the same
  transitions as Example 2.
- Region `BATTERY` (`BatteryState`): `BAT:OK`, `BAT:LOW`, `BAT:CRITICAL`. It reads
  `/battery_state` (`sensor_msgs/msg/BatteryState`; `percentage` from 0 to 1). Until a message
  arrives, the battery is at 100%.

| Battery state | Maximum speed | Transitions |
| --- | --- | --- |
| `BAT:OK` | 0.3 m/s | battery < 30% → `BAT:LOW` |
| `BAT:LOW` | 0.15 m/s | battery > 30% → `BAT:OK`; battery < 10% → `BAT:CRITICAL` |
| `BAT:CRITICAL` | 0 m/s | battery > 15% → `BAT:LOW` |

The regions do not know each other's state. They coordinate through a shared variable,
`top_speed_`: the battery region sets it, and `NAV:MOVING` publishes `top_speed_` as its forward
velocity. In `control_cycle()`, `battery_fsm_->step()` runs before `nav_fsm_->step()`, so the
limit is updated before the velocity is published. When the battery is critical, the navigation
region stays in `NAV:MOVING` but publishes 0 m/s.

Transitions are logged with the region name (`[BATTERY] Transition: BAT:OK -> BAT:LOW`), and
every 3 seconds the node logs the combined state:

```text
Combined state: [NAV:MOVING] + [BAT:LOW] | Battery: 25.0% | Obstacle: 10.00m
```

Three navigation states and three battery states give 3 + 3 = 6 states, instead of the
3 × 3 = 9 combined states of a flat FSM.

## Battery simulator: `battery_simulator`

- Publishes `/battery_state` (`sensor_msgs/msg/BatteryState`) at 10 Hz, starting at 100% and
  draining linearly to 0%, where it stays. It does not recharge.
- Parameter `drain_time` (double, seconds from 100% to 0%; default 60.0), read at start-up.
- Logs the level every 10%, a warning around 20%, an error around 10%, and a fatal message in
  every cycle once the battery is depleted. These messages are the simulator's own: the
  thresholds of the battery FSM are those of the table above.

With the default 60 s, the FSM goes to `BAT:LOW` about 42 s after start-up and to
`BAT:CRITICAL` about 54 s after start-up.

## Running the examples

### With `ros2 run` (no simulator)

The executables use the topics `/scan`, `/cmd_vel` and `/battery_state`, and the system clock:

```bash
ros2 run fsm_examples fsm_basic_example
ros2 run fsm_examples fsm_oop_example
```

Example 3 needs the battery simulator in another terminal:

```bash
# Terminal 1
ros2 run fsm_examples battery_simulator --ros-args -p drain_time:=30.0
# Terminal 2
ros2 run fsm_examples fsm_orthogonal_example
```

To test the obstacle transitions, publish laser scans by hand once the robot is in `MOVING`:

```bash
ros2 topic pub --once /scan sensor_msgs/msg/LaserScan "{ranges: [0.3]}"   # obstacle: stops
ros2 topic pub --once /scan sensor_msgs/msg/LaserScan "{ranges: [2.0]}"   # clear: moves after 2 s
```

### With the launch files (Kobuki simulator)

The launch files run each example with its topics as arguments. Their default values are those
of the course's Kobuki simulator (`ros2 launch kobuki simulation.launch.py`):

| Argument | Default | Launch files |
| --- | --- | --- |
| `cmd_vel_topic` | `/cmd_vel` | all |
| `scan_topic` | `/scan_raw` | all |
| `use_sim_time` | `true` | all |
| `battery_topic` | `/battery_state` | `fsm_orthogonal_example.launch.py` |
| `drain_time` | `60.0` | `fsm_orthogonal_example.launch.py` |

`fsm_orthogonal_example.launch.py` also starts `battery_simulator`, publishing on
`battery_topic` with the given `drain_time`.

```bash
# Terminal 1
ros2 launch kobuki simulation.launch.py
# Terminal 2 (one of them)
ros2 launch fsm_examples fsm_basic_example.launch.py
ros2 launch fsm_examples fsm_oop_example.launch.py
ros2 launch fsm_examples fsm_orthogonal_example.launch.py drain_time:=120.0
```

To list the arguments of a launch file:

```bash
ros2 launch fsm_examples fsm_orthogonal_example.launch.py --show-args
```

Without a simulator, nothing publishes `/clock`: launch with `use_sim_time:=false`, or the node's
time does not advance and the robot never leaves `STOPPED`. For example, to use the hand-written
scans of the previous section:

```bash
ros2 launch fsm_examples fsm_oop_example.launch.py scan_topic:=/scan use_sim_time:=false
```

For another robot, give its topics as arguments, for example
`cmd_vel_topic:=/my_robot/cmd_vel scan_topic:=/my_robot/scan`.

### With the TurtleBot 4

Each launch file has a version for the TurtleBot 4 (`_tb4`), which gives the arguments the
robot's topics: `cmd_vel_topic:=/cmd_vel_unstamped` (the robot's `/cmd_vel` is
`TwistStamped`) and `scan_topic:=/scan`; the orthogonal one also moves its simulated
battery to `/battery_state_sim`, because the robot publishes its own `/battery_state`.
Start the simulator and undock the robot first (see the main
[README](../../README.md#turtlebot-4)):

```bash
ros2 launch fsm_examples fsm_basic_example_tb4.launch.py
ros2 launch fsm_examples fsm_oop_example_tb4.launch.py
ros2 launch fsm_examples fsm_orthogonal_example_tb4.launch.py drain_time:=120.0
```
