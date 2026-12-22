# FSM Examples - Finite State Machine Examples for ASR

This package contains progressive examples of FSM (Finite State Machine) implementations in ROS 2, designed to complement **Chapter 7** of the ASR book and **Lab 4**.

> **📌 Important note**: The code of these examples is aligned with the code snippets that appear in the book (Chapter 7 and Lab 4). The patterns, comments and structure follow exactly those presented in the theory material, to make it easier to follow in class:
> - **Example 1** (switch-case): Lab 4, section 4.2.1 (Basic pattern: switch-case)
> - **Example 2** (OOP): Lab 4, section 4.2.2 (Object-oriented pattern)
> - **Example 3** (orthogonal): Chapter 7, section 7.5 (Orthogonal decomposition)

## � Quick Start

```bash
# Build
cd ~/UNI/docencia/repos/ASR/asr_ws
colcon build --packages-select fsm_examples
source install/setup.bash

# Run with launch files (includes configurable remappings)
ros2 launch fsm_examples fsm_oop_example.launch.py

# See the available arguments
ros2 launch fsm_examples fsm_oop_example.launch.py --show-args
```

**📖 For more information about launch files and remappings**: See [QUICK_REFERENCE.md](QUICK_REFERENCE.md)

---

## �📚 Relation to the theory material

Each example illustrates specific concepts from Chapter 7:

- **Example 1**: Section "Basic pattern: switch-case"
- **Example 2**: Section "Object-oriented pattern (recommended)"
- **Example 3**: Sections "The concurrency problem" and "Statecharts"

## 🎯 Teaching goal

Show the **architectural evolution** from a simple FSM to a robust implementation with orthogonal decomposition, so that students understand:

1. The difference between working code and maintainable code
2. The importance of the lifecycle (on_entry/on_do/on_exit)
3. How to avoid the combinatorial explosion of states

---

## 📦 Package contents

### Code structure

The package follows C++ and ROS 2 best practices, separating headers from implementations:

```
fsm_examples/
├── include/fsm_examples/     # Headers (.hpp)
│   ├── fsm_basic_example.hpp
│   ├── fsm_oop_example.hpp
│   └── fsm_orthogonal_example.hpp
├── src/                      # Implementations (.cpp)
│   ├── fsm_basic_example.cpp
│   ├── fsm_oop_example.cpp
│   └── fsm_orthogonal_example.cpp
├── launch/                   # Launch files (optional)
├── CMakeLists.txt
├── package.xml
└── README.md
```

This organization allows:
- **Reuse**: The classes can be included in other packages
- **Clarity**: Interface (`.hpp`) separate from implementation (`.cpp`)
- **Modular builds**: Changes in the implementation do not require rebuilding dependents

### Example 1: `fsm_basic_example`
**Pattern**: Simple switch-case

**Behavior**: Robot that moves forward and stops at obstacles

**States**:
- `IDLE`: At rest, waiting for an order
- `MOVING`: Moving forward
- `OBSTACLE_DETECTED`: Transient, when an obstacle is detected
- `STOPPED`: Stopped for safety

**Advantages**:
- ✅ Easy to understand
- ✅ Direct implementation

**Limitations**:
- ❌ Actions run repeatedly on every cycle
- ❌ No separate on_entry/on_exit
- ❌ Hard to scale

**Run**:
```bash
ros2 run fsm_examples fsm_basic_example
```

---

### Example 2: `fsm_oop_example`
**Pattern**: Object-oriented with a full lifecycle

**Behavior**: The same robot, but with a robust architecture

**States**: The same as in Example 1, but implemented as classes

**Advantages**:
- ✅ on_entry runs ONCE when entering
- ✅ on_exit runs ONCE when leaving (safe cleanup)
- ✅ Each state encapsulates its logic
- ✅ Easy to maintain and extend

**Key architectural principle**:
```cpp
// Sensor callbacks: ONLY update memory (DO NOT make decisions)
void laser_callback(...) {
  min_distance_ = ...;  // Just store the data
}

// Control timer: decisions are made HERE
void control_cycle() {
  fsm_->step();  // The FSM decides using the updated memory
}
```

**Run**:
```bash
ros2 run fsm_examples fsm_oop_example
```

---

### Example 3: `fsm_orthogonal_example`
**Pattern**: Orthogonal decomposition (Harel's Statecharts)

**Behavior**: Robot that navigates AND monitors its battery at the same time

**Architecture**:
- **Region 1 - NavigationFSM**: IDLE, MOVING, STOPPED
- **Region 2 - BatteryFSM**: OK, LOW, CRITICAL

**Problem it solves**:
Without orthogonality (flat FSM):
```
3 navigation states × 3 battery states = 9 combined states
Add lights (ON/OFF) → 18 states
Add mode (MANUAL/AUTO) → 36 states 🤯
```

With orthogonality (Statecharts):
```
3 + 3 + 2 + 2 = 10 independent states
Linear instead of exponential complexity ✅
```

**Key implementation**:
```cpp
void control_cycle() {
  nav_fsm_->step();      // Region 1
  battery_fsm_->step();  // Region 2
}
// Both FSMs active at the same time in every cycle
```

**Run with the battery simulator** (recommended):
```bash
# Default drain (60 seconds)
ros2 launch fsm_examples fsm_orthogonal_example.launch.py

# Fast drain for demos (10 seconds)
ros2 launch fsm_examples fsm_orthogonal_example.launch.py drain_time:=10.0

# Very slow drain (300 seconds = 5 minutes)
ros2 launch fsm_examples fsm_orthogonal_example.launch.py drain_time:=300.0
```

**Run manually** (without the launch file):
```bash
# Terminal 1: Battery simulator
ros2 run fsm_examples battery_simulator --ros-args -p drain_time:=30.0

# Terminal 2: Orthogonal FSM
ros2 run fsm_examples fsm_orthogonal_example
```

---

### Utility: `battery_simulator`
**Purpose**: Simulate battery drain for the FSM examples

**Parameters**:
- `drain_time` (double): Seconds to drain from 100% to 0% (default: 60.0)

**Published topic**:
- `/battery_state` (sensor_msgs/BatteryState): Battery state with gradual drain

**Features**:
- ✅ Publishes at 10 Hz
- ✅ Logs every 10% change
- ⚠️ Warning at 20% (LOW)
- 🔴 Error at 10% (CRITICAL)
- 💀 Fatal at 0% (DEPLETED)

**Run standalone**:
```bash
ros2 run fsm_examples battery_simulator --ros-args -p drain_time:=20.0
```

**Observe**: The robot is always in a navigation state AND a battery state at the same time. The battery can reach CRITICAL and force the robot to stop regardless of the navigation state.

---

## 🛠️ Building

### Prerequisites
```bash
# Make sure ROS 2 is installed (Humble, Iron or Rolling)
# and the workspace is set up
```

### Build the package
```bash
cd ~/UNI/docencia/repos/ASR/asr_ws
colcon build --packages-select fsm_examples
source install/setup.bash
```

### Check the build
```bash
ros2 pkg list | grep fsm_examples
# Should show: fsm_examples
```

---

## 🚀 Use in class

### Option 1: Run directly (Simple)
```bash
ros2 run fsm_examples fsm_basic_example
ros2 run fsm_examples fsm_oop_example
ros2 run fsm_examples fsm_orthogonal_example
```

`fsm_orthogonal_example` reads the battery from `/battery_state`: for it to change, also launch
`ros2 run fsm_examples battery_simulator` (or use the launch file, which launches it).

### Option 2: Use launch files with remappings (Recommended)

The launch files include **configurable remappings** to adapt the examples to different robots:

#### Launch a single example with custom remappings:
```bash
# Basic example with custom topics
ros2 launch fsm_examples fsm_basic_example.launch.py \
  cmd_vel_topic:=/robot/cmd_vel \
  scan_topic:=/robot/scan

# OOP example with TurtleBot3 in Gazebo
ros2 launch fsm_examples fsm_oop_example.launch.py \
  use_sim_time:=true

# Orthogonal example with all the remappings
ros2 launch fsm_examples fsm_orthogonal_example.launch.py \
  cmd_vel_topic:=/mobile_base/commands/velocity \
  scan_topic:=/base_scan \
  battery_topic:=/sensors/battery \
  use_sim_time:=true
```

#### Launch with the unified launcher:
```bash
# Launches the OOP example by default
ros2 launch fsm_examples demo.launch.py

# Select a specific example
ros2 launch fsm_examples demo.launch.py example:=basic
ros2 launch fsm_examples demo.launch.py example:=orthogonal

# With remappings for a specific robot
ros2 launch fsm_examples demo.launch.py \
  example:=oop \
  cmd_vel_topic:=/tb3/cmd_vel \
  scan_topic:=/tb3/scan
```

### Using remappings: why do they matter?

Remappings let you **adapt the code to different robots without modifying it**. Each robot may have different topic names:

| Robot | cmd_vel | scan | Use |
|-------|---------|------|-----|
| **TurtleBot3** | `/cmd_vel` | `/scan` | Gazebo simulation |
| **Kobuki** | `/mobile_base/commands/velocity` | `/base_scan` | Real robot |
| **Custom** | `/robot/cmd_vel` | `/robot/lidar` | Your robot |

**Teaching advantage**: Students see how ROS 2 abstracts the hardware/software communication.

**Practical example**:
```bash
# Same FSM code, different robots
ros2 launch fsm_examples fsm_oop_example.launch.py  # TurtleBot3 by default

ros2 launch fsm_examples fsm_oop_example.launch.py \
  cmd_vel_topic:=/mobile_base/commands/velocity \
  scan_topic:=/base_scan  # Kobuki

ros2 launch fsm_examples fsm_oop_example.launch.py \
  cmd_vel_topic:=/robot1/cmd_vel \
  scan_topic:=/robot1/scan  # Multi-robot
```

### Recommended presentation order

1. **Example 1**: Show the basic implementation and its limitations
   - Run it and observe how the actions repeat
   - Discuss: "What if we want to start a timer when entering?"

2. **Example 2**: Show the robust architecture
   - Compare logs: on_entry runs ONCE
   - Highlight the cleanup in on_exit (critical for safety)

3. **Example 3**: Show orthogonal decomposition
   - Compute with the students: 3×3 vs 3+3
   - Hypothetically add more dimensions (lights, modes...)
   - Observe how a CRITICAL battery stops the robot

### Interactive demonstrations

**Sensor simulation**:
```bash
# Terminal 1: Run the example with the launcher (includes remappings)
ros2 launch fsm_examples fsm_oop_example.launch.py

# Terminal 2: Publish simulated laser data
ros2 topic pub /scan sensor_msgs/msg/LaserScan "{ranges: [0.3]}" --once
# Should cause a transition to STOPPED

ros2 topic pub /scan sensor_msgs/msg/LaserScan "{ranges: [2.0]}" --once
# After 2 seconds, goes back to MOVING
```

**State visualization** (Example 3):
```bash
# The logs show the combined state every 3 seconds:
# Combined state: [NAV:MOVING] + [BAT:LOW] | Battery: 25.0% | Obstacle: 1.50m
```

---

## 🎓 Questions for discussion in class

1. **Example 1 vs 2**: Why is it important that on_entry runs only once?
   - Answer: Starting timers, opening resources, setting parameters

2. **Example 2**: What would happen if we did not run on_exit before changing states?
   - Answer: Motors could be left running, resources not released, inconsistent state

3. **Example 3**: If we add a lights system (ON/OFF), how many states do we have?
   - Without orthogonality: 9 × 2 = 18
   - With orthogonality: 6 + 2 = 8

4. **Architecture**: Why do sensor callbacks only update variables?
   - Answer: Separation of concerns, node reactivity, centralized decisions

---

## 📖 Relation to Lab 4

These examples are **preparation** for Lab 4 (Navigation with Nav2 and patrolling with an FSM), where:

- The patrolling FSM will be similar to **Example 2** (OOP pattern)
- Nav2 will act as a **capability** (not as a state)
- Patrolling is the **task** (orchestrated by the FSM)

**Key difference with the lab**:
- Here: States execute simple actions (publish velocity)
- Lab 4: States invoke external capabilities (send a goal to Nav2)

---

## 🐛 Troubleshooting

### Error: `No executable found`
```bash
# Rebuild and source
cd ~/UNI/docencia/repos/ASR/asr_ws
colcon build --packages-select fsm_examples
source install/setup.bash
```

### Warning: `[WARN] No laser data received`
This is normal if no simulator is running. The examples work without real sensors:
- Examples 1 and 2: Simulate obstacle detection with a fixed value
- Example 3: Simulates the battery with a gradual discharge

### To use with a real simulator:
```bash
# Terminal 1: Simulator (example with Gazebo)
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Terminal 2: Example
ros2 run fsm_examples fsm_oop_example
```

---

## 📝 Suggested modifications for exercises

### Exercise 1: Add a new state
Modify `fsm_oop_example.cpp` to add a `REVERSING` state that backs up from an obstacle before stopping.

### Exercise 2: Implement a hierarchy
Create an `OPERATIONAL` superstate that contains `MOVING` and `STOPPED`, with a global transition to `IDLE` when a stop button is pressed.

### Exercise 3: Add a third orthogonal region
In `fsm_orthogonal_example.cpp`, add a `LightsFSM` with `ON`/`OFF` states that blink when the battery is LOW.

---

## 📚 References and Additional Documentation

### Package documentation
- **[QUICK_REFERENCE.md](QUICK_REFERENCE.md)** - Quick reference for launch files and remappings 🚀
- **[GUIA_PROFESOR.md](GUIA_PROFESOR.md)** - Teaching guide with class timing
- **[EJEMPLOS_USO.md](EJEMPLOS_USO.md)** - Detailed use cases with Gazebo and multiple robots
- **[ALINEACION_LIBRO.md](ALINEACION_LIBRO.md)** - Exact correspondence with the book chapters
- **[ARQUITECTURA_CODIGO.md](ARQUITECTURA_CODIGO.md)** - Explanation of the headers/implementation split

### Theory material
- **ASR book**: Chapter 7 - Behavior generation I: finite state machines
- **Lab 4**: Navigation with Nav2 and patrolling with an FSM
- **Harel, D. (1987)**: "Statecharts: A visual formalism for complex systems"

---

## 👨‍🏫 For the instructor

### Complementary material

These examples can be complemented with:

1. **State diagrams**: Draw the FSM on the board while running the code
2. **Side-by-side comparison**: Show the logs of Example 1 vs 2 side by side
3. **Complexity calculation**: Have the students compute the combined states

### Recommended timing

- Example 1: 10-15 minutes (introduction)
- Example 2: 20-25 minutes (key concept)
- Example 3: 15-20 minutes (advanced)

**Total**: ~50 minutes of hands-on session

---

## 📧 Contact

For questions about these examples, contact the ASR teaching team.
