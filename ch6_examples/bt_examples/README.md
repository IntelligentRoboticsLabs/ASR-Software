# BT Examples - Behavior Tree examples for ASR

This package contains progressive examples of Behavior Tree implementation in ROS 2, designed to complement **Chapter 8** of the ASR book and **Lab 5**.

> **📌 Important note**: The code in these examples is aligned with the code snippets that appear in the book (Chapter 8 and Lab 5). The patterns, comments, and structure follow exactly those presented in the theoretical material, to make them easy to follow in class:
> - **Bump-and-Go**: Lab 5, sections 5.3.6 and 5.3.7 (Complete example with ports and blackboard)
> - **Drink Order**: Basic HRI example with TTS and STT using simple_hri

## � Prerequisites

This package requires:
- **BehaviorTree.CPP** (v4): installed with `rosdep` (`ros-jazzy-behaviortree-cpp`)
- **simple_hri** - Listening and speaking (actions), extracting information (service)

The installation (rosdep, `vcs import < thirdparty.repos`, Python virtual environment) is
described in the [repository README](../../README.md). To build only this package and what
it needs:

```bash
cd ~/asr_ws
python3 -m colcon build --symlink-install --packages-up-to bt_examples
source install/setup.bash
```

## 🚀 Quick Start

### Bump-and-Go (Reactive navigation with obstacles)

```bash
# Run with the launch file
ros2 launch bt_examples bumpandgo_bt_example.launch.py

# Show the available arguments
ros2 launch bt_examples bumpandgo_bt_example.launch.py --show-args
```

### Drink Order (Basic HRI interaction)

```bash
# Make sure simple_hri is running (listen/speak actions and services)
ros2 launch simple_hri simple_hri.launch.py language:=en

# In another terminal, run the example
ros2 launch bt_examples drink_order_bt_example.launch.py
```

---

## 📚 Relation to the theoretical material

This example illustrates specific concepts from Chapter 8:

- **Blackboard and ports**: Communication between nodes without direct coupling
- **Control nodes**: Fallback, Sequence, Retry, Timeout
- **Action nodes**: StatefulActionNode with the onStart/onRunning/onHalted lifecycle
- **Condition nodes**: ConditionNode to check preconditions
- **Three communication patterns**: global data, direct connection between nodes, configurable parameters

## 🎯 Teaching goal

Show a **complete Behavior Tree** that combines:

1. Reactive navigation towards a goal
2. Obstacle detection with sensors
3. Automatic recovery (backup + spin)
4. Use of ports for explicit communication between nodes
5. Configurable parameters with default values

---

## 📦 Package contents

### Code structure

```
bt_examples/
├── include/bt_examples/         # Headers of the custom nodes
│   ├── is_obstacle_near_condition.hpp    # Condition: detects obstacles
│   ├── has_goal_condition.hpp            # Condition: checks the goal
│   ├── backup_action.hpp                 # Action: back up
│   ├── spin_action.hpp                   # Action: spin
│   ├── move_towards_goal_action.hpp      # Action: navigate
│   ├── abort_mission_action.hpp          # Action: abort the mission
│   ├── say_text_action.hpp               # Action: TTS (HRI)
│   └── listen_text_action.hpp            # Action: ASR (HRI)
├── src/
│   ├── bumpandgo_bt_example.cpp          # Bump-and-go main program
│   └── drink_order_bt_example.cpp        # HRI main program
├── config/
│   ├── bumpandgo_tree.xml                # Bump-and-go tree definition
│   └── drink_order_tree.xml              # HRI tree definition
└── launch/
    ├── bumpandgo_bt_example.launch.py    # Bump-and-go launch file
    └── drink_order_bt_example.launch.py  # HRI launch file
```

### Example: Bump-and-Go

**File**: `bumpandgo_bt_example.cpp`

**Description**: Complete bump-and-go implementation using Behavior Trees. The robot navigates towards a goal while monitoring obstacles. If it detects a nearby obstacle, it performs a recovery maneuver (back up + spin) before retrying the navigation.

**Tree architecture**:
```
Fallback (SafetyPriority)
├─ Sequence (ObstacleRecovery)
│  ├─ IsObstacleNear (threshold=0.5) → {obstacle_dist}
│  └─ Sequence (RecoveryManeuver)
│     ├─ BackUp (← {obstacle_dist})
│     └─ Spin (← {obstacle_dist})
├─ Retry(3)
│  └─ Sequence (Navigation)
│     ├─ HasGoal
│     └─ Timeout(120s)
│        └─ MoveTowardsGoal
└─ AbortMission
```

**Communication patterns through the blackboard**:

1. **Global mission data**: 
   - The main program sets `goal_x`, `goal_y`, `goal_theta` in the global blackboard
   - `MoveTowardsGoal` reads these values to navigate

2. **Direct connection between nodes**:
   - `IsObstacleNear` writes `obstacle_distance` (OutputPort)
   - `BackUp` and `Spin` read `obstacle_distance` (InputPort)
   - Explicit communication: the distance flows from the sensor to the actuators

3. **Configurable parameters**:
   - `threshold=0.5`: distance to consider an obstacle nearby
   - `base_distance=0.3`: minimum backup distance
   - `base_angle=1.57`: base spin angle (90°)

**Running it**:
```bash
ros2 launch bt_examples bumpandgo_bt_example.launch.py
```

**Observable behavior**:
- The robot moves towards the goal (5, 3) on the map
- If it detects an obstacle closer than 0.5m:
  - It backs up in proportion to the distance
  - It spins 180° if the obstacle is < 0.3m, otherwise 90°
  - It retries the navigation
- If it fails 3 times, it aborts the mission

---

### Example: Drink Order (Basic HRI)

**File**: `drink_order_bt_example.cpp`

**Description**: Simple human-robot interaction example using Behavior Trees with TTS (Text-To-Speech) and STT (Speech-To-Text) capabilities. The robot asks the person what they would like to drink, listens to the answer, and repeats what it understood.

**Tree architecture**:
```
Sequence (DrinkOrderSequence)
├─ SayText (text="What would you like to drink?")
├─ ListenText → {full_text}
├─ ExtractInfo (interest="drink", full_text={full_text}) → {drink_order}
└─ SayText (text="You said you want {drink_order}. Perfect.")
```

**Communication through the blackboard**:
- The texts and the interest are defined directly in the XML so that they are easy to modify
- The first `SayText` says the text specified in the XML
- `ListenText` writes the full recognized text to `full_text` (OutputPort)
- `ExtractInfo` reads the interest ("drink") and `full_text`, and extracts the relevant information, writing it to `drink_order` (InputPorts → OutputPort)
- The second `SayText` uses a template with `{drink_order}`, which is automatically replaced with the value from the blackboard

**Running it**:
```bash
# Terminal 1: launch simple_hri (all local and free, in English)
ros2 launch simple_hri simple_hri.launch.py language:=en

# Terminal 2: run the example (variant with HRIClient)
ros2 launch bt_examples drink_order_bt_example.launch.py
# or the variant with the nodes that use the actions/services directly
ros2 run bt_examples drink_order_bt_example
```

**Observable behavior**:
1. The robot says: "What would you like to drink?"
2. The robot turns on the microphone and waits for you to speak
3. You say, for example: "I'd like a coffee with milk, please"
4. The system extracts the relevant information: "coffee with milk"
5. The robot answers: "You said you want coffee with milk. Perfect."

**Custom HRI nodes**:

In `simple_hri`, listening and speaking are **actions** (they take seconds, provide
*feedback*, can be canceled, and speaking ends when the audio has actually finished);
extracting information is a **service** (a query about the listened text). There are two
variants of each node:

- `SayText`, `ListenText`, `ExtractInfo`: use the action or the service directly
  (`ActionCall` from `hri_client` tracks the goal without blocking).
- `SayTextClient`, `ListenTextClient`, `ExtractInfoClient`: use `HRIClient`, shared
  through the blackboard (`hri_client`). Same contract as `NavigationClient`.

In both, `onStart()` launches the operation, `onRunning()` checks whether it has finished,
and `onHalted()` **cancels** it (the robot stops speaking or recording if the tree
interrupts the branch, e.g., with a `Timeout`).

#### SayText / SayTextClient (Action)
- **Input ports**: `text` (string, supports `{variable}` templates); `timeout`
  (Client variant only, seconds, `0` = no limit)
- **Interface**: `/tts_action` action (`simple_hri_interfaces/action/Say`)
- **Result**: SUCCESS when the audio ends; FAILURE if it fails or times out

#### ListenText / ListenTextClient (Action)
- **Input port**: `max_wait` (double, default 10) - seconds for the person to
  **start** speaking (applied by the server)
- **Output port**: `recognized_text` (string) - transcribed text
- **Interface**: `/stt_action` action (`simple_hri_interfaces/action/Listen`)
- **Result**: SUCCESS with the text; FAILURE if nobody speaks (timeout) or it fails

#### ExtractInfo / ExtractInfoClient (Action)
- **Input ports**: `interest` (string, category: "drink", "name"...) and
  `full_text` (string, text from ListenText); `timeout` (Client only, default 30 s)
- **Output port**: `extracted_info` (string) - values separated by `;`
  (`formatText` turns them into "water and coffee" when saying them)
- **Interface**: `/extract_service` service (`simple_hri_interfaces/srv/Extract`). It
  does not record audio: it works on the text
- **Result**: SUCCESS with the information; FAILURE if there is nothing of that category
  (`NONE`), it fails, or it times out

**Why use ExtractInfo:**
In a real conversation, the user does not just say "water", but sentences such as:
- "I'd like a coffee with milk, please"
- "I would like to have a green tea"
- "Well, I don't know, maybe sparkling water"

ExtractInfo processes these complex sentences and extracts only the relevant information according to the specified **interest** (in this case "drink"), making the interaction more natural and robust.

**Additional requirements**:
- `simple_hri` package installed and running
- Working microphone and speakers
- With `backend:=local` (the default), no key is needed: the models are downloaded
  the first time. With `backend:=cloud`, `OPENAI_API_KEY` and `GOOGLE_APPLICATION_CREDENTIALS`
- Categories that **do not overlap** when extracting several from the same sentence: "food"
  also includes dessert; better "main course" and "dessert"

---

## 🔍 Technical details

### Custom nodes

#### IsObstacleNear (Condition)
- **Input**: `/scan` topic (LaserScan)
- **Output port**: `obstacle_distance` (double)
- **Input port**: `threshold` (double, default=0.5)
- **Logic**: Finds the minimum distance in the scan, writes it to the blackboard, returns SUCCESS if distance < threshold

#### BackUp (Action)
- **Input ports**: `obstacle_distance`, `base_distance`
- **Output**: `/cmd_vel` (Twist)
- **Logic**: Backs up `max(base_distance, obstacle_dist + 0.2)` meters at -0.2 m/s

#### Spin (Action)
- **Input ports**: `obstacle_distance`, `base_angle`
- **Output**: `/cmd_vel` (Twist)
- **Logic**: Spins 180° if the obstacle is < 0.3m, otherwise uses `base_angle`

#### MoveTowardsGoal (Action)
- **Input ports**: `goal_x`, `goal_y`, `goal_theta`
- **TF**: reads the `map → base_link` transform
- **Output**: `/cmd_vel` (Twist)
- **Logic**: Simple proportional control towards the goal

### Node lifecycle

**StatefulActionNode** (BackUp, Spin, MoveTowardsGoal):
- `onStart()`: Initializes, reads parameters from the blackboard, returns RUNNING
- `onRunning()`: Runs the logic, returns RUNNING or SUCCESS/FAILURE
- `onHalted()`: Cleanup if the node is interrupted

**ConditionNode** (IsObstacleNear, HasGoal):
- `tick()`: Evaluates the condition, returns SUCCESS/FAILURE immediately

---

## 🔧 Configuration

### Launch file arguments

```bash
ros2 launch bt_examples bumpandgo_bt_example.launch.py \
  use_sim_time:=true \
  goal_x:=5.0 \
  goal_y:=3.0
```

### Modifying the BT

Edit `config/bumpandgo_tree.xml` to:
- Change thresholds: `threshold="0.5"`
- Adjust retries: `num_attempts="3"`
- Modify the timeout: `msec="120000"`

---

## 📖 References

- **Chapter 8**: Behavior Trees (complete theory)
- **Lab 5, section 5.3**: Implementation with BehaviorTree.CPP
- **BehaviorTree.CPP**: https://www.behaviortree.dev/

---

## ⚠️ Requirements

- ROS 2 Humble or later
- BehaviorTree.CPP v3
- TF2
- Laser sensor (`/scan` topic) - for bump-and-go
- simple_hri - for the HRI example

### Troubleshooting

**Error: "Extract service not available"** (drink order)
```bash
# Check that the extract service is running
ros2 service list | grep -E "(extract|yesno)"

# Start simple_hri if it is not running (wait for the "ready" messages: it loads models)
ros2 launch simple_hri simple_hri.launch.py language:=en
```

**Error: "TF transform not available"** (bump-and-go)
```bash
# Check that the map → base_link transform is available  
ros2 run tf2_ros tf2_echo map base_link
```

**The tree does not load**
```bash
# Check the path to the XML
ros2 run bt_examples bumpandgo_bt_example
# Expected error: "Cannot find file: ..."
```

**Obstacles are not detected** (bump-and-go)
```bash
# Check that the scan topic exists
ros2 topic list | grep scan
ros2 topic echo /scan --once
```

**Error: "TTS/Listen action server not available"** (drink order)
```bash
# Check that simple_hri is running
ros2 action list   # /stt_action, /tts_action

# Start simple_hri if it is not running
ros2 launch simple_hri simple_hri.launch.py language:=en
```

**Speech is not recognized** (drink order)
```bash
# Check the microphone
arecord -l

# Test STT and TTS directly
ros2 action send_goal /stt_action simple_hri_interfaces/action/Listen "{max_wait: 8.0}"
ros2 action send_goal /tts_action simple_hri_interfaces/action/Say "{text: 'Hello'}"
```

---

## 🎓 Teaching notes

This example demonstrates:

1. **Separation of responsibilities**: Each node has a single, clear function
2. **Reuse**: The nodes can be used in different trees
3. **Hierarchical composition**: The tree expresses priorities in a readable way
4. **Explicit communication**: The ports make the data flow visible
5. **Early validation**: BehaviorTree.CPP checks types and connections when loading the XML

Comparing with an equivalent FSM (Lab 4) shows the advantages of BTs in complex tasks with multiple concurrent conditions.
