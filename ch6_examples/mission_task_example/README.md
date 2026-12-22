# mission_task_example

Example of the Mission-Task-Capability architecture: a **state machine (FSM)** coordinates
the mission and each **task** is a *lifecycle node* that executes a **behavior tree** defined
in XML.

## Components

| Class | File | Role |
| --- | --- | --- |
| `TaskLifecycleNode` | `task_lifecycle_node.hpp/.cpp` | Base of the tasks: implements the lifecycle callbacks (`on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, `on_shutdown`) and a timer that calls `do_task_work()` while the node is active (*template method* pattern). |
| `BTTaskNode` | `bt_task_node.hpp/.cpp` | Generic task that executes the BT whose XML it receives in the `bt_xml_file` parameter. It loads the tree the first time (`createTreeFromFile`) and gives it a `tickOnce()` in each cycle. The BT nodes that use ROS (those of Chapter 6, `NavigationClient`, `HRIClient`) need a regular `rclcpp::Node`, and a *lifecycle node* is not one: so, like the Nav2 BT Navigator, the task creates its own auxiliary node when it is configured (`<task>_bt`, for example `task_a_node_bt`), puts it in the blackboard as `"node"`, spins it (`spin_all()`) before each tick and destroys it when it is cleaned up. Custom BT nodes are registered with `get_factory()` before the task is configured. |
| `MissionExecutor` | `mission_executor.hpp/.cpp` | Mission FSM. It creates its own 10 Hz timer that calls `update()`; on entering a task's state it configures and activates the task, and when the task finishes it deactivates and cleans it up. It publishes the state on `/mission_state`. |
| `main` | `mission_fsm_example.cpp` | Creates the `mission_fsm_node` node, the three tasks (`task_a_node`, `task_b_node`, `task_c_node`, with `create_task()`: each with its XML from `config/`, chosen with the `task_a`, `task_b` and `task_c` parameters, and with the `Say` BT node registered) and the `MissionExecutor`, and spins them in a `MultiThreadedExecutor`. |

## Mission state machine

- `IDLE` → `TASK_A` after 3 s.
- `TASK_A` → `TASK_B` if task A succeeds; → `TASK_C` (recovery) if it fails.
- `TASK_B` → `COMPLETED` if it succeeds; → `TASK_A` if it fails (retry).
- `TASK_C` → `COMPLETED` always.
- In `COMPLETED`, after 0.5 s, the `MissionExecutor` stops its timer: the mission does not
  repeat (the process keeps running until Ctrl-C).

Each task goes through `unconfigured → inactive → active` when it starts and goes back through
`inactive → unconfigured` when it finishes, so it can run again (for example, `TASK_A` after
a failure of `TASK_B`).

## Tasks (behavior trees)

The default XML files (`task_a.xml`, `task_b.xml`, `task_c.xml`) use only built-in
BehaviorTree.CPP 4 nodes (`Sequence`, `Fallback`, `SetBlackboard`, `AlwaysSuccess`), which do
not need to be registered:

- `task_a.xml`: sequence that records its progress in the blackboard. Always succeeds.
- `task_b.xml`: sequence with a `Fallback` (primary and alternative action). Always succeeds.
- `task_c.xml`: recovery task. Always succeeds.

To try the recovery, replace the last node of `task_a.xml` with `<AlwaysFailure />`: the
mission will go through `TASK_C`.

## Building and running

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select mission_task_example
source install/setup.bash
ros2 launch mission_task_example mission_task_example.launch.py
```

With `log_level:=debug` you see more details.

## Observing the system

```bash
ros2 topic echo /mission_state                 # FSM state
ros2 lifecycle nodes                           # lifecycle nodes
ros2 lifecycle get /task_a_node                # state of a task
ros2 node list                                 # during a task, also its auxiliary node (/task_a_node_bt)
ros2 topic echo /task_a_node/transition_event  # transitions of a task
```

## Expected output (abridged)

```
[mission_fsm_node]: FSM Transition: IDLE -> TASK_A
[task_a_node]: [task_a_node] Configuring...
[task_a_node]: [task_a_node] Successfully activated
[task_a_node]: [task_a_node] BT completed successfully
[mission_fsm_node]: Task A completed successfully
[task_a_node]: [task_a_node] Successfully cleaned up
[mission_fsm_node]: FSM Transition: TASK_A -> TASK_B
...
[mission_fsm_node]: FSM Transition: TASK_B -> COMPLETED
[mission_fsm_node]: Mission completed. Shutting down...
```

## The same tasks with simple_hri

The XML of each task is a parameter of the program (`task_a`, `task_b` and `task_c`: files in
`config/`), so the same program, with the same `MissionExecutor`, executes other tasks without
recompiling. `config/say_task_a.xml`, `say_task_b.xml` and `say_task_c.xml` use a real
capability: each task says its name with simple_hri (`Say` BT node), in English, the language
of the book.

```bash
ros2 launch simple_hri simple_hri.launch.py language:=en     # terminal 1: the capability
ros2 launch mission_task_example mission_task_example.launch.py \
  task_a:=say_task_a.xml task_b:=say_task_b.xml task_c:=say_task_c.xml   # terminal 2: the mission
```

Without launch: `ros2 run mission_task_example mission_fsm_example --ros-args -p task_a:=say_task_a.xml
-p task_b:=say_task_b.xml -p task_c:=say_task_c.xml`.

The robot says "Task A" and "Task B", and the mission ends. "Task C, recovery" is heard only
if task A fails (for example, with an XML for A that ends in `<AlwaysFailure />`). Without
simple_hri running, task A fails after 10 s and the mission moves to the recovery, which also
fails (the mission still ends in `COMPLETED`: `TASK_C` always leads to `COMPLETED`). While a
task is speaking, `ros2 node list` shows its auxiliary node (`/task_a_node_bt`...).

The `Say` BT action (`bt_nodes/say_action.hpp/.cpp`) gets the task's auxiliary node from the
blackboard (`"node"`), creates its `HRIClient` on it and says the text of the `text` port
(`/tts_action` action).

## Suggested exercises

1. Make `task_b.xml` fail and watch how the FSM retries from `TASK_A`.
2. Add a custom BT node (for example, one that writes a message to the log), register it in
   the `BTTaskNode` factory (`get_factory()`, before the FSM configures the task) and use it
   in an XML. If the node uses ROS, it gets the auxiliary node from the blackboard (`"node"`),
   like those of Chapter 6.
3. Add a fourth task and its state in the FSM.
4. Implement external cancellation of the mission (for example, with a service).
