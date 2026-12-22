# ASR-Software

> **`lyrical` branch**: the same code as `main`, adapted to ROS 2 Lyrical (Ubuntu 26.04).
> For ROS 2 Jazzy (Ubuntu 24.04) there is the `main` branch, with the same examples: use the
> one for your distribution. Changes are made in `main` and
> merged here with `git merge main`; this branch only holds what is specific to Lyrical (this
> README, `thirdparty.repos`, `requirements.txt`, some Kobuki driver APIs and some Nav2
> parameters).

ROS 2 Lyrical workspace of the Software Architectures for Robots course: nodes, sensors and
TF, state machines, navigation, behavior trees, human-robot interaction and missions, with
the Kobuki robot (real or simulated).

| Directory | Contents |
| --- | --- |
| `ch2_examples` | Programming nodes |
| `ch3_examples` | Sensors (camera, laser), TF and object detection with YOLO (`yolo_ros`) |
| `ch5_examples` | State machines and navigation (`navigation_client`, `nav2_example`) |
| `ch6_examples` | Behavior trees, human-robot interaction, and missions and tasks with lifecycle nodes (`hri_client`, `hri_example`, `bt_examples`, `mission_task_example`) |
| `kobuki_robot` | Kobuki (real robot and simulator), its drivers and the Gazebo worlds |
| `thirdparty` | Third-party packages downloaded with `vcs` (not in the repository) |

The commands use `~/ros2_ws` as the workspace directory, as the book does; you can use another
one by replacing that path. The repository is cloned in the workspace's `src` directory, as
`src/ASR-Software`.

## Installation

### Requirements

- Ubuntu 26.04 with [ROS 2 Lyrical](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html)
  (`desktop` variant).
- About 20 GB of free space: the speech and vision models use PyTorch.
- Optional, to run YOLO and Whisper on the GPU: an NVIDIA card with its driver
  (`nvidia-smi` shows it). Without one they run on the CPU, more slowly.

### 1. Tools

```bash
sudo apt update
sudo apt install -y git python3-venv python3-pip python3-rosdep python3-vcstool \
  python3-colcon-common-extensions
[ -e /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init  # only the first time
rosdep update
```

### 2. Getting the code

The repository goes in `~/ros2_ws/src/ASR-Software`. The third-party packages (`simple_hri`)
are downloaded with `vcs` into its `thirdparty` directory, which Git ignores:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone -b lyrical https://github.com/IntelligentRoboticsLabs/ASR-Software.git
cd ASR-Software
vcs import < thirdparty.repos
```

In Lyrical, `thirdparty.repos` also downloads `kobuki_velocity_smoother`, which is not
packaged for this distribution.

### 3. System dependencies

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y \
  --skip-keys="gazebo gazebo_ros gazebo_plugins astra_camera aws_robomaker_bookstore_world aws_robomaker_racetrack_world aws_robomaker_small_warehouse_world"
sudo apt install -y libusb-1.0-0-dev libftdi1-dev libuvc-dev libportaudio2 alsa-utils
```

- `rosdep` installs with `apt` the dependencies declared in the `package.xml` files: Nav2,
  Gazebo, BehaviorTree.CPP (`ros-lyrical-behaviortree-cpp`), PCL, OpenCV...
- The `sudo apt install` installs what no package declares: the Kobuki's USB libraries,
  PortAudio (to record audio) and `alsa-utils` (`aplay`, to play it).
- `--skip-keys` tells `rosdep` which dependencies it must not try to install:

  | Key | Declared by | Why it is skipped |
  | --- | --- | --- |
  | `gazebo`, `gazebo_ros`, `gazebo_plugins` | `aws-robomaker-small-house-world` | They belong to Gazebo Classic, which does not exist in Lyrical; the world uses the current Gazebo (`ros_gz_sim`), which is installed |
  | `astra_camera`, `aws_robomaker_bookstore_world`, `aws_robomaker_racetrack_world`, `aws_robomaker_small_warehouse_world` | `kobuki` | Optional camera and worlds that the course does not use (the warehouse does not even exist as a package) |

### 4. Python virtual environment

The Python dependencies of human-robot interaction (PyTorch, Whisper, Transformers...) and of
YOLO (Ultralytics) are installed in a virtual environment, so they do not interfere with the
system's packages:

```bash
cd ~/ros2_ws
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
source .venv/bin/activate
python3 -m pip install -r src/ASR-Software/requirements.txt
```

- `--system-site-packages` makes the Python packages of ROS 2 and those installed by `apt`
  visible (for example, the ones `rosdep` has just installed).
- `COLCON_IGNORE` prevents `colcon` from looking for packages inside the environment.
- `src/ASR-Software/requirements.txt` gathers the dependencies of `simple_hri` and `yolo_ros`, and
  `colcon`: it is installed inside the environment so that the compiled nodes use its Python
  and find their dependencies. In Lyrical it does not restrict `numpy<2`: it uses the
  system's numpy 2, against which ROS 2 is compiled.

### 5. Compiling

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
python3 -m colcon build --symlink-install --cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

`-DCMAKE_POLICY_VERSION_MINIMUM=3.5` is needed in Lyrical: CMake 4 rejects the old
`cmake_minimum_required` of `ecl_build` (used by the Kobuki's packages).

If the computer runs out of memory, compile with `--parallel-workers 1`. To recompile
only one package and the ones it needs: `python3 -m colcon build --symlink-install
--packages-up-to bt_examples --cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5`.

### 6. Using the workspace

In every new terminal, load ROS 2, the virtual environment and the workspace, in this order:

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/.venv/bin/activate
source ~/ros2_ws/install/setup.bash
```

To avoid repeating it, you can add those three lines to the end of `~/.bashrc`. Check that
everything works with the Kobuki simulator (close it with Ctrl+C):

```bash
ros2 launch kobuki simulation.launch.py
```

## Real Kobuki

Read [kobuki_robot/kobuki/README.md](kobuki_robot/kobuki/README.md) very carefully.

Connecting the Kobuki and its laser over USB requires udev rules that give permissions to
the devices (only once per computer):

```bash
cd ~/ros2_ws/src/ASR-Software/kobuki_robot
sudo cp kobuki_ros/60-kobuki.rules rplidar_ros/scripts/rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## TurtleBot 4

The examples that move a robot also have a version for the TurtleBot 4: launch files whose
name ends in `_tb4`, in the same packages. They were tested in the TurtleBot 4 simulator
(Gazebo) with ROS 2 Jazzy.

### Installing the simulator

```bash
sudo apt install ros-jazzy-turtlebot4-simulator ros-jazzy-turtlebot4-navigation
```

### Preparing each terminal: simulator or real robot

The TurtleBot 4, real or simulated, needs two variables:

- `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`: the real robot uses Fast DDS, and the simulator only
  works well with it.
- `ROS_DOMAIN_ID`: the real robot uses domain **0**, so the simulator must use another one
  (1 to 101); otherwise the real and the simulated robot get mixed up.

Do not use `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` with the TurtleBot 4 (see
[Several computers on the same network](#several-computers-on-the-same-network)): the
simulator starts more than 40 nodes, and with `LOCALHOST` some of them are not discovered
(for example, the one that moves the robot).

To avoid typing them every time, add these two functions to the end of `~/.bashrc` (only
once):

```bash
# Real TurtleBot 4
function tb4() {
    unset ROS_AUTOMATIC_DISCOVERY_RANGE
    export ROS_DOMAIN_ID=0
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    ros2 daemon stop > /dev/null 2>&1
    echo "TurtleBot 4: ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
}

# Simulated TurtleBot 4: outside the real robot's domain
function tb4sim() {
    unset ROS_AUTOMATIC_DISCOVERY_RANGE
    export ROS_DOMAIN_ID=1
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    ros2 daemon stop > /dev/null 2>&1
    echo "TurtleBot 4 (simulator): ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
}
```

`ros2 daemon stop` resets the cache of `ros2 topic list` and similar commands, which would
otherwise still show the previous domain. If several people share the network, each one
should use a different number in `tb4sim`. Then, in every new terminal, after loading the
workspace (step 6), run `tb4sim` (or `tb4` with the real robot). Do not mix them: every
terminal of a session must use the same function.

### Running the simulator

```bash
# Terminal 1: the simulator (the first time, it downloads the warehouse models)
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py
# Terminal 2: take the robot out of its dock before moving it
ros2 action send_goal /undock irobot_create_msgs/action/Undock '{}'
```

The robot appears on its dock, facing it: if it is not undocked, it pushes against the dock.
The undock ends with `Goal finished with status: SUCCEEDED`; `Goal was rejected` means that
the robot is no longer on the dock.

Other worlds: `world:=maze` or `world:=depot`. To navigate with Nav2 (for example,
`nav2_example`), start the simulator with localization, Nav2 and the map of its world, and
give the initial pose before undocking (in the maze, the robot starts at the origin of the map):

```bash
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py world:=maze \
  localization:=true nav2:=true \
  map:=/opt/ros/jazzy/share/turtlebot4_navigation/maps/maze.yaml
ros2 topic pub -t 3 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}"
```

### What changes with respect to the Kobuki

| | Kobuki (simulator) | TurtleBot 4 |
| --- | --- | --- |
| Laser | `/scan_raw` | `/scan`, with the laser turned 90°: angle 0 of the scan points to the robot's left |
| Velocity | `/cmd_vel` (`Twist`) | `/cmd_vel` is `TwistStamped`; it also accepts `Twist` on `/cmd_vel_unstamped`, which the examples use |
| Camera | `/rgbd_camera/...` | `/oakd/rgb/preview/image_raw`, `/oakd/rgb/preview/depth`, `/oakd/rgb/preview/camera_info` |
| Battery | none (the examples simulate it on `/battery_state`) | its own `/battery_state`; the examples' simulated battery goes to `/battery_state_sim` |

The laser's rotation does not matter to the examples: they use the nearest reading in all
directions, or TF to express it in `base_link`.

### The `_tb4` launch files

| Package | Kobuki | TurtleBot 4 |
| --- | --- | --- |
| `laser` | `laser.launch.py` | `laser_tb4.launch.py` |
| `camera` | `camera.launch.py`, `detection3d_hsv.launch.py` | `camera_tb4.launch.py`, `detection3d_hsv_tb4.launch.py` |
| `tf_seeker` | `seeker.launch.py` | `seeker_tb4.launch.py` (it starts the simulator, in an empty world) |
| `fsm_examples` | `fsm_basic_example.launch.py`, `fsm_oop_example.launch.py`, `fsm_orthogonal_example.launch.py` | the same names ending in `_tb4` |
| `bt_examples` | `bumpandgo_bt_example.launch.py` | `bumpandgo_bt_example_tb4.launch.py` |

Except `seeker_tb4.launch.py`, they do not start the simulator: start it (and undock the
robot) first. For example:

```bash
ros2 launch fsm_examples fsm_basic_example_tb4.launch.py
```

`nav2_example` has no launch file: it is used in the same way, with the simulator started
with Nav2 as above.

With the real TurtleBot 4 the simulator is not started (the robot already runs its drivers):
prepare the terminals with `tb4` and check with `ros2 topic list` that `/scan`, `/odom`
and the other topics appear. The `_tb4` launch files were tested only in the simulator.

## Several computers on the same network

ROS 2 automatically discovers the nodes of other computers on the network. In a lab, this
mixes up the robots and simulators of different people. To avoid it, each person can
restrict ROS 2 to their own computer, or use a different domain (a number between 1 and
101). Add one of these lines to `~/.bashrc`:

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST  # only this computer
export ROS_DOMAIN_ID=42                         # or a different number per person
```

To communicate with the real robot from another computer, both must have the same
`ROS_DOMAIN_ID` and not use `LOCALHOST`.

## Human-robot interaction

The interaction examples (`ch6_examples`) use
[`simple_hri`](https://github.com/rodperex/simple_hri): listening and speaking (actions),
extracting information and yes/no with language models (services). It is launched with:

```bash
ros2 launch simple_hri simple_hri.launch.py language:=en   # all local and free, in English
```

The local models are downloaded the first time (several GB, in `models/` of the directory
it is launched from), so that time it needs Internet access. Other *backends* (Ollama,
Hugging Face, cloud) in the `simple_hri` README.

A microphone and speakers are needed. If it does not work, check the audio devices and
the dependencies from a terminal with the workspace loaded:

```bash
python3 -c "import sounddevice as sd; print(sd.query_devices())"
python3 -c "import torch, whisper, transformers; print('OK, GPU:', torch.cuda.is_available())"
```

## Updating the workspace

```bash
cd ~/ros2_ws/src/ASR-Software
git pull
vcs import < thirdparty.repos   # new third-party packages
vcs pull thirdparty
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
python3 -m pip install -r src/ASR-Software/requirements.txt
python3 -m colcon build --symlink-install --cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5
```

If, after updating, the build fails because of old leftovers, delete `build install log` and
compile again.
