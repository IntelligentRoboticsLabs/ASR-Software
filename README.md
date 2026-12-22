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
name ends in `_tb4`, in the same packages. But there are no TurtleBot 4 packages for ROS 2
Lyrical yet (only `irobot_create_msgs`): its simulator, its drivers and its Nav2
configuration exist only for Jazzy. To use the TurtleBot 4, use the `main` branch with ROS 2
Jazzy; its README explains how. The `_tb4` launch files are also in this branch, so that it
keeps the same code as `main`, and they build, but they cannot be run with Lyrical.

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
