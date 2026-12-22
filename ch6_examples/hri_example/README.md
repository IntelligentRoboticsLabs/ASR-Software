# hri_example

Human-robot interaction (HRI) example with `simple_hri` through `HRIClient`
(`hri_client` package).

## Description

`simple_hri_app` is an application modeled as a **state machine** that talks with
a person:

1. It waits for `simple_hri` to be available.
2. It asks for the person's name (TTS) and listens to the answer (STT). If nobody speaks
   within 8 s (`TIMEOUT`), it rephrases the question (up to 3 attempts).
3. It extracts the name from the listened text (Extract). If there is no name (`NONE`), it
   says goodbye.
4. It asks for confirmation ("So, your name is ...?"), listens, and interprets it (YesNo).
5. It says goodbye and finishes.

Each state uses an `HRIClient` operation with the **non-blocking** pattern: the first
time it enters the state, it calls `start_*()`; in the following cycles, it queries
`is_*_done()` and, when it ends, `get_*_state()` decides the transition.

## Package structure

```text
hri_example/
├── include/hri_example/simple_hri_app.hpp
├── src/
│   ├── simple_hri_app.cpp        # Conversation FSM
│   └── simple_hri_app_main.cpp   # main
├── CMakeLists.txt
├── package.xml
└── thirdparty.repos              # simple_hri
```

`HRIClient` is in the `hri_client` package (see its README).

## Dependencies

- `hri_client`
- `simple_hri` and `simple_hri_interfaces`

The installation (rosdep, `vcs import < thirdparty.repos`, Python virtual environment with
the `simple_hri` dependencies) is described in the [repository README](../../README.md).

## Building

```bash
cd ~/asr_ws
python3 -m colcon build --symlink-install --packages-up-to hri_example simple_hri
source install/setup.bash
```

## Usage

```bash
# Terminal 1: launch simple_hri (all local and free, in English)
ros2 launch simple_hri simple_hri.launch.py language:=en

# Terminal 2: run the application
ros2 run hri_example simple_hri_app
```

The first time, `simple_hri` downloads the models (several GB) into `models/` in the directory
it is launched from. Other *backends*: `backend:=ollama`, `backend:=hf`, `backend:=cloud`
(see the `simple_hri` README).

## simple_hri capabilities

| Capability | Interface | Type |
| --- | --- | --- |
| Listen (STT) | `/stt_action` | `simple_hri_interfaces/action/Listen` |
| Speak (TTS) | `/tts_action` | `simple_hri_interfaces/action/Say` |
| Extract information | `/extract_service` | `simple_hri_interfaces/srv/Extract` |
| Yes/No | `/yesno_service` | `simple_hri_interfaces/srv/YesNo` |
| Listened text | `/listened_text` (topic) | `std_msgs/msg/String` |

## Notes

- Listen **after** the robot finishes speaking; otherwise, the microphone records the
  robot's own voice.
- Extract and YesNo do not record audio: they work on the text returned by STT.
- The application finishes (`rclcpp::shutdown()`) when it reaches the `DONE` state.
