# hri_client

Reusable `simple_hri` client: listening (STT) and speaking (TTS) with its **actions**;
extracting information (Extract) and yes/no (YesNo) with its **services**.

## Description

The `HRIClient` class encapsulates the human-robot interaction of
[`simple_hri`](https://github.com/rodperex/simple_hri) for use in applications (FSMs) and
behavior trees.

- Listening and speaking take seconds, so they are **actions** (`/stt_action`, `/tts_action`):
  they provide *feedback*, can be canceled, and speaking ends when the audio has actually
  finished (no need to estimate the duration).
- Extracting information and yes/no are queries about a text, so they are **services**
  (`/extract_service`, `/yesno_service`). They do not record audio: they are given the text
  returned by STT.

`HRIClient` fulfills the same **capability contract** as `NavigationClient`
(`navigation_client`): `start_*()`, `is_*_done()`, `get_*_state()`, `cancel_*()`.

## Usage

The API is asynchronous and **non-blocking**: an operation is launched with `start_*()`, and
`is_*_done()` is queried in each control cycle. This way, the node keeps processing callbacks
while the robot speaks or listens. See `hri_example` (FSM) and `bt_examples` (behavior trees).

```cpp
#include "hri_client/hri_client.hpp"

class MyNode : public rclcpp::Node
{
public:
  MyNode() : Node("my_node")
  {
    hri_ = std::make_shared<HRIClient>(this);   // composition: the client uses this node
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {control_cycle();});
  }

private:
  void control_cycle()
  {
    switch (state_) {
      case State::SAY:
        hri_->start_speaking("Hello, what is your name?");
        state_ = State::WAIT_SAY;
        break;
      case State::WAIT_SAY:
        // Listen ONLY when the robot has finished speaking
        if (hri_->is_speaking_done()) {
          hri_->start_listening(8.0);  // 8 s for the person to START speaking
          state_ = State::WAIT_LISTEN;
        }
        break;
      case State::WAIT_LISTEN:
        if (hri_->is_listening_done()) {
          if (hri_->get_listening_state() == OperationState::TIMEOUT) {
            hri_->start_speaking("I did not hear you. What is your name?");  // rephrase
            state_ = State::WAIT_SAY;
          } else {
            hri_->start_extract("name", hri_->get_listened_text());
            state_ = State::WAIT_NAME;
          }
        }
        break;
      case State::WAIT_NAME:
        if (hri_->is_extract_done()) {
          RCLCPP_INFO(get_logger(), "Name: %s", hri_->get_extracted_info().c_str());
          state_ = State::DONE;
        }
        break;
      // ...
    }
  }
  // ...
};
```

| Operation | Start | Done? | State | Result |
| --- | --- | --- | --- | --- |
| STT | `start_listening(timeout_sec)` | `is_listening_done()` | `get_listening_state()` | `get_listened_text()` |
| TTS | `start_speaking(text, timeout_sec)` | `is_speaking_done()` | `get_speaking_state()` | — |
| Extract | `start_extract(interest, text, timeout_sec)` | `is_extract_done()` | `get_extract_state()` | `get_extracted_info()` |
| YesNo | `start_yesno(text, timeout_sec)` | `is_yesno_done()` | `get_yesno_state()` | `get_yesno_result()` |

### States (`OperationState`)

`IDLE`, `IN_PROGRESS`, `COMPLETED`, `ERROR`, `TIMEOUT`, `CANCELED`. `to_string(state)`
returns the name, for the logs.

- **Extract** returns the values separated by `;` (`"water;beer"`), or `"NONE"` if the
  text contains nothing of that category (state `COMPLETED`: the application decides what
  to do). If it fails, the result starts with `ERROR` and the state is `ERROR`.
- **YesNo** returns `"YES"` or `"NO"` (`COMPLETED`), or `"UNKNOWN"` (doubt, or neither yes
  nor no) or `"ERROR..."` (`ERROR`).

### Timeout, cancellation, and *feedback*

| Method | Behavior |
| --- | --- |
| `start_listening(timeout_sec)` | The **server** stops recording if nobody starts speaking within `timeout_sec` → `TIMEOUT`; if the person speaks, it waits for them to finish. `0` = server default (10 s) |
| `start_speaking(text, timeout_sec)` | If it takes longer, the client cancels the goal (the audio is cut off) → `TIMEOUT`. `0` = no limit |
| `start_extract/start_yesno(..., timeout_sec)` | Client-side *timeout*: a late response is discarded → `TIMEOUT`. `0` = no limit |
| `cancel_listening()` / `cancel_speaking()` | The server stops recording / cuts off the audio → `CANCELED` (also if it had not accepted the goal yet) |
| `cancel_extract()` / `cancel_yesno()` | A service cannot be canceled: the response is discarded → `CANCELED` |
| `get_listening_feedback()` | `"listening"`, `"speech_detected"`, `"transcribing"` |
| `get_speaking_feedback()` | Seconds of playback left (`-1` before the first feedback) |

HRI deadlines count **wall-clock** time (also in simulation: listening and speaking happen
in real time), unlike `NavigationClient`, which counts robot time.

### Implementation details

- `ActionCall<ActionT>` (`action_call.hpp`) tracks a goal without blocking: `poll()` returns
  `std::nullopt` while it runs and the result when it ends; `cancel()` works
  even if the server has not accepted the goal yet (it is canceled as soon as it is accepted).
- A single-threaded executor is assumed. If the node does not use `rclcpp::spin()` but its own
  loop (e.g., a behavior tree), process the events with `executor.spin_all(...)`:
  `spin_some()` runs **only one event** per action client in each call and, with
  *feedback* at 10 Hz, the response, result, or cancellation would arrive late.

## Dependencies

- rclcpp, rclcpp_action, std_msgs
- simple_hri_interfaces (`Listen` and `Say` actions, `Extract` and `YesNo` services)

## Launching simple_hri

```bash
ros2 launch simple_hri simple_hri.launch.py language:=en                   # all local and free (English)
ros2 launch simple_hri simple_hri.launch.py language:=en backend:=ollama   # Extract and YesNo with Ollama
```

See the `simple_hri` README for the *backends*, languages, and models.
