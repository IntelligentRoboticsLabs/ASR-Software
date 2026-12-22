// Copyright 2024 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef HRI_CLIENT__HRI_CLIENT_HPP_
#define HRI_CLIENT__HRI_CLIENT_HPP_

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "simple_hri_interfaces/action/listen.hpp"
#include "simple_hri_interfaces/action/say.hpp"
#include "simple_hri_interfaces/srv/extract.hpp"
#include "simple_hri_interfaces/srv/yes_no.hpp"

#include "hri_client/action_call.hpp"

// State of each operation. Same states as NavigationState (navigation_client):
// every capability fulfills the same contract.
enum class OperationState
{
  IDLE,         // Never started
  IN_PROGRESS,  // Started, not finished
  COMPLETED,    // Finished successfully
  ERROR,        // Finished with an error (server failure, invalid response, goal rejected)
  TIMEOUT,      // Time ran out
  CANCELED      // Canceled by the client (cancel_*()) or by the server
};

// State name, for the logs
const char * to_string(OperationState state);

// HRIClient: client for the interaction capabilities of simple_hri
//
// - Listening (STT) and speaking (TTS) are ACTIONS (/stt_action, /tts_action): they take
//   seconds, provide feedback, can be canceled, and speaking ends when the audio has
//   actually finished (no need to estimate the duration).
// - Extracting information (Extract) and yes/no (YesNo) are SERVICES (/extract_service,
//   /yesno_service): queries about a text, usually the one returned by STT.
//
// CAPABILITY CONTRACT (same as NavigationClient), NON-BLOCKING:
//   start_*()       launches the operation and returns immediately
//   is_*_done()     queried in each control cycle; true when it has finished
//   get_*_state()   how it ended: COMPLETED, ERROR, TIMEOUT, or CANCELED
//   get_*()         the result (listened text, extracted information, yes/no)
//   cancel_*()      ends it with the CANCELED state
//
// DESIGN DECISION - Composition with a raw pointer:
// - It keeps a raw pointer to its node (rclcpp::Node*), which must outlive the client
//   (for example, because the client is a member of the node).
// - This way, the node can pass 'this' from its constructor, where
//   shared_from_this() cannot be used.
//
// The node is assumed to run with a single-threaded executor (rclcpp::spin or spin_some):
// the callbacks and the control cycle never run at the same time.
class HRIClient
{
public:
  using Listen = simple_hri_interfaces::action::Listen;
  using Say = simple_hri_interfaces::action::Say;
  using Extract = simple_hri_interfaces::srv::Extract;
  using YesNo = simple_hri_interfaces::srv::YesNo;

  explicit HRIClient(rclcpp::Node * node);

  // Waits for the actions (listen, speak) and the services (extract, yes/no)
  bool wait_until_ready(std::chrono::seconds timeout = std::chrono::seconds(5));

  // ============ LISTEN (STT, /stt_action action) ============

  // timeout_sec: time for the person to START speaking (the server stops recording
  // if nobody speaks -> TIMEOUT); if the person speaks, it waits for them to finish.
  // 0 = server default (10 s)
  void start_listening(double timeout_sec = 0.0);
  bool is_listening_done();
  std::string get_listened_text() const {return stt_text_;}
  // Listening phase: "listening", "speech_detected", "transcribing" ("" without feedback)
  std::string get_listening_feedback() const;

  // ============ SPEAK (TTS, /tts_action action) ============

  // Ends when playback has actually finished. timeout_sec: if it takes longer, it is
  // canceled (the audio is cut off) -> TIMEOUT. 0 = no limit
  void start_speaking(const std::string & text, double timeout_sec = 0.0);
  bool is_speaking_done();
  // Seconds of playback left (-1.0 before the first feedback)
  float get_speaking_feedback() const;

  // ============ EXTRACT INFORMATION (/extract_service service) ============

  // Does not record audio: the text is obtained first with start_listening()/
  // get_listened_text(). timeout_sec: client-side (a service cannot be canceled: the late
  // response is discarded). 0 = no limit
  void start_extract(const std::string & interest, const std::string & text,
    double timeout_sec = 0.0);
  bool is_extract_done();
  // Values separated by ';' (e.g., "water;beer") or "NONE" if there is nothing relevant
  std::string get_extracted_info() const {return extracted_info_;}

  // ============ YES/NO (/yesno_service service) ============

  // Does not record audio: it is given the listened text. 0 = no limit
  void start_yesno(const std::string & text, double timeout_sec = 0.0);
  bool is_yesno_done();
  // "YES" or "NO" (COMPLETED); "UNKNOWN" or "ERROR..." (ERROR)
  std::string get_yesno_result() const {return yesno_result_;}

  // ============ CANCELLATION AND STATE ============

  void cancel_listening();   // The server stops recording
  void cancel_speaking();    // The server cuts off the audio
  void cancel_extract();     // The response is discarded
  void cancel_yesno();       // The response is discarded

  OperationState get_listening_state() const {return stt_state_;}
  OperationState get_speaking_state() const {return tts_state_;}
  OperationState get_extract_state() const {return extract_state_;}
  OperationState get_yesno_state() const {return yesno_state_;}

  // Last text published on /listened_text (STT publishes it with each transcription)
  std::string get_last_listened_text() const {return last_listened_text_;}

private:
  using Clock = std::chrono::steady_clock;

  // Deadlines in WALL-CLOCK time (steady_clock), also in simulation (unlike
  // NavigationClient, which counts robot time): listening and speaking happen in real
  // time, so 8 s for someone to start speaking must be 8 real seconds
  static std::optional<Clock::time_point> deadline(double timeout_sec);
  static bool expired(const std::optional<Clock::time_point> & deadline);
  static bool is_finished(OperationState state);

  void listened_text_callback(const std_msgs::msg::String::SharedPtr msg);

  // ROS 2 node that handles the communication
  // NOTE: raw pointer; the node must outlive the client
  rclcpp::Node * node_;

  // Action and service clients
  rclcpp_action::Client<Listen>::SharedPtr listen_client_;
  rclcpp_action::Client<Say>::SharedPtr say_client_;
  rclcpp::Client<Extract>::SharedPtr extract_client_;
  rclcpp::Client<YesNo>::SharedPtr yesno_client_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr listened_text_sub_;
  std::string last_listened_text_;

  // STT
  OperationState stt_state_ = OperationState::IDLE;
  std::string stt_text_;
  std::unique_ptr<hri_client::ActionCall<Listen>> stt_call_;

  // TTS
  OperationState tts_state_ = OperationState::IDLE;
  std::optional<Clock::time_point> tts_deadline_;
  std::unique_ptr<hri_client::ActionCall<Say>> tts_call_;

  // Extract
  OperationState extract_state_ = OperationState::IDLE;
  std::string extracted_info_;
  std::optional<rclcpp::Client<Extract>::FutureAndRequestId> extract_future_;
  std::optional<Clock::time_point> extract_deadline_;

  // YesNo
  OperationState yesno_state_ = OperationState::IDLE;
  std::string yesno_result_;
  std::optional<rclcpp::Client<YesNo>::FutureAndRequestId> yesno_future_;
  std::optional<Clock::time_point> yesno_deadline_;
};

#endif  // HRI_CLIENT__HRI_CLIENT_HPP_
