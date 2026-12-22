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

#include "hri_example/simple_hri_app.hpp"

// HRI application modeled as an FSM: it asks for the name, extracts it from the listened
// text, and asks for confirmation (yes/no).
//
// Each state uses an HRIClient operation with the NON-BLOCKING pattern:
//   - first time in the state (!on_duty_): start_*() and on_duty_ = true
//   - following cycles: is_*_done(); when it ends, get_*_state() decides the transition
//
// Listening and speaking are simple_hri actions; extract and yes/no are services.

namespace
{

const char * state_name(int state)
{
  static const char * names[] = {
    "WAITING_FOR_SERVICES", "GREETING", "LISTENING_NAME", "LISTENING_CONFIRMATION",
    "EXTRACTING", "REPEATING", "CONFIRMING", "BYE_SUCCESS", "BYE_FAILURE", "DONE"};
  return names[state];
}

}  // namespace

SimpleHRIApp::SimpleHRIApp()
: Node("simple_hri_app")
{
  // Create the HRI client as a component (composition pattern)
  // Use of 'this': we pass the node pointer directly
  // - It is safe because the client is a member of the node (same lifetime)
  // - We cannot use shared_from_this() in the constructor
  // - The client will use this node to create clients, subscribers, logging, etc.
  hri_client_ = std::make_shared<HRIClient>(this);

  RCLCPP_INFO(get_logger(), "HRI application started");

  // Timer to manage the application flow (10 Hz)
  timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&SimpleHRIApp::control_cycle, this));
}

void SimpleHRIApp::go_to_state(State new_state)
{
  RCLCPP_INFO(
    get_logger(), "State: %s -> %s",
    state_name(static_cast<int>(current_state_)), state_name(static_cast<int>(new_state)));
  current_state_ = new_state;
  on_duty_ = false;
}

void SimpleHRIApp::control_cycle()
{
  switch (current_state_) {
    case State::WAITING_FOR_SERVICES:
      {
        if (hri_client_->wait_until_ready(std::chrono::seconds(1))) {
          RCLCPP_INFO(get_logger(), "HRI services available");
          go_to_state(State::GREETING);
        }
      }
      break;

    case State::GREETING:
      {
        if (!on_duty_) {
          hri_client_->start_speaking(question_);
          on_duty_ = true;
        } else if (hri_client_->is_speaking_done()) {
          // Listen ONLY when the robot has finished speaking; otherwise, the microphone
          // would record the robot's own voice
          if (hri_client_->get_speaking_state() == OperationState::COMPLETED) {
            go_to_state(State::LISTENING_NAME);
          } else {
            RCLCPP_ERROR(get_logger(), "Error in the greeting");
            go_to_state(State::DONE);
          }
        }
      }
      break;

    case State::LISTENING_NAME:
      {
        if (!on_duty_) {
          listen_attempts_++;
          hri_client_->start_listening(LISTEN_TIMEOUT);
          on_duty_ = true;
        } else if (hri_client_->is_listening_done()) {
          if (hri_client_->get_listening_state() == OperationState::COMPLETED) {
            listened_text_ = hri_client_->get_listened_text();
            RCLCPP_INFO(get_logger(), "Listened text: '%s'", listened_text_.c_str());
            go_to_state(State::EXTRACTING);
          } else if (listen_attempts_ < MAX_LISTEN_ATTEMPTS) {
            // TIMEOUT (nobody spoke) or ERROR: rephrase the question and listen again
            RCLCPP_WARN(
              get_logger(), "Nothing was heard (%s), repeating the question",
              to_string(hri_client_->get_listening_state()));
            question_ = "I did not hear you. Can you tell me your name?";
            go_to_state(State::GREETING);
          } else {
            go_to_state(State::BYE_FAILURE);
          }
        } else {
          // Action feedback: "listening", "speech_detected", "transcribing"
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000, "Listening... (%s)",
            hri_client_->get_listening_feedback().c_str());
        }
      }
      break;

    case State::EXTRACTING:
      {
        if (!on_duty_) {
          hri_client_->start_extract("name", listened_text_);
          on_duty_ = true;
        } else if (hri_client_->is_extract_done()) {
          user_name_ = hri_client_->get_extracted_info();
          // Extract returns "NONE" if the text does not contain a name
          if (hri_client_->get_extract_state() == OperationState::COMPLETED &&
            user_name_ != "NONE")
          {
            RCLCPP_INFO(get_logger(), "Extracted name: %s", user_name_.c_str());
            go_to_state(State::REPEATING);
          } else {
            RCLCPP_ERROR(get_logger(), "Could not extract the name");
            go_to_state(State::BYE_FAILURE);
          }
        }
      }
      break;

    case State::REPEATING:
      {
        if (!on_duty_) {
          hri_client_->start_speaking("So, your name is " + user_name_ + "?");
          on_duty_ = true;
        } else if (hri_client_->is_speaking_done()) {
          if (hri_client_->get_speaking_state() == OperationState::COMPLETED) {
            go_to_state(State::LISTENING_CONFIRMATION);
          } else {
            RCLCPP_ERROR(get_logger(), "Error in the confirmation question");
            go_to_state(State::DONE);
          }
        }
      }
      break;

    case State::LISTENING_CONFIRMATION:
      {
        if (!on_duty_) {
          hri_client_->start_listening(LISTEN_TIMEOUT);
          on_duty_ = true;
        } else if (hri_client_->is_listening_done()) {
          if (hri_client_->get_listening_state() == OperationState::COMPLETED) {
            listened_text_ = hri_client_->get_listened_text();
            RCLCPP_INFO(get_logger(), "Listened answer: '%s'", listened_text_.c_str());
            go_to_state(State::CONFIRMING);
          } else {
            RCLCPP_WARN(get_logger(), "The confirmation was not heard");
            go_to_state(State::BYE_FAILURE);
          }
        }
      }
      break;

    case State::CONFIRMING:
      {
        if (!on_duty_) {
          hri_client_->start_yesno(listened_text_);
          on_duty_ = true;
        } else if (hri_client_->is_yesno_done()) {
          // COMPLETED with "YES" or "NO"; ERROR with "UNKNOWN" (doubt) or "ERROR..."
          yes_no_ = hri_client_->get_yesno_result();
          RCLCPP_INFO(get_logger(), "Confirmation result: '%s'", yes_no_.c_str());
          if (hri_client_->get_yesno_state() == OperationState::COMPLETED && yes_no_ == "YES") {
            RCLCPP_INFO(get_logger(), "Confirmed: the name is %s", user_name_.c_str());
            go_to_state(State::BYE_SUCCESS);
          } else {
            RCLCPP_INFO(get_logger(), "Not confirmed: the name is not %s", user_name_.c_str());
            go_to_state(State::BYE_FAILURE);
          }
        }
      }
      break;

    case State::BYE_SUCCESS:
      {
        if (!on_duty_) {
          hri_client_->start_speaking("Nice to meet you, " + user_name_ + ". Goodbye!");
          on_duty_ = true;
        } else if (hri_client_->is_speaking_done()) {
          go_to_state(State::DONE);
        }
      }
      break;

    case State::BYE_FAILURE:
      {
        if (!on_duty_) {
          hri_client_->start_speaking("Sorry, I could not get your name. Goodbye!");
          on_duty_ = true;
        } else if (hri_client_->is_speaking_done()) {
          go_to_state(State::DONE);
        }
      }
      break;

    case State::DONE:
      {
        RCLCPP_INFO(get_logger(), "Application finished");
        timer_->cancel();
        rclcpp::shutdown();  // rclcpp::spin() returns in main
      }
      break;
  }
}
