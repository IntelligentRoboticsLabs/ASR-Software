// Copyright 2026 Intelligent Robotics Lab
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

#ifndef HRI_CLIENT__ACTION_CALL_HPP_
#define HRI_CLIENT__ACTION_CALL_HPP_

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <optional>

#include "rclcpp_action/rclcpp_action.hpp"

namespace hri_client
{

// ActionCall: NON-BLOCKING tracking of an action goal (Listen or Say).
//
// Listening and speaking take seconds, so simple_hri offers them as actions
// (/stt_action, /tts_action): the result arrives when the person has finished
// speaking or when the audio has actually finished, and the goal can be canceled.
//
// Usage (in each control cycle, without blocking):
//   ActionCall(client, goal) -> the constructor sends the goal
//   poll()      -> std::nullopt while the goal runs; its result when it ends
//   cancel()    -> asks the server to cancel it (stops the recording or the audio)
//   feedback()  -> latest feedback received (nullptr before the first one)
//
// The futures are completed by whoever spins the node (the executor), as with
// service clients. A single-threaded executor is assumed (rclcpp::spin, spin_some).
template<class ActionT>
class ActionCall
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using WrappedResult = typename GoalHandle::WrappedResult;
  using Feedback = typename ActionT::Feedback;

  ActionCall(typename Client::SharedPtr client, const typename ActionT::Goal & goal)
  : client_(client), shared_(std::make_shared<Shared>())
  {
    auto shared = shared_;
    std::weak_ptr<Client> weak_client = client_;

    typename Client::SendGoalOptions options;

    // If it was canceled BEFORE the server accepted the goal, it is canceled as soon as
    // the server accepts it. 'shared' and a weak_ptr to the client are captured (not
    // 'this'), so it works even if this ActionCall has already been destroyed.
    options.goal_response_callback =
      [shared, weak_client](typename GoalHandle::SharedPtr handle) {
        auto client = weak_client.lock();
        if (handle && client && shared->cancel_requested) {
          cancel_goal(client, handle);
        }
      };

    options.feedback_callback =
      [shared](typename GoalHandle::SharedPtr, const std::shared_ptr<const Feedback> feedback) {
        shared->last_feedback = feedback;
      };

    goal_future_ = client_->async_send_goal(goal, options);
  }

  // std::nullopt while the goal runs; its result when it ends.
  // A goal rejected by the server ends with ResultCode::ABORTED and result == nullptr.
  std::optional<WrappedResult> poll()
  {
    if (!result_future_.valid()) {
      if (!ready(goal_future_)) {
        return std::nullopt;
      }
      auto handle = goal_future_.get();
      if (!handle) {
        WrappedResult rejected;
        rejected.code = rclcpp_action::ResultCode::ABORTED;
        return rejected;
      }
      result_future_ = client_->async_get_result(handle);
    }
    if (!ready(result_future_)) {
      return std::nullopt;
    }
    return result_future_.get();
  }

  // Asks the server to cancel the goal, even if it has not accepted it yet
  void cancel()
  {
    if (shared_->cancel_requested.exchange(true)) {
      return;  // Already requested
    }
    if (ready(goal_future_)) {
      auto handle = goal_future_.get();
      if (handle) {
        cancel_goal(client_, handle);
      }
    }
    // If not accepted yet, goal_response_callback cancels it when the response arrives
  }

  std::shared_ptr<const Feedback> feedback() const {return shared_->last_feedback;}

private:
  // State shared with the callbacks (they may run after this object no longer exists)
  struct Shared
  {
    std::atomic<bool> cancel_requested{false};
    std::shared_ptr<const Feedback> last_feedback;
  };

  static void cancel_goal(
    const typename Client::SharedPtr & client, const typename GoalHandle::SharedPtr & handle)
  {
    try {
      client->async_cancel_goal(handle);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // The goal had already finished: there is nothing to cancel
    }
  }

  template<class FutureT>
  static bool ready(const FutureT & future)
  {
    return future.valid() &&
           future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }

  typename Client::SharedPtr client_;
  std::shared_ptr<Shared> shared_;
  std::shared_future<typename GoalHandle::SharedPtr> goal_future_;
  std::shared_future<WrappedResult> result_future_;
};

}  // namespace hri_client

#endif  // HRI_CLIENT__ACTION_CALL_HPP_
