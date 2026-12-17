/*
 * Copyright (C) 2022 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

/*
 * Development of this module has been funded by the Monterey Bay Aquarium
 * Research Institute (MBARI) and the David and Lucile Packard Foundation
 */

#ifndef GZ_SIM_TEST_HELPERS_SUBSCRIPTION_HH
#define GZ_SIM_TEST_HELPERS_SUBSCRIPTION_HH

#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include <gz/transport/Node.hh>

using namespace gz;

/// \brief A stateful wrapper for Gazebo Transport subscriptions.
template<typename MessageT>
class Subscription
{
  /// \brief Default constructor.
  public: Subscription() = default;

  /// \brief Constructor that subscribes to a topic.
  /// \param[in] _node Node to use to subscribe.
  /// \param[in] _topicName Name of the topic to subscribe.
  /// \param[in] _messageHistoryDepth Maximum size for
  /// message history buffer. Buffer grows indefinitely
  /// by default.
  public: Subscription(
      transport::Node &_node,
      const std::string &_topicName,
      size_t _messageHistoryDepth = 0u)
  {
    this->Subscribe(_node, _topicName, _messageHistoryDepth);
  }

  /// \brief Subscribe to a topic.
  /// \param[in] _node Node to use to subscribe.
  /// \param[in] _topicName Name of the topic to subscribe.
  /// \param[in] _messageHistoryDepth Maximum size for
  /// message history buffer. Buffer grows indefinitely
  /// by default.
  public: void Subscribe(
      transport::Node &_node,
      const std::string &_topicName,
      size_t _messageHistoryDepth = 0u)
  {
    if (this->subscribed)
    {
      throw std::logic_error("Subscription already subscribed");
    }
    {
      std::lock_guard<std::mutex> lock(this->state->mutex);
      this->state->messageHistoryDepth = _messageHistoryDepth;
    }
    // The callback holds its own reference to the state. Unsubscribing does
    // not wait for a callback that is already running, so capturing `this`
    // would let such a callback write to a destroyed Subscription.
    auto callbackState = this->state;
    std::function<void(const MessageT &)> callback =
        [callbackState](const MessageT &_message)
        {
          OnMessage(*callbackState, _message);
        };
    this->subscriber = _node.CreateSubscriber(_topicName, callback);
    if (!this->subscriber)
    {
      throw std::runtime_error("Cannot subscribe to " + _topicName);
    }
    this->subscribed = true;
  }

  /// \brief Extract the simulation timestamp from a stamped message.
  /// \param[in] _msg Message with a header().stamp() field.
  /// \return Simulation timestamp in nanoseconds.
  public: static std::chrono::nanoseconds Stamp(const MessageT &_msg)
  {
    return std::chrono::seconds(_msg.header().stamp().sec()) +
        std::chrono::nanoseconds(_msg.header().stamp().nsec());
  }

  /// \brief Wait for `_count` messages to arrive.
  /// \param[in] _count Number of messages to wait for.
  /// \param[in] _timeout Maximum time to wait.
  /// \return true once `_count` messages have been
  /// received since first subscription, false otherwise.
  public: bool WaitForMessages(size_t _count, std::chrono::nanoseconds _timeout)
  {
    std::unique_lock<std::mutex> lock(this->state->mutex);
    auto predicate = [&]() { return this->state->messageCount >= _count; };
    return this->state->messageArrival.wait_for(lock, _timeout, predicate);
  }

  /// \brief Wait until the latest message is stamped at or after `_minStamp`.
  /// Only the latest message is checked, so this works with any message
  /// history depth. Note: after a reset that moves simulation time backward,
  /// this will return immediately if the latest message is still a pre-reset
  /// message stamped at or after `_minStamp`.
  /// \param[in] _minStamp Minimum simulation timestamp to wait for.
  /// \param[in] _timeout Maximum time to wait.
  /// \return true if the latest message reached `_minStamp` before `_timeout`.
  public: bool WaitForStamp(
      std::chrono::nanoseconds _minStamp,
      std::chrono::nanoseconds _timeout = std::chrono::seconds(5))
  {
    std::unique_lock<std::mutex> lock(this->state->mutex);
    return this->state->messageArrival.wait_for(lock, _timeout, [&]()
    {
      const auto &history = this->state->messageHistory;
      return !history.empty() && Stamp(history.back()) >= _minStamp;
    });
  }

  /// \brief Read all messages received so far.
  /// \note This is a destructive operation.
  /// \return entire message history, up to its
  /// specified depth. May be empty.
  public: std::deque<MessageT> ReadMessages()
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    return std::move(this->state->messageHistory);
  }

  /// \brief Current number of messages stored.
  /// \return number of messages stored in the messageHistory container.
  public: int MessageHistorySize()
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    return this->state->messageHistory.size();
  }

  /// \brief Read the message according to the index.
  /// \return message in the messageHistory container
  /// based on its index.
  public: MessageT GetMessageByIndex(int _index)
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    return this->state->messageHistory.at(_index);
  }

  /// \brief Reset the messageHistory container by clearing
  /// existing messages.
  public: void ResetMessageHistory()
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    this->state->messageHistory.clear();
  }

  /// \brief Clear received messages and reset the message count.
  public: void Clear()
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    this->state->messageHistory.clear();
    this->state->messageCount = 0u;
  }

  /// \brief Return the number of messages received since subscription or clear.
  /// \return Number of messages received.
  public: size_t Count()
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    return this->state->messageCount;
  }

  /// \brief Read last message received without removing it.
  /// \throws std::runtime_error if there is no message to be read.
  /// \return Last message received.
  public: MessageT Last()
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    if (this->state->messageHistory.empty())
    {
      throw std::runtime_error("No messages to read");
    }
    return this->state->messageHistory.back();
  }

  /// \brief Read last message received.
  /// \note This is a destructive operation.
  /// \throws std::runtime_error if there is
  /// no message to be read.
  public: MessageT ReadLastMessage()
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    if (this->state->messageHistory.empty())
    {
      throw std::runtime_error("No messages to read");
    }
    MessageT message = std::move(this->state->messageHistory.back());
    this->state->messageHistory.pop_back();
    return message;
  }

  /// \brief Data shared with the subscriber callback.
  private: struct State
  {
    /// \brief Number of messages
    size_t messageCount{0u};

    /// \brief Number of messages to keep
    size_t messageHistoryDepth{0u};

    /// \brief Queue of messages
    std::deque<MessageT> messageHistory;

    /// \brief Condition for message arrival
    std::condition_variable messageArrival;

    /// \brief Mutex to protect message queue
    std::mutex mutex;
  };

  /// \brief Callback when a message is received
  /// \param[in] _state State to store the message in
  /// \param[in] _message Message
  private: static void OnMessage(State &_state, const MessageT &_message)
  {
    {
      std::lock_guard<std::mutex> lock(_state.mutex);
      _state.messageHistory.push_back(_message);
      if (_state.messageHistoryDepth > 0u)
      {
        if (_state.messageHistory.size() > _state.messageHistoryDepth)
        {
          _state.messageHistory.pop_front();
        }
      }
      ++_state.messageCount;
    }
    _state.messageArrival.notify_all();
  }

  /// \brief Flag to indicate if topic is subscribed or not
  private: bool subscribed{false};

  /// \brief Message state, shared with the subscriber callback so it
  /// outlives any callback still running when this object is destroyed.
  private: std::shared_ptr<State> state{std::make_shared<State>()};

  /// \brief Transport subscriber object. Declared last so it is destroyed
  /// first, which stops new messages before the rest is torn down.
  private: transport::Node::Subscriber subscriber;
};

#endif  // GZ_SIM_TEST_HELPERS_SUBSCRIPTION_HH
