/*
 * Copyright (C) 2026 Open Source Robotics Foundation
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
#ifndef GZ_SIM_TEST_HELPERS_REMOVEDSENSOR_HH_
#define GZ_SIM_TEST_HELPERS_REMOVEDSENSOR_HH_

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gz/transport/Node.hh>

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/TestFixture.hh"
#include "gz/sim/Util.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Sensor.hh"

namespace gz::sim::test
{
/// \brief Count the messages published on _topics, whatever their type.
class TopicCounter
{
  /// \brief Subscribe to _topics.
  public: explicit TopicCounter(const std::vector<std::string> &_topics)
  {
    for (const auto &topic : _topics)
    {
      EXPECT_TRUE(this->node.SubscribeRaw(topic,
          [this](const char *, const size_t, const transport::MessageInfo &)
          {
            ++this->count;
          })) << topic;
    }
  }

  /// \brief Messages received so far.
  public: std::atomic<std::size_t> count{0u};

  /// \brief Subscribes; unsubscribes when destroyed.
  private: transport::Node node;
};

/// \brief A sensor system must forget the sensors of a model removed while
/// none of its sensors had a subscriber: removed then, they must not keep
/// their publishers, nor publish to a later subscriber.
///
/// Loads _world, checks that the sensors of model _model publish to a
/// subscriber, drops the subscriber, removes the model, then subscribes
/// again: nothing may arrive.
/// \param[in] _world World file
/// \param[in] _model Name of the model whose sensors are checked
/// \param[in] _iterations Iterations to run in each phase, enough for a few
/// updates of the slowest sensor
inline void ExpectRemovedSensorsStopPublishing(const std::string &_world,
    const std::string &_model, unsigned int _iterations = 1000u)
{
  sim::TestFixture fixture(_world);

  std::vector<std::string> topics;
  std::atomic<bool> removeModel{false};
  fixture.OnPreUpdate(
      [&](const UpdateInfo &, EntityComponentManager &_ecm)
      {
        if (topics.empty())
        {
          _ecm.Each<components::Sensor, components::SensorTopic>(
              [&](const Entity &_entity, const components::Sensor *,
                  const components::SensorTopic *_topic)
              {
                const Entity model = topLevelModel(_entity, _ecm);
                const auto *name = _ecm.Component<components::Name>(model);
                if (name && name->Data() == _model)
                  topics.push_back(_topic->Data());
                return true;
              });
        }
        if (removeModel.exchange(false))
        {
          const Entity model = _ecm.EntityByComponents(
              components::Name(_model), components::Model());
          ASSERT_NE(kNullEntity, model);
          _ecm.RequestRemoveEntity(model, true);
        }
      }).Finalize();

  // Created, with their topics
  ASSERT_TRUE(fixture.Server()->Run(true, 10u, false));
  ASSERT_FALSE(topics.empty()) << "No sensor with a topic in " << _model;

  // They publish to a subscriber...
  {
    TopicCounter counter(topics);
    ASSERT_TRUE(fixture.Server()->Run(true, _iterations, false));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    ASSERT_GT(counter.count, 0u) << "The sensors of " << _model
                                 << " publish nothing";
  }

  // ...which is gone when the model is removed
  ASSERT_TRUE(fixture.Server()->Run(true, _iterations, false));
  removeModel = true;
  ASSERT_TRUE(fixture.Server()->Run(true, 10u, false));
  ASSERT_FALSE(removeModel);

  // A new subscriber to their topics gets nothing
  TopicCounter late(topics);
  ASSERT_TRUE(fixture.Server()->Run(true, _iterations, false));
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(0u, late.count) << "A removed sensor of " << _model
                            << " still publishes";
}
}  // namespace gz::sim::test

#endif
