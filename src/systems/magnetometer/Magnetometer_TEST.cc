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

#include "Magnetometer.hh"

#include <gtest/gtest.h>

#include <sdf/Plugin.hh>

#include "gz/sim/components/Magnetometer.hh"
#include "gz/sim/components/Sensor.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/SdfEntityCreator.hh"

#include "helpers/UnitTestUtil.hh"

using namespace gz;
using namespace sim;
using namespace systems;
using namespace test;

/// \brief Test topic name resolution for Magnetometer system
/// \param[in] _sdfString The SDF string to load
/// \param[in] _expectedTopicNames The expected resolved topic names
void TestTopicName(const std::string &_sdfString,
      const std::string &_expectedTopicName)
{
  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity worldEntity;

  LoadWorldContext(_sdfString, ecm, eventMgr, worldEntity);

  Magnetometer plugin;

  UpdateInfo info;
  info.paused = true;
  plugin.PreUpdate(info, ecm);
  plugin.PostUpdate(info, ecm);
  plugin.PreUpdate(info, ecm);

  unsigned int count = 0;
  ecm.Each<components::Magnetometer, components::SensorTopic>(
      [&](const Entity &,
          const components::Magnetometer *,
          const components::SensorTopic *_topic)
      {
        EXPECT_EQ(_expectedTopicName, _topic->Data());
        ++count;
        return true;
      });
  EXPECT_EQ(1u, count);
}

TEST(MagnetometerTest, AbsoluteTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="magnetometer_test_world">
      <model name="magnetometer_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_magnetometer" type="magnetometer">
            <topic>/test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "/test_sensor_topic");
}

TEST(MagnetometerTest, RelativeTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="magnetometer_test_world">
      <model name="magnetometer_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_magnetometer" type="magnetometer">
            <topic>test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "ns/test_sensor_topic");
}

TEST(MagnetometerTest, DefaultTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="magnetometer_test_world">
      <model name="magnetometer_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_magnetometer" type="magnetometer">
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "ns/magnetometer");
}

TEST(MagnetometerTest, TopicNamesWithoutNs)
{
  std::string sdfString = R"(
  <sdf version="1.10">
    <world name="magnetometer_test_world">
      <model name="magnetometer_model">
        <link name="test_link">
          <sensor name="test_magnetometer" type="magnetometer">
            <topic>test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "test_sensor_topic");

  sdfString = R"(
  <sdf version="1.10">
    <world name="magnetometer_test_world">
      <model name="magnetometer_model">
        <link name="test_link">
          <sensor name="test_magnetometer" type="magnetometer">
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString,
    "world/magnetometer_test_world/model/magnetometer_model/link/test_link/"
    "sensor/test_magnetometer/magnetometer");
}
