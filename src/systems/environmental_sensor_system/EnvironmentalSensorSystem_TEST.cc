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

#include "EnvironmentalSensorSystem.hh"

#include <gtest/gtest.h>

#include <sdf/Plugin.hh>

#include <gz/common/StringUtils.hh>
#include <gz/sensors/Util.hh>

#include "gz/sim/components/CustomSensor.hh"
#include "gz/sim/components/Sensor.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/SdfEntityCreator.hh"

#include "helpers/UnitTestUtil.hh"

using namespace gz;
using namespace sim;
using namespace systems;
using namespace test;

/// \brief Test topic name resolution for EnvironmentalSensorSystem
/// \param[in] _sdfString The SDF string to load
/// \param[in] _expectedTopicNames The expected resolved topic names
void TestTopicName(const std::string &_sdfString,
      const std::string &_expectedTopicName)
{
  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity modelEntity;

  LoadModelContext(_sdfString, ecm, eventMgr, modelEntity);

  EnvironmentalSensorSystem plugin;

  UpdateInfo info;
  info.paused = true;
  plugin.PreUpdate(info, ecm);
  plugin.PostUpdate(info, ecm);

  unsigned int count = 0;
  ecm.Each<components::CustomSensor, components::SensorTopic>(
      [&](const Entity &,
          const components::CustomSensor *_sensor,
          const components::SensorTopic *_topic)
      {
        const auto type = gz::sensors::customType(_sensor->Data());

        if (common::StartsWith(type, "environmental_sensor/"))
        {
          EXPECT_EQ(_expectedTopicName, _topic->Data());
          ++count;
        }

        return true;
      });
  EXPECT_EQ(1u, count);
}

TEST(EnvironmentalSensorSystemTest, AbsoluteTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="env_sensor_test_world">
      <model name="env_sensor_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_env_sensor" type="custom"
                  gz:type="environmental_sensor/humidity">
            <topic>/test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "/test_sensor_topic");
}

TEST(EnvironmentalSensorSystemTest, RelativeTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="env_sensor_test_world">
      <model name="env_sensor_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_env_sensor" type="custom"
                  gz:type="environmental_sensor/humidity">
            <topic>test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "ns/test_sensor_topic");
}

TEST(EnvironmentalSensorSystemTest, DefaultTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="env_sensor_test_world">
      <model name="env_sensor_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_env_sensor" type="custom"
                  gz:type="environmental_sensor/humidity">
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "ns/environmental_sensor/humidity");
}

TEST(EnvironmentalSensorSystemTest, TopicNamesWithoutNs)
{
  std::string sdfString = R"(
  <sdf version="1.10">
    <world name="env_sensor_test_world">
      <model name="env_sensor_model">
        <link name="test_link">
          <sensor name="test_env_sensor" type="custom"
                  gz:type="environmental_sensor/humidity">
            <topic>test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "test_sensor_topic");

  sdfString = R"(
  <sdf version="1.10">
    <world name="env_sensor_test_world">
      <model name="env_sensor_model">
        <link name="test_link">
          <sensor name="test_env_sensor" type="custom"
                  gz:type="environmental_sensor/humidity">
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString,
    "model/env_sensor_model/link/test_link/sensor/test_env_sensor/"
    "environmental_sensor/humidity");
}
