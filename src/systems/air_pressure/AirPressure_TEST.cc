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

#include "AirPressure.hh"

#include <gtest/gtest.h>

#include <sdf/Plugin.hh>

#include "gz/sim/components/AirPressureSensor.hh"
#include "gz/sim/components/Sensor.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/SdfEntityCreator.hh"
#include "gz/sim/Util.hh"

#include "helpers/UnitTestUtil.hh"

using namespace gz;
using namespace sim;
using namespace systems;
using namespace test;

/// \brief Test topic name resolution for AirPressure system
/// \param[in] _sdfString The SDF string to load
/// \param[in] _expectedTopicNames The expected resolved topic names
void TestTopicName(const std::string &_sdfString,
      const std::string &_expectedTopicName)
{
  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity modelEntity;

  LoadModelContext(_sdfString, ecm, eventMgr, modelEntity);

  AirPressure plugin;

  UpdateInfo info;
  info.paused = true;
  plugin.PreUpdate(info, ecm);
  plugin.PostUpdate(info, ecm);
  plugin.PreUpdate(info, ecm);

  unsigned int count = 0;
  ecm.Each<components::AirPressureSensor, components::SensorTopic>(
      [&](const Entity &,
          const components::AirPressureSensor *,
          const components::SensorTopic *_topic)
      {
        EXPECT_EQ(_expectedTopicName, _topic->Data());
        ++count;
        return true;
      });
  EXPECT_EQ(1u, count);
}

TEST(AirPressureTest, AbsoluteTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="air_pressure_test_world">
      <model name="air_pressure_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_air_pressure" type="air_pressure">
            <topic>/test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "/test_sensor_topic");
}

TEST(AirPressureTest, RelativeTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="air_pressure_test_world">
      <model name="air_pressure_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_air_pressure" type="air_pressure">
            <topic>test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "ns/test_sensor_topic");
}

TEST(AirPressureTest, DefaultTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="air_pressure_test_world">
      <model name="air_pressure_model" namespace="ns">
        <link name="test_link">
          <sensor name="test_air_pressure" type="air_pressure">
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "ns/air_pressure");
}

TEST(AirPressureTest, TopicNamesWithoutNs)
{
  std::string sdfString = R"(
  <sdf version="1.10">
    <world name="air_pressure_test_world">
      <model name="air_pressure_model">
        <link name="test_link">
          <sensor name="test_air_pressure" type="air_pressure">
            <topic>test_sensor_topic</topic>
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "test_sensor_topic");

  sdfString = R"(
  <sdf version="1.10">
    <world name="air_pressure_test_world">
      <model name="air_pressure_model">
        <link name="test_link">
          <sensor name="test_air_pressure" type="air_pressure">
          </sensor>
        </link>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString,
    "model/air_pressure_model/link/test_link/"
    "sensor/test_air_pressure/air_pressure");
}

//////////////////////////////////////////////////
/// \brief Test frame ID resolution for an air pressure sensor.
/// \param[in] _sdfString The SDF string to load.
/// \param[in] _expectedFrameId The expected resolved frame ID.
void TestFrameId(const std::string &_sdfString,
    const std::string &_expectedFrameId)
{
  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity worldEntity{kNullEntity};

  LoadWorldContext(_sdfString, ecm, eventMgr, worldEntity);

  AirPressure plugin;
  UpdateInfo info;
  info.paused = true;
  plugin.PostUpdate(info, ecm);

  unsigned int count = 0;
  ecm.Each<components::AirPressureSensor>(
      [&](const Entity &_entity,
          const components::AirPressureSensor *) -> bool
      {
        EXPECT_EQ(_expectedFrameId, plugin.ResolvedFrameId(_entity));
        ++count;
        return true;
      });
  EXPECT_EQ(1u, count);
}

//////////////////////////////////////////////////
TEST(AirPressureTest, LegacyFrameIds)
{
  // Verify the default frame ID.
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>legacy</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString,
      "air_pressure_model::test_sensor_link::test_air_pressure");

  // Verify the relative frame ID.
  sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>legacy</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
              <frame_id>test_relative_frame_id</frame_id>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "test_relative_frame_id");

  // Verify the absolute frame ID.
  sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>legacy</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
              <frame_id>/test_absolute_frame_id</frame_id>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "test_absolute_frame_id");
}

//////////////////////////////////////////////////
TEST(AirPressureTest, LocalFrameIds)
{
  // Verify the default frame ID.
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>local</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "test_sensor_link");

  // Verify the relative frame ID.
  sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>local</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
              <frame_id>test_relative_frame_id</frame_id>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "test_relative_frame_id");

  // Verify the absolute frame ID.
  sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>local</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
              <frame_id>/test_absolute_frame_id</frame_id>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "test_absolute_frame_id");
}

//////////////////////////////////////////////////
TEST(AirPressureTest, NamespacedFrameIds)
{
  // Verify the default frame ID.
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>namespaced</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "ns/test_sensor_link");

  // Verify the relative frame ID.
  sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>namespaced</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
              <frame_id>test_relative_frame_id</frame_id>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "ns/test_relative_frame_id");

  // Verify the absolute frame ID.
  sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>namespaced</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
              <frame_id>/test_absolute_frame_id</frame_id>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "test_absolute_frame_id");
}

//////////////////////////////////////////////////
TEST(AirPressureTest, ScopedFrameIds)
{
  // Verify the default frame ID.
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>scoped</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString,
      "air_pressure_model/test_sensor_link");

  // Verify the relative frame ID.
  sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>scoped</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
              <frame_id>test_relative_frame_id</frame_id>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString,
      "air_pressure_model/test_relative_frame_id");

  // Verify the absolute frame ID.
  sdfString = R"(
    <sdf version='1.10'>
      <world name='air_pressure_test_world'>
        <gz:policies>
          <frame_ids>scoped</frame_ids>
        </gz:policies>
        <model name='air_pressure_model' namespace='ns'>
          <link name='test_sensor_link'>
            <sensor name='test_air_pressure' type='air_pressure'>
              <frame_id>/test_absolute_frame_id</frame_id>
            </sensor>
          </link>
        </model>
      </world>
    </sdf>)";

  TestFrameId(sdfString, "test_absolute_frame_id");
}
