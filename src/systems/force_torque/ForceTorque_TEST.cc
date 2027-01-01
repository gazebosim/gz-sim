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

#include "ForceTorque.hh"

#include <gtest/gtest.h>

#include <sdf/Plugin.hh>

#include "gz/sim/components/ForceTorque.hh"
#include "gz/sim/components/Sensor.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/SdfEntityCreator.hh"

#include "helpers/UnitTestUtil.hh"

using namespace gz;
using namespace sim;
using namespace systems;
using namespace test;

/// \brief Test topic name resolution for ForceTorque system
/// \param[in] _sdfString The SDF string to load
/// \param[in] _expectedTopicNames The expected resolved topic names
void TestTopicName(const std::string &_sdfString,
      const std::string &_expectedTopicName)
{
  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity modelEntity;

  LoadModelContext(_sdfString, ecm, eventMgr, modelEntity);

  ForceTorque plugin;

  UpdateInfo info;
  info.paused = true;
  plugin.PreUpdate(info, ecm);
  plugin.Update(info, ecm);
  plugin.PreUpdate(info, ecm);

  unsigned int count = 0;
  ecm.Each<components::ForceTorque, components::SensorTopic>(
      [&](const Entity &,
          const components::ForceTorque *,
          const components::SensorTopic *_topic)
      {
        EXPECT_EQ(_expectedTopicName, _topic->Data());
        ++count;
        return true;
      });
  EXPECT_EQ(1u, count);
}

TEST(ForceTorqueTest, AbsoluteTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="force_torque_test_world">
      <model name="force_torque_model" namespace="ns">
        <link name="test_link"/>
        <link name="test_child_link"/>
        <joint name="test_joint" type="fixed">
          <parent>test_link</parent>
          <child>test_child_link</child>
          <sensor name="test_force_torque" type="force_torque">
            <topic>/test_sensor_topic</topic>
          </sensor>
        </joint>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "/test_sensor_topic");
}

TEST(ForceTorqueTest, RelativeTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="force_torque_test_world">
      <model name="force_torque_model" namespace="ns">
        <link name="test_link"/>
        <link name="test_child_link"/>
        <joint name="test_joint" type="fixed">
          <parent>test_link</parent>
          <child>test_child_link</child>
          <sensor name="test_force_torque" type="force_torque">
            <topic>test_sensor_topic</topic>
          </sensor>
        </joint>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "ns/test_sensor_topic");
}

TEST(ForceTorqueTest, DefaultTopicName)
{
  const std::string sdfString = R"(
  <sdf version="1.10">
    <world name="force_torque_test_world">
      <model name="force_torque_model" namespace="ns">
        <link name="test_link"/>
        <link name="test_child_link"/>
        <joint name="test_joint" type="fixed">
          <parent>test_link</parent>
          <child>test_child_link</child>
          <sensor name="test_force_torque" type="force_torque">
          </sensor>
        </joint>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "ns/forcetorque");
}

TEST(ForceTorqueTest, TopicNamesWithoutNs)
{
  std::string sdfString = R"(
  <sdf version="1.10">
    <world name="force_torque_test_world">
      <model name="force_torque_model">
        <link name="test_link"/>
        <link name="test_child_link"/>
        <joint name="test_joint" type="fixed">
          <parent>test_link</parent>
          <child>test_child_link</child>
          <sensor name="test_force_torque" type="force_torque">
            <topic>test_sensor_topic</topic>
          </sensor>
        </joint>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString, "test_sensor_topic");

  sdfString = R"(
  <sdf version="1.10">
    <world name="force_torque_test_world">
      <model name="force_torque_model">
        <link name="test_link"/>
        <link name="test_child_link"/>
        <joint name="test_joint" type="fixed">
          <parent>test_link</parent>
          <child>test_child_link</child>
          <sensor name="test_force_torque" type="force_torque">
          </sensor>
        </joint>
      </model>
    </world>
  </sdf>)";

  TestTopicName(sdfString,
    "model/force_torque_model/joint/test_joint/"
    "sensor/test_force_torque/forcetorque");
}
