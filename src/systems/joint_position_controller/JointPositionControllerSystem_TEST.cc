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

#include "JointPositionController.hh"

#include <gtest/gtest.h>

#include <sdf/Plugin.hh>


#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/EventManager.hh"

#include <gz/transport/parameters/Registry.hh>

#include "gz/sim/Types.hh"
#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/JointForceCmd.hh"
#include "gz/sim/components/JointPosition.hh"
#include "gz/sim/components/Name.hh"

#include "helpers/UnitTestUtil.hh"

using namespace gz;
using namespace sim;
using namespace systems;
using namespace test;

/// \brief Test topic name resolution for JointPositionController system
/// \param[in] _sdfString The SDF string to load
/// \param[in] _expectedTopicNames The expected resolved topic names
void TestTopicNames(const std::string &_sdfString,
  const JointPositionController::TopicNames &_expectedTopicNames)
{
  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity modelEntity;
  sdf::Plugin pluginSdf;

  LoadModelContext(_sdfString, ecm, eventMgr, modelEntity, pluginSdf);

  JointPositionController plugin;
  plugin.Configure(modelEntity, pluginSdf.Element(), ecm, eventMgr);

  const auto topics = plugin.ResolvedTopicNames();

  EXPECT_EQ(topics.cmdTopic, _expectedTopicNames.cmdTopic);
}

TEST(JointPositionControllerTest, AbsoluteTopicNames)
{
  // Incomplete sdf, only used to test topic resolution behavior
  const std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <topic>/test_cmd_pos</topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "/test_cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, RelativeTopicNames)
{
  // Incomplete sdf, only used to test topic resolution behavior
  const std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <topic>test_cmd_pos</topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "ns/test_cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, DefaultTopicNames)
{
  // Incomplete sdf, only used to test topic resolution behavior
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <use_actuator_msg>false</use_actuator_msg>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "ns/cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);

  // Incomplete sdf, only used to test topic resolution behavior
  sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <use_actuator_msg>true</use_actuator_msg>
            <actuator_number>1</actuator_number>
          </plugin>
        </model>
      </world>
    </sdf>)";

  expectedTopicNames.cmdTopic = "ns/actuators";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, CustomTopicNamesWithoutNs)
{
  // Verify that explicitly configured topic names remain unchanged when no
  // namespace is specified.
  // Incomplete sdf, only used to test topic resolution behavior
  const std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <topic>test_cmd_pos</topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "test_cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, DefaultTopicNamesWithoutNs)
{
  // Verify that the original default topic names are preserved when no
  // namespace is specified.
  // Incomplete sdf, only used to test topic resolution behavior
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <use_actuator_msg>false</use_actuator_msg>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic =
    "/model/joint_position_controller/joint/test_joint/0/cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);

  // Incomplete sdf, only used to test topic resolution behavior
  sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <use_actuator_msg>true</use_actuator_msg>
            <actuator_number>1</actuator_number>
          </plugin>
        </model>
      </world>
    </sdf>)";

  expectedTopicNames.cmdTopic = "/actuators";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, SubTopicNames)
{
  // Incomplete sdf, only used to test topic resolution behavior
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <sub_topic>/sub_topic</sub_topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "ns/sub_topic";
  TestTopicNames(sdfString, expectedTopicNames);

  // Incomplete sdf, only used to test topic resolution behavior
  sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <sub_topic>/sub_topic</sub_topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  expectedTopicNames.cmdTopic = "/model/joint_position_controller/sub_topic";
  TestTopicNames(sdfString, expectedTopicNames);
}


// -------------------------------------------------------------------------
// Regression test for issue #4455: when multiple <joint_name> entries are
// configured, the PID must evaluate ONCE per simulation step and the SAME
// force command must be applied to every joint. Previously Update() was
// called inside the per-joint loop, so iErr accumulated N times and the
// derivative term was zero for every joint after the first.
// -------------------------------------------------------------------------
TEST(JointPositionControllerTest, MultipleJointsSharePidResult4455)
{
  const std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='w'>
        <model name='m'>
          <link name='l0'/>
          <link name='l1'/>
          <link name='l2'/>
          <joint name='j_a' type='revolute'>
            <parent>l0</parent>
            <child>l1</child>
            <axis><xyz>0 0 1</xyz></axis>
          </joint>
          <joint name='j_b' type='revolute'>
            <parent>l1</parent>
            <child>l2</child>
            <axis><xyz>0 0 1</xyz></axis>
          </joint>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>j_a</joint_name>
            <joint_name>j_b</joint_name>
            <p_gain>1.0</p_gain>
            <i_gain>1.0</i_gain>
            <d_gain>1.0</d_gain>
            <i_max>1e9</i_max>
            <i_min>-1e9</i_min>
            <cmd_max>1e9</cmd_max>
            <cmd_min>-1e9</cmd_min>
          </plugin>
        </model>
      </world>
    </sdf>)";

  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity modelEntity = kNullEntity;
  sdf::Plugin pluginSdf;
  LoadModelContext(sdfString, ecm, eventMgr, modelEntity, pluginSdf);

  JointPositionController plugin;
  plugin.Configure(modelEntity, pluginSdf.Element(), ecm, eventMgr);

  // ConfigureParameters resolves <joint_name> entries into jointEntities.
  gz::transport::parameters::ParametersRegistry registry("test_registry_4455");
  plugin.ConfigureParameters(registry, ecm);

  Entity jointA = kNullEntity;
  Entity jointB = kNullEntity;
  ecm.Each<components::Joint, components::Name>(
      [&](const Entity &_e, const components::Joint *,
          const components::Name *_name) -> bool {
        if (_name->Data() == "j_a") { jointA = _e; }
        else if (_name->Data() == "j_b") { jointB = _e; }
        return true;
      });
  ASSERT_NE(kNullEntity, jointA);
  ASSERT_NE(kNullEntity, jointB);

  // Seed a non-zero joint position on j_a so error != 0 (the plugin reads
  // position from jointEntities[0] only; the setpoint defaults to 0).
  ecm.CreateComponent(jointA, components::JointPosition({1.0}));

  UpdateInfo info;
  info.dt = std::chrono::milliseconds(1);
  info.paused = false;

  plugin.PreUpdate(info, ecm);

  const auto *forceA = ecm.Component<components::JointForceCmd>(jointA);
  const auto *forceB = ecm.Component<components::JointForceCmd>(jointB);
  ASSERT_NE(nullptr, forceA);
  ASSERT_NE(nullptr, forceB);
  ASSERT_FALSE(forceA->Data().empty());
  ASSERT_FALSE(forceB->Data().empty());

  // With the bug, Update() is called twice: joint B sees iErr doubled and
  // dErr == 0 (pErrLast was overwritten by joint A). With the fix, both
  // joints receive the identical force command.
  EXPECT_DOUBLE_EQ(forceA->Data().front(), forceB->Data().front())
      << "issue #4455: PID is being updated once per joint; joint B received "
         "a different force than joint A.";
}
