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

#include <chrono>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gz/math/Helpers.hh>
#include <gz/msgs/double.pb.h>
#include <gz/transport/Node.hh>
#include <gz/transport/parameters/Registry.hh>
#include <sdf/Plugin.hh>

#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/JointForceCmd.hh"
#include "gz/sim/components/JointPosition.hh"
#include "gz/sim/components/JointVelocity.hh"
#include "gz/sim/components/JointVelocityCmd.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/Util.hh"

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

/// \brief Exercise the controller with prescribed feedback, without
/// physics changing the position or clearing the force command between steps.
class JointPositionDerivativeTest
    : public ::testing::Test
{
  /// \brief Load and configure the plugin with optional additional parameters.
  protected: void Initialize(const std::string &_options = "")
  {
    const std::string sdfString = R"(
      <sdf version='1.10'>
        <world name='default'>
          <model name='derivative_test'>
            <link name='link'/>
            <joint name='joint' type='universal'>
              <parent>world</parent>
              <child>link</child>
              <axis><xyz>1 0 0</xyz></axis>
              <axis2><xyz>0 1 0</xyz></axis2>
            </joint>
            <link name='follower'/>
            <joint name='second' type='universal'>
              <parent>world</parent>
              <child>follower</child>
              <axis><xyz>1 0 0</xyz></axis>
              <axis2><xyz>0 1 0</xyz></axis2>
            </joint>
            <plugin filename='gz-sim-joint-position-controller-system'
                    name='gz::sim::systems::JointPositionController'>
              <joint_name>joint</joint_name>
              <p_gain>2</p_gain>
              <i_gain>0</i_gain>
              <d_gain>3</d_gain>
              <cmd_min>-10</cmd_min>
              <cmd_max>10</cmd_max>
              <initial_position>1</initial_position>
              <topic>/derivative_test/cmd_pos</topic>)" + _options + R"(
            </plugin>
          </model>
        </world>
      </sdf>)";

    Entity model;
    sdf::Plugin pluginSdf;
    ASSERT_NO_FATAL_FAILURE(LoadModelContext(sdfString, this->ecm,
        this->eventMgr, model, pluginSdf));
    this->joint = this->ecm.EntityByComponents(components::Joint(),
        components::Name("joint"));
    ASSERT_NE(kNullEntity, this->joint);

    this->controller.Configure(model, pluginSdf.Element(), this->ecm,
        this->eventMgr);
    this->controller.ConfigureParameters(this->registry, this->ecm);

    // Deliberately give the other axis a different position.
    this->ecm.SetComponentData<components::JointPosition>(this->joint, {0, 5});
    this->info.dt = std::chrono::milliseconds(1);
    this->info.paused = false;
  }

  /// \brief Run one controller update with the current feedback.
  protected: void Step()
  {
    this->controller.PreUpdate(this->info, this->ecm);
  }

  /// \brief Check the force produced by the controller.
  protected: void ExpectForce(double _expected)
  {
    auto force = this->ecm.Component<components::JointForceCmd>(this->joint);
    ASSERT_NE(nullptr, force);
    ASSERT_FALSE(force->Data().empty());
    EXPECT_DOUBLE_EQ(_expected, force->Data()[0]);
  }

  protected: EntityComponentManager ecm;
  protected: EventManager eventMgr;
  protected: transport::parameters::ParametersRegistry registry{
      "/derivative_test/parameters"};
  protected: JointPositionController controller;
  protected: Entity joint{kNullEntity};
  protected: UpdateInfo info{};
};

/////////////////////////////////////////////////
TEST_F(JointPositionDerivativeTest, DerivativeOnErrorByDefault)
{
  ASSERT_NO_FATAL_FAILURE(this->Initialize());
  this->Step();
  this->ExpectForce(10);
  this->Step();
  this->ExpectForce(2);
  EXPECT_EQ(nullptr,
      this->ecm.Component<components::JointVelocity>(this->joint));
}

/////////////////////////////////////////////////
TEST_F(JointPositionDerivativeTest, DerivativeOnErrorExplicit)
{
  ASSERT_NO_FATAL_FAILURE(this->Initialize(
      "<derivative_on_measurement>false</derivative_on_measurement>"));
  this->Step();
  this->ExpectForce(10);
  this->Step();
  this->ExpectForce(2);
}

/////////////////////////////////////////////////
TEST_F(JointPositionDerivativeTest, MeasurementAvoidsTargetKick)
{
  using namespace std::chrono_literals;
  ASSERT_NO_FATAL_FAILURE(this->Initialize(
      "<derivative_on_measurement>true</derivative_on_measurement>"));
  this->ecm.SetComponentData<components::JointVelocity>(this->joint, {0, 100});
  this->Step();
  this->ExpectForce(2);

  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(
      this->controller.ResolvedTopicNames().cmdTopic);
  for (int i = 0; i < 500 && !pub.HasConnections(); ++i)
    std::this_thread::sleep_for(10ms);
  ASSERT_TRUE(pub.HasConnections());
  msgs::Double msg;
  double previousForce = 2.0;
  for (double target : {2.0, -1.0, 0.5})
  {
    msg.set_data(target);
    ASSERT_TRUE(pub.Publish(msg));
    const double expectedForce = 2.0 * target;

    // Check every update, including command delivery, for a D-term spike.
    bool received = false;
    for (int i = 0; i < 500 && !received; ++i)
    {
      this->Step();
      auto force = this->ecm.Component<components::JointForceCmd>(this->joint);
      ASSERT_NE(nullptr, force);
      ASSERT_FALSE(force->Data().empty());
      received = math::equal(force->Data()[0], expectedForce);
      if (!received)
      {
        EXPECT_DOUBLE_EQ(previousForce, force->Data()[0]);
        std::this_thread::sleep_for(10ms);
      }
    }
    ASSERT_TRUE(received);

    // Include the delivery step in the 20 updates at 1 kHz.
    for (int i = 1; i < 20; ++i)
    {
      this->Step();
      this->ExpectForce(expectedForce);
    }
    previousForce = expectedForce;
  }
}

/////////////////////////////////////////////////
TEST_F(JointPositionDerivativeTest, MeasurementDampingAndCommandLimits)
{
  ASSERT_NO_FATAL_FAILURE(this->Initialize(
      "<derivative_on_measurement>true</derivative_on_measurement>"));
  // Position stays fixed so finite differences cannot produce these forces.
  // The selected axis provides negative velocity feedback in both directions.
  for (const auto &[velocity, force] :
      std::vector<std::pair<double, double>>{
          {2, -4}, {-2, 8}, {100, -10}, {-100, 10}})
  {
    this->ecm.SetComponentData<components::JointVelocity>(
        this->joint, {velocity, 100});
    this->Step();
    this->ExpectForce(force);
  }
}

/////////////////////////////////////////////////
TEST_F(JointPositionDerivativeTest, MeasurementWaitsForVelocityAxis)
{
  ASSERT_NO_FATAL_FAILURE(this->Initialize(
      "<joint_index>1</joint_index>"
      "<derivative_on_measurement>true</derivative_on_measurement>"));
  this->ecm.RemoveComponent<components::JointPosition>(this->joint);
  this->info.paused = true;
  this->Step();
  EXPECT_EQ(nullptr,
      this->ecm.Component<components::JointVelocity>(this->joint));
  this->info.paused = false;
  this->Step();
  ASSERT_NE(nullptr,
      this->ecm.Component<components::JointPosition>(this->joint));
  this->ecm.SetComponentData<components::JointPosition>(this->joint, {5, 0});
  auto velocity = this->ecm.Component<components::JointVelocity>(this->joint);
  ASSERT_NE(nullptr, velocity);
  EXPECT_TRUE(velocity->Data().empty());
  EXPECT_EQ(nullptr,
      this->ecm.Component<components::JointForceCmd>(this->joint));
  this->Step();
  EXPECT_EQ(nullptr,
      this->ecm.Component<components::JointForceCmd>(this->joint));

  this->ecm.SetComponentData<components::JointVelocity>(this->joint, {100});
  this->Step();
  EXPECT_EQ(nullptr,
      this->ecm.Component<components::JointForceCmd>(this->joint));
  // The other axis already has a command from another controller.
  this->ecm.SetComponentData<components::JointForceCmd>(this->joint, {7, 0});
  this->ecm.SetComponentData<components::JointVelocity>(this->joint, {100, 2});
  this->Step();
  auto force = this->ecm.Component<components::JointForceCmd>(this->joint);
  ASSERT_NE(nullptr, force);
  ASSERT_EQ(2u, force->Data().size());
  EXPECT_DOUBLE_EQ(7, force->Data()[0]);
  EXPECT_DOUBLE_EQ(-4, force->Data()[1]);
}

/////////////////////////////////////////////////
TEST_F(JointPositionDerivativeTest, MeasurementIntegratesOncePerStep)
{
  ASSERT_NO_FATAL_FAILURE(this->Initialize(
      "<derivative_on_measurement>true</derivative_on_measurement>"
      "<joint_name>second</joint_name><cmd_offset>0.5</cmd_offset>"));
  const Entity second = this->ecm.EntityByComponents(components::Joint(),
      components::Name("second"));
  ASSERT_NE(kNullEntity, second);
  this->ecm.SetComponentData<components::JointVelocity>(this->joint, {0, 100});

  msgs::Double gain;
  gain.set_data(5);
  auto result = this->registry.SetParameter("JointPositionController." +
      scopedName(this->joint, this->ecm, ".", false) + ".i_gain", gain);
  ASSERT_EQ(transport::parameters::ParameterResultType::Success,
      result.ResultType());

  // Each 1 ms step integrates the position error, while offset stays constant.
  for (int i = 1; i <= 3; ++i)
  {
    this->Step();
    const double expected = 2.5 + 0.005 * i;
    this->ExpectForce(expected);
    const auto *force = this->ecm.Component<components::JointForceCmd>(second);
    ASSERT_NE(nullptr, force);
    ASSERT_EQ(2u, force->Data().size());
    EXPECT_DOUBLE_EQ(expected, force->Data()[0]);
    EXPECT_DOUBLE_EQ(0, force->Data()[1]);
  }
}

/////////////////////////////////////////////////
TEST_F(JointPositionDerivativeTest, VelocityCommandsIgnoreDerivativeOption)
{
  ASSERT_NO_FATAL_FAILURE(this->Initialize(
      "<derivative_on_measurement>true</derivative_on_measurement>"
      "<use_velocity_commands>true</use_velocity_commands>"));
  this->Step();
  auto velocity =
      this->ecm.Component<components::JointVelocityCmd>(this->joint);
  ASSERT_NE(nullptr, velocity);
  ASSERT_EQ(1u, velocity->Data().size());
  EXPECT_DOUBLE_EQ(10, velocity->Data()[0]);
  EXPECT_EQ(nullptr,
      this->ecm.Component<components::JointVelocity>(this->joint));
  EXPECT_EQ(nullptr,
      this->ecm.Component<components::JointForceCmd>(this->joint));
}
