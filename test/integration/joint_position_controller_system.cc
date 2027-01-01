/*
 * Copyright (C) 2020 Open Source Robotics Foundation
 * Copyright (C) 2023 Benjamin Perseghetti, Rudis Laboratories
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

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/double.pb.h>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/JointPosition.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"

#include "gz/sim/Server.hh"
#include "gz/sim/Util.hh"

#include "test_config.hh"

#include "../helpers/EnvTestFixture.hh"

#define TOL 1e-4

using namespace gz;
using namespace sim;

/// \brief Test fixture for JointPositionController system
class JointPositionControllerTestFixture
  : public InternalFixture<::testing::Test>
{
  /// \brief Enable position checks for joints by name.
  /// \param[in] _server Server instance.
  /// \param[in] _jointName Name of the joint.
  public: void EnableJointPosition(
      Server &_server, const std::string &_jointName)
  {
    auto ecm = _server.EcmScope();
    ASSERT_TRUE(ecm.Valid());
    ecm->Each<components::Joint, components::Name>(
        [&](const Entity &_joint,
            const components::Joint *,
            const components::Name *_name) -> bool
        {
          if (_name->Data() == _jointName)
          {
            if (!ecm->Component<components::JointPosition>(_joint))
            {
              ecm->CreateComponent(_joint, components::JointPosition());
            }
          }
          return true;
        });
  }

  /// \brief Get the current position of a joint.
  /// \param[in] _server Server instance.
  /// \param[in] _jointName Name or scoped name of the joint.
  /// \param[in] _modelName Optional parent model name.
  /// \return Vector of position values for the joint.
  public: std::vector<double> JointPosition(
      Server &_server,
      const std::string &_jointName,
      const std::string &_modelName = "")
  {
    auto ecm = _server.EcmScope();
    EXPECT_TRUE(ecm.Valid());
    if (!ecm.Valid())
      return {};

    Entity joint{kNullEntity};
    if (!_modelName.empty())
    {
      Entity model = ecm->EntityByComponents(
          components::Model(), components::Name(_modelName));
      EXPECT_NE(kNullEntity, model);
      if (model == kNullEntity)
        return {};

      auto entities = entitiesFromScopedName(_jointName, *ecm, model);
      EXPECT_FALSE(entities.empty());
      if (entities.empty())
        return {};

      joint = *entities.begin();
    }
    else
    {
      joint = ecm->EntityByComponents(
          components::Joint(), components::Name(_jointName));
    }

    EXPECT_NE(kNullEntity, joint);
    if (joint == kNullEntity)
      return {};

    auto posComp = ecm->Component<components::JointPosition>(joint);
    EXPECT_NE(nullptr, posComp);
    if (!posComp)
      return {};

    return posComp->Data();
  }
};

/////////////////////////////////////////////////
// Tests that the JointPositionController accepts joint position commands
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(JointPositionControllerTestFixture,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(JointPositionForceCommand))
{
  using namespace std::chrono_literals;

  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds",
      "joint_position_controller.sdf"));

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  const std::string jointName = "j1";

  this->EnableJointPosition(server, jointName);

  const std::size_t initIters = 10;
  server.Run(true, initIters, false);
  auto pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(0, pos.at(0), TOL);

  // Publish command and check that the joint position is set
  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(
      "/model/joint_position_controller_test/joint/j1/0/cmd_pos");

  const double targetPosition{2.0};
  msgs::Double msg;
  msg.set_data(targetPosition);

  pub.Publish(msg);
  // Wait for the message to be published
  std::this_thread::sleep_for(100ms);

  const std::size_t testIters = 1000;
  server.Run(true, testIters, false);

  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(targetPosition, pos.at(0), TOL);
}

/////////////////////////////////////////////////
// Tests that the JointPositionController accepts joint position commands
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(JointPositionControllerTestFixture,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(JointPositionActuatorsCommand))
{
  using namespace std::chrono_literals;

  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds",
      "joint_position_controller_actuators.sdf"));

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  const std::string jointName = "j1";

  this->EnableJointPosition(server, jointName);

  const std::size_t initIters = 10;
  server.Run(true, initIters, false);
  auto pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(0, pos.at(0), TOL);

  // Publish command and check that the joint position is set
  transport::Node node;
  auto pub = node.Advertise<msgs::Actuators>(
      "/actuators");

  const double targetPosition{1.0};
  msgs::Actuators msg;
  msg.add_position(targetPosition);

  pub.Publish(msg);
  // Wait for the message to be published
  std::this_thread::sleep_for(100ms);

  const std::size_t testIters = 3000;
  server.Run(true, testIters, false);

  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(targetPosition, pos.at(0), TOL);
}

/////////////////////////////////////////////////
// Tests that the JointPositionController accepts joint position commands
TEST_F(JointPositionControllerTestFixture,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(JointPositionVelocityCommand))
{
  using namespace std::chrono_literals;

  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds",
      "joint_position_controller_velocity.sdf"));

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  const std::string jointName = "j1";

  this->EnableJointPosition(server, jointName);

  // joint pos starts at 0
  const std::size_t initIters = 1;
  server.Run(true, initIters, false);
  auto pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(0, pos.at(0), TOL);

  // joint moves to initial_position at -2.0
  const std::size_t initPosIters = 1;
  server.Run(true, initPosIters, false);
  double expectedInitialPosition = -2.0;
  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(expectedInitialPosition, pos.at(0), TOL);

  // Publish command and check that the joint position is set
  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(
      "/model/joint_position_controller_test/joint/j1/0/cmd_pos");

  const double targetPosition{2.0};
  msgs::Double msg;
  msg.set_data(targetPosition);

  pub.Publish(msg);
  // Wait for the message to be published
  std::this_thread::sleep_for(1ms);

  const std::size_t testIters = 1;
  server.Run(true, testIters, false);

  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(targetPosition, pos.at(0), TOL);
}

/////////////////////////////////////////////////
// Tests that the JointPositionController accepts joint position
// sub_topic commands
TEST_F(JointPositionControllerTestFixture,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(
       JointPositionMultipleJointsSubTopicCommand))
{
  using namespace std::chrono_literals;

  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds",
      "joint_position_controller_multiple_joints_subtopic.sdf"));

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  const std::string jointName = "j1";

  this->EnableJointPosition(server, jointName);

  const std::size_t initIters = 10;
  server.Run(true, initIters, false);
  auto pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(0, pos.at(0), TOL);

  // Publish command and check that the joint position is set
  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(
      "/model/joint_position_controller_test/joints");

  const double targetPosition{2.0};
  msgs::Double msg;
  msg.set_data(targetPosition);

  pub.Publish(msg);
  // Wait for the message to be published
  std::this_thread::sleep_for(100ms);

  const std::size_t testIters = 1000;
  server.Run(true, testIters, false);

  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(targetPosition, pos.at(0), TOL);
}

/////////////////////////////////////////////////
// Tests that the JointPositionController commands joints in
// nested models.
TEST_F(JointPositionControllerTestFixture,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(
       JointPositionNestedModels))
{
  using namespace std::chrono_literals;

  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds",
      "joint_position_controller_nested_models.sdf"));

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  // model2 contains two joints with the same name, one is nested.
  const std::string modelName = "model2";
  const std::string jointName = "rotor_joint";
  const std::string scopedJointName = "model21::rotor_joint";

  this->EnableJointPosition(server, jointName);

  // joint pos starts at 0
  const std::size_t initIters = 1;
  server.Run(true, initIters, false);

  auto joint2Pos = this->JointPosition(server, jointName, modelName);
  auto joint21Pos = this->JointPosition(server, scopedJointName, modelName);
  ASSERT_FALSE(joint2Pos.empty());
  ASSERT_FALSE(joint21Pos.empty());
  EXPECT_NEAR(0, joint2Pos.at(0), TOL);
  EXPECT_NEAR(0, joint21Pos.at(0), TOL);

  // Publish command and check that the joint position is set
  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(
      "/model21/cmd_rotor");

  const double targetPosition{1.0};
  msgs::Double msg;
  msg.set_data(targetPosition);

  pub.Publish(msg);
  // Wait for the message to be published
  std::this_thread::sleep_for(100ms);

  const std::size_t testIters = 1000;
  server.Run(true, testIters, false);

  // joint2 should not move
  joint2Pos = this->JointPosition(server, jointName, modelName);
  ASSERT_FALSE(joint2Pos.empty());
  EXPECT_NEAR(0, joint2Pos.at(0), TOL);

  // joint21 should be at target position
  joint21Pos = this->JointPosition(server, scopedJointName, modelName);
  ASSERT_FALSE(joint21Pos.empty());
  EXPECT_NEAR(targetPosition, joint21Pos.at(0), TOL);
}

/////////////////////////////////////////////////
// Tests that the JointPositionController respects the maximum command
TEST_F(JointPositionControllerTestFixture,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(JointPositonVelocityCommandWithMax))
{
  using namespace std::chrono_literals;

  // Start server
  ServerConfig serverConfig;
  const auto sdfFile = common::joinPaths(PROJECT_SOURCE_PATH,
    "test", "worlds", "joint_position_controller_velocity.sdf");
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  const std::string jointName = "j2";

  this->EnableJointPosition(server, jointName);

  // joint pos starts at 0
  const std::size_t initIters = 1;
  server.Run(true, initIters, false);
  auto pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(0, pos.at(0), TOL);

  // joint moves to initial_position at -2.0
  const std::size_t initPosIters = 2;
  server.Run(true, initPosIters, false);
  double expectedInitialPosition = -2.0;
  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(expectedInitialPosition, pos.at(0), TOL);

  // Publish command and check that the joint position is set
  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(
      "/model/joint_position_controller_test_with_max/joint/j2/0/cmd_pos");

  const double targetPosition{2.0};
  msgs::Double msg;
  msg.set_data(targetPosition);

  int sleep{0};
  int maxSleep{30};
  for (; !pub.HasConnections() && sleep < maxSleep; ++sleep)
  {
    std::this_thread::sleep_for(100ms);
  }

  pub.Publish(msg);

  // Wait for the message to be published
  std::this_thread::sleep_for(1ms);

  const std::size_t testInitialIters = 1;
  server.Run(true, testInitialIters, false);

  // We should not have reached our target yet.
  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_GT(fabs(pos.at(0) - targetPosition), TOL);

  // Eventually reach target
  const std::size_t testIters = 1000;
  server.Run(true, testIters, false);
  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(pos.at(0), targetPosition, TOL);
}

/////////////////////////////////////////////////
TEST_F(JointPositionControllerTestFixture,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(ResetRestoresInitialPosition))
{
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
      "/test/worlds/joint_position_controller.sdf";
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(sdfFile);
  Server server(serverConfig);

  const std::string jointName = "j1";
  const std::string topic = "/model/joint_position_controller_test/joint/" +
      jointName + "/0/cmd_pos";

  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(topic);
  msgs::Double cmd;
  cmd.set_data(1.5);
  pub.Publish(cmd);
  server.Run(true, 1000, false);

  auto pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(pos.at(0), 1.5, TOL);

  server.ResetAll();
  server.Run(true, 1000, false);

  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(pos.at(0), 0.0, TOL);
}

/////////////////////////////////////////////////
TEST_F(JointPositionControllerTestFixture,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(ResetRestoresNonZeroInitialPosition))
{
  const std::string sdfStr = R"(
<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="default">
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <model name="joint_position_controller_test">
      <pose>0 0 0 0 0 0</pose>
      <link name="base_link">
        <inertial><mass>1.0</mass></inertial>
      </link>
      <link name="rotor_link">
        <pose>0 0 0.5 0 0 0</pose>
        <inertial><mass>0.1</mass></inertial>
      </link>
      <joint name="base_joint" type="fixed">
        <parent>world</parent>
        <child>base_link</child>
      </joint>
      <joint name="j1" type="revolute">
        <parent>base_link</parent>
        <child>rotor_link</child>
        <axis>
          <xyz>0 0 1</xyz>
          <dynamics><damping>0.1</damping></dynamics>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system"
              name="gz::sim::systems::JointPositionController">
        <joint_name>j1</joint_name>
        <p_gain>10.0</p_gain>
        <i_gain>1.0</i_gain>
        <d_gain>1.0</d_gain>
        <initial_position>0.4</initial_position>
      </plugin>
    </model>
  </world>
</sdf>)";

  ServerConfig serverConfig;
  serverConfig.SetSdfString(sdfStr);
  Server server(serverConfig);

  const std::string jointName = "j1";
  const std::string topic = "/model/joint_position_controller_test/joint/" +
      jointName + "/0/cmd_pos";

  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(topic);
  msgs::Double cmd;
  cmd.set_data(1.5);
  pub.Publish(cmd);
  server.Run(true, 1000, false);

  auto pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(pos.at(0), 1.5, TOL);

  server.ResetAll();
  server.Run(true, 1000, false);

  pos = this->JointPosition(server, jointName);
  ASSERT_FALSE(pos.empty());
  EXPECT_NEAR(pos.at(0), 0.4, TOL);
}
