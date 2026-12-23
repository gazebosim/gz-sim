/*
 * Copyright (C) 2020 Open Source Robotics Foundation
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

#include <gz/msgs/twist.pb.h>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/math/Pose3.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Server.hh"
#include "test_config.hh"

#include "../helpers/EnvTestFixture.hh"

using namespace gz;
using namespace sim;
using namespace std::chrono_literals;

/// \brief Get the current pose of a model, or of one of its links.
/// \param[in] _ecm Entity component manager.
/// \param[in] _modelName Model name.
/// \param[in] _linkName Link name. Leave empty to get the pose of the model.
/// \return Pose of the model or link.
math::Pose3d currentPose(const EntityComponentManager &_ecm,
    const std::string &_modelName, const std::string &_linkName = "")
{
  auto id = _ecm.EntityByComponents(
    components::Model(),
    components::Name(_modelName));
  if (!_linkName.empty())
  {
    auto links = _ecm.ChildrenByComponents(id,
      components::Link(),
      components::Name(_linkName));
    id = links.empty() ? kNullEntity : links.front();
  }
  EXPECT_NE(kNullEntity, id);

  auto poseComp = _ecm.Component<components::Pose>(id);
  EXPECT_NE(nullptr, poseComp);
  return poseComp ? poseComp->Data() : math::Pose3d::Zero;
}

/// \brief Test VelocityControl system
class VelocityControlTest
  : public InternalFixture<::testing::TestWithParam<int>>
{
  /// \param[in] _sdfFile SDF file to load.
  /// \param[in] _cmdVelTopic Command velocity topic.
  protected: void TestPublishCmd(const std::string &_sdfFile,
                                 const std::string &_cmdVelTopic)
  {
    // Start server
    ServerConfig serverConfig;
    serverConfig.SetSdfFile(_sdfFile);

    Server server(serverConfig);
    EXPECT_FALSE(server.Running());
    EXPECT_FALSE(*server.Running(0));

    // Run server and check that vehicle didn't move
    server.Run(true, 1, false);
    math::Pose3d initialPose;
    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      initialPose = currentPose(*ecm, "vehicle_blue");
    }
    for (unsigned int i = 1; i < 1000; ++i)
    {
      server.Run(true, 1, false);
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      EXPECT_EQ(initialPose, currentPose(*ecm, "vehicle_blue")) << i;
    }

    // Publish command and check that vehicle moved
    transport::Node node;
    auto pub = node.Advertise<msgs::Twist>(_cmdVelTopic);

    msgs::Twist msg;

    // Avoid wheel slip by limiting acceleration (1 m/s^2)
    // and max velocity (0.5 m/s).
    // See <max_velocity< and <max_aceleration> parameters
    // in "/test/worlds/velocity_control.sdf".
    const double desiredLinVel = 10.5;
    const double desiredAngVel = 0.2;
    msgs::Set(msg.mutable_linear(),
              math::Vector3d(desiredLinVel, 0, 0));
    msgs::Set(msg.mutable_angular(),
              math::Vector3d(0.0, 0, desiredAngVel));
    pub.Publish(msg);

    // Give some time for message to be received
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    server.Run(true, 1, false);
    math::Pose3d prevPose;
    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      prevPose = currentPose(*ecm, "vehicle_blue");
    }

    // verify that the vehicle is moving in +x and rotating towards +y
    for (unsigned int i = 1001; i < 4000; ++i)
    {
      server.Run(true, 1, false);
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      const math::Pose3d pose = currentPose(*ecm, "vehicle_blue");
      EXPECT_GT(pose.Pos().X(), prevPose.Pos().X()) << i;
      EXPECT_GT(pose.Pos().Y(), prevPose.Pos().Y()) << i;
      EXPECT_NEAR(pose.Pos().Z(), prevPose.Pos().Z(), 1e-5);
      EXPECT_NEAR(pose.Rot().Euler().X(),
          prevPose.Rot().Euler().X(), 1e-5) << i;
      EXPECT_NEAR(pose.Rot().Euler().Y(),
          prevPose.Rot().Euler().Y(), 1e-5) << i;
      EXPECT_GT(pose.Rot().Euler().Z(), prevPose.Rot().Euler().Z()) << i;
      prevPose = pose;
    }
  }

  /// \param[in] _sdfFile SDF file to load.
  /// \param[in] _modelName Model name.
  /// \param[in] _cmdVelTopic Command velocity topic.
  protected: void TestPublishLinkCmd(const std::string &_sdfFile,
                                 const std::string &_modelName,
                                 const std::string &_cmdVelTopic)
  {
    // Start server
    ServerConfig serverConfig;
    serverConfig.SetSdfFile(_sdfFile);

    // currently only tpe supports link velocity cmds
    serverConfig.SetPhysicsEngine("gz-physics-tpe-plugin");

    Server server(serverConfig);
    EXPECT_FALSE(server.Running());
    EXPECT_FALSE(*server.Running(0));

    // Run server and check that vehicle didn't move
    server.Run(true, 1, false);
    math::Pose3d initialModelPose;
    math::Pose3d initialLinkPose;
    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      initialModelPose = currentPose(*ecm, _modelName);
      initialLinkPose = currentPose(*ecm, _modelName, "caster");
    }
    for (unsigned int i = 1; i < 1000; ++i)
    {
      server.Run(true, 1, false);
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      EXPECT_EQ(initialModelPose, currentPose(*ecm, _modelName)) << i;
      EXPECT_EQ(initialLinkPose,
          currentPose(*ecm, _modelName, "caster")) << i;
    }

    // Publish command and check that link moved
    transport::Node node;
    auto pub = node.Advertise<msgs::Twist>(_cmdVelTopic);

    msgs::Twist msg;

    const double desiredLinVel = 10.5;
    const double desiredAngVel = 0.2;
    msgs::Set(msg.mutable_linear(),
              math::Vector3d(desiredLinVel, 0, 0));
    msgs::Set(msg.mutable_angular(),
              math::Vector3d(0.0, 0, desiredAngVel));
    pub.Publish(msg);

    // Give some time for message to be received
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    server.Run(true, 1, false);
    math::Pose3d prevLinkPose;
    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      prevLinkPose = currentPose(*ecm, _modelName, "caster");
    }

    for (unsigned int i = 1001; i < 4000; ++i)
    {
      server.Run(true, 1, false);
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());

      // verify that the model is stationary
      EXPECT_EQ(initialModelPose, currentPose(*ecm, _modelName)) << i;

      // verify that the link is moving in +x and rotating about its origin
      const math::Pose3d linkPose = currentPose(*ecm, _modelName, "caster");
      EXPECT_GT(linkPose.Pos().X(), prevLinkPose.Pos().X()) << i;
      EXPECT_NEAR(linkPose.Pos().Y(), prevLinkPose.Pos().Y(), 1e-5);
      EXPECT_NEAR(linkPose.Pos().Z(), prevLinkPose.Pos().Z(), 1e-5);
      EXPECT_NEAR(linkPose.Rot().Euler().X(),
          prevLinkPose.Rot().Euler().X(), 1e-5) << i;
      EXPECT_NEAR(linkPose.Rot().Euler().Y(),
          prevLinkPose.Rot().Euler().Y(), 1e-5) << i;
      EXPECT_GT(linkPose.Rot().Euler().Z(),
          prevLinkPose.Rot().Euler().Z()) << i;
      prevLinkPose = linkPose;
    }
  }
};

/////////////////////////////////////////////////
// See: https://github.com/gazebosim/gz-sim/issues/1175
// See: https://github.com/gazebosim/gz-sim/issues/630
TEST_P(VelocityControlTest, GZ_UTILS_TEST_ENABLED_ONLY_ON_LINUX(PublishCmd))
{
  TestPublishCmd(
      std::string(PROJECT_SOURCE_PATH) + "/test/worlds/velocity_control.sdf",
      "/model/vehicle_blue/cmd_vel");
}

/////////////////////////////////////////////////
TEST_P(VelocityControlTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(PublishLinkCmd))
{
  TestPublishLinkCmd(
      std::string(PROJECT_SOURCE_PATH) + "/test/worlds/velocity_control.sdf",
      "vehicle_blue", "/model/vehicle_blue/link/caster/cmd_vel");
}

/////////////////////////////////////////////////
TEST_P(VelocityControlTest,
  GZ_UTILS_TEST_DISABLED_ON_WIN32(PublishLinkCmdWithLinkElement))
{
  TestPublishLinkCmd(
      std::string(PROJECT_SOURCE_PATH) + "/test/worlds/velocity_control.sdf",
      "vehicle_red", "/model/vehicle_red/link/caster/cmd_vel");
}

// Run multiple times
INSTANTIATE_TEST_SUITE_P(ServerRepeat, VelocityControlTest,
    ::testing::Range(1, 2));
