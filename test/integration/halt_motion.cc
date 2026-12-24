/*
 * Copyright (C) 2021 Open Source Robotics Foundation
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

#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/HaltMotion.hh"
#include "gz/sim/Server.hh"
#include "gz/sim/SystemLoader.hh"
#include "test_config.hh"

#include "../helpers/EnvTestFixture.hh"

#define tol 10e-4

using namespace gz;
using namespace sim;
using namespace std::chrono_literals;

/// \brief Test DiffDrive system
class HaltMotionTest : public InternalFixture<::testing::TestWithParam<int>>
{
  /// \param[in] _sdfFile SDF file to load.
  /// \param[in] _cmdVelTopic Command velocity topic.
  /// \param[in] _odomTopic Odometry topic.
  protected: void TestPublishCmd(const std::string &_sdfFile,
                                 const std::string &_cmdVelTopic)
  {
    // Start server
    ServerConfig serverConfig;
    serverConfig.SetSdfFile(_sdfFile);

    Server server(serverConfig);
    EXPECT_FALSE(server.Running());
    EXPECT_FALSE(*server.Running(0));

    // Find the vehicle and add the halt motion component, disabled for now
    Entity vehicle{kNullEntity};
    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      const auto vehicles = ecm->EntitiesByComponents(
        components::Model(), components::Name("vehicle"));
      ASSERT_EQ(1u, vehicles.size());
      vehicle = vehicles.front();
      ecm->CreateComponent(vehicle, components::HaltMotion(false));
    }

    // Step one iteration at a time and record the vehicle pose after each
    std::vector<math::Pose3d> poses;
    auto runAndRecordPoses = [&](std::size_t _iterations)
    {
      for (std::size_t i = 0; i < _iterations; ++i)
      {
        ASSERT_TRUE(server.Run(true, 1, false));
        auto ecm = server.EcmScope();
        ASSERT_TRUE(ecm.Valid());
        auto poseComp = ecm->Component<components::Pose>(vehicle);
        ASSERT_NE(nullptr, poseComp);
        poses.push_back(poseComp->Data());
      }
    };

    // Run server and check that vehicle didn't move
    runAndRecordPoses(1000);

    EXPECT_EQ(1000u, poses.size());

    for (const auto &pose : poses)
    {
      EXPECT_EQ(poses[0], pose);
    }

    // Publish command and check that vehicle moved
    transport::Node node;
    auto pub = node.Advertise<msgs::Twist>(_cmdVelTopic);

    msgs::Twist msg;

    const double desiredLinVel = 10.5;
    msgs::Set(msg.mutable_linear(),
              math::Vector3d(desiredLinVel, 0, 0));
    msgs::Set(msg.mutable_angular(),
              math::Vector3d(0.0, 0, 0));
    pub.Publish(msg);

    runAndRecordPoses(1000);

    msgs::Set(msg.mutable_linear(),
              math::Vector3d(0, 0, 0));
    msgs::Set(msg.mutable_angular(),
              math::Vector3d(0.0, 0, 0));
    pub.Publish(msg);

    runAndRecordPoses(2000);

    // Poses for 4s
    ASSERT_EQ(4000u, poses.size());

    // Halt the vehicle's motion
    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      auto haltMotionComp = ecm->Component<components::HaltMotion>(vehicle);
      ASSERT_NE(nullptr, haltMotionComp);
      haltMotionComp->Data() = true;
    }

    runAndRecordPoses(1000);

    msgs::Set(msg.mutable_linear(),
              math::Vector3d(desiredLinVel, 0, 0));
    msgs::Set(msg.mutable_angular(),
              math::Vector3d(0.0, 0, 0));
    pub.Publish(msg);

    runAndRecordPoses(4000);

    EXPECT_EQ(9000u, poses.size());

    for (uint64_t i = 4001; i < poses.size(); ++i)
    {
      EXPECT_EQ(poses[3999], poses[i]);
    }
  }
};

/////////////////////////////////////////////////
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_P(HaltMotionTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(PublishCmd))
{
  TestPublishCmd(
      std::string(PROJECT_SOURCE_PATH) + "/test/worlds/diff_drive.sdf",
      "/model/vehicle/cmd_vel");
}

// Run multiple times
INSTANTIATE_TEST_SUITE_P(ServerRepeat, HaltMotionTest,
    ::testing::Range(1, 2));
