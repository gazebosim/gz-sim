/*
 * Copyright (C) 2018 Open Source Robotics Foundation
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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/twist.pb.h>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/math/Pose3.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/Server.hh"
#include "gz/sim/SystemLoader.hh"
#include "test_config.hh"

#include "../helpers/Relay.hh"
#include "../helpers/Subscription.hh"
#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Subscription.hh"
#include "../helpers/Util.hh"

#define tol 10e-4

using namespace gz;
using namespace sim;
using namespace std::chrono_literals;

/// \brief Test DiffDrive system
class DiffDriveTest : public InternalFixture<::testing::TestWithParam<int>>
{
  /// \param[in] _sdfFile SDF file to load.
  /// \param[in] _cmdVelTopic Command velocity topic.
  /// \param[in] _odomTopic Odometry topic.
  protected: void TestPublishCmd(const std::string &_sdfFile,
                                 const std::string &_cmdVelTopic,
                                 const std::string &_odomTopic)
  {
    /// \param[in] forward If forward is true, the 'max_acceleration'
    // and 'max_velocity' properties are tested, as the movement
    // is forward, otherwise 'min_acceleration' and 'min_velocity'
    // properties are tested.
    auto testCmdVel = [&](bool forward){
      // Start server
      ServerConfig serverConfig;
      serverConfig.SetSdfFile(_sdfFile);

      Server server(serverConfig);
      EXPECT_FALSE(server.Running());
      EXPECT_FALSE(*server.Running(0));

      // Create a system that records the vehicle poses
      test::Relay testSystem;

      std::vector<math::Pose3d> poses;
      testSystem.OnPostUpdate([&poses](const UpdateInfo &,
        const EntityComponentManager &_ecm)
        {
          auto id = _ecm.EntityByComponents(
            components::Model(),
            components::Name("vehicle"));
          EXPECT_NE(kNullEntity, id);

          auto poseComp = _ecm.Component<components::Pose>(id);
          ASSERT_NE(nullptr, poseComp);

          poses.push_back(poseComp->Data());
        });
      server.AddSystem(testSystem.systemPtr);

      // Run server and check that vehicle didn't move
      server.Run(true, 1000, false);

      EXPECT_EQ(1000u, poses.size());

      for (const auto &pose : poses)
      {
        EXPECT_EQ(poses[0], pose);
      }

      // Get odometry messages
      double period{1.0 / 50.0};
      double lastMsgTime{1.0};
      std::vector<math::Pose3d> odomPoses;
      std::function<void(const msgs::Odometry &)> odomCb =
        [&](const msgs::Odometry &_msg)
        {
          ASSERT_TRUE(_msg.has_header());
          ASSERT_TRUE(_msg.header().has_stamp());

          double msgTime =
              static_cast<double>(_msg.header().stamp().sec()) +
              static_cast<double>(_msg.header().stamp().nsec()) * 1e-9;

          EXPECT_DOUBLE_EQ(msgTime, lastMsgTime + period);
          lastMsgTime = msgTime;

          odomPoses.push_back(msgs::Convert(_msg.pose()));
        };

      // Publish command and check that vehicle moved
      transport::Node node;
      auto pub = node.Advertise<msgs::Twist>(_cmdVelTopic);
      node.Subscribe(_odomTopic, odomCb);

      msgs::Twist msg;

      // Avoid wheel slip by limiting acceleration (1 m/s^2)
      // and max velocity (0.5 m/s).
      // See <max_velocity> and <max_aceleration> parameters
      // in "/test/worlds/diff_drive.sdf".
      // See <min_velocity>, <min_aceleration>, <min_jerk> and
      // <max_jerk> parameters in "/test/worlds/diff_drive.sdf".
      test::Relay velocityRamp;
      const int movementDirection = (forward ? 1 : -1);
      double desiredLinVel = movementDirection * 10.5;
      double desiredAngVel = 0.2;
      velocityRamp.OnPreUpdate(
          [&](const UpdateInfo &/*_info*/,
              const EntityComponentManager &)
          {
            msgs::Set(msg.mutable_linear(),
                      math::Vector3d(desiredLinVel, 0, 0));
            msgs::Set(msg.mutable_angular(),
                      math::Vector3d(0.0, 0, desiredAngVel));
            pub.Publish(msg);
          });

      server.AddSystem(velocityRamp.systemPtr);

      server.Run(true, 3000, false);

      // Poses for 4s
      ASSERT_EQ(4000u, poses.size());

      int sleep = 0;
      int maxSleep = 30;
      for (; odomPoses.size() < 150 && sleep < maxSleep; ++sleep)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      ASSERT_NE(maxSleep, sleep);

      // Odometry calculates the pose of a point that is located half way
      // between the two wheels, not the origin of the model. For example,
      // if the vehicle is commanded to rotate in place, the vehicle will
      // rotate about the point half way between the two wheels, thus,
      // the odometry position will remain zero.
      // However, since the model origin is offset, the model position will
      // change. To find the final pose of the model, we have to do the
      // following similarity transformation
      math::Pose3d tOdomModel(0.554283, 0, -0.325, 0, 0, 0);
      auto finalModelFramePose =
          tOdomModel * odomPoses.back() * tOdomModel.Inverse();

      // Odom for 3s
      ASSERT_FALSE(odomPoses.empty());
      EXPECT_EQ(150u, odomPoses.size());

      auto expectedLowerPosition =
          (forward ? poses[0].Pos() : poses[3999].Pos());
      auto expectedGreaterPosition =
          (forward ? poses[3999].Pos() : poses[0].Pos());

      EXPECT_LT(expectedLowerPosition.X(), expectedGreaterPosition.X());
      EXPECT_LT(expectedLowerPosition.Y(), expectedGreaterPosition.Y());
      EXPECT_NEAR(expectedLowerPosition.Z(), expectedGreaterPosition.Z(), tol);
      EXPECT_NEAR(poses[0].Rot().X(), poses[3999].Rot().X(), tol);
      EXPECT_NEAR(poses[0].Rot().Y(), poses[3999].Rot().Y(), tol);
      EXPECT_LT(poses[0].Rot().Z(), poses[3999].Rot().Z());

      // The value from odometry will be close, but not exactly the ground truth
      // pose of the robot model. This is partially due to throttling the
      // odometry publisher, partially due to a frame difference between the
      // odom frame and the model frame, and partially due to wheel slip.
      EXPECT_NEAR(poses[1020].Pos().X(), odomPoses[0].Pos().X(), 1e-2);
      EXPECT_NEAR(poses[1020].Pos().Y(), odomPoses[0].Pos().Y(), 1e-2);
      EXPECT_NEAR(poses.back().Pos().X(), finalModelFramePose.Pos().X(), 1e-2);
      EXPECT_NEAR(poses.back().Pos().Y(), finalModelFramePose.Pos().Y(), 1e-2);

      // Verify velocity and acceleration boundaries.
      // Moving time.
      double t = 3.0;
      double d = poses[3999].Pos().Distance(poses[0].Pos());
      double v0 = 0;
      double v = d / t;
      double a = (v - v0) / t;

      EXPECT_LT(v, 0.5);
      EXPECT_LT(a, 1);
      EXPECT_GT(v, -0.5);
      EXPECT_GT(a, -1);

    };

  testCmdVel(true /*test forward movement*/);
  testCmdVel(false /*test backward movement*/);
  }

  /// \param[in] _sdfFile SDF file to load.
  /// \param[in] _cmdVelTopic Command velocity topic.
  /// \param[in] _odomTopic Odometry topic.
  /// \param[in] _enableTopic Enable topic.
  /// \param[in] _odomPubFreq Odometry publish frequency.
  protected: void TestEnableDisableCmd(const std::string &_sdfFile,
                                 const std::string &_cmdVelTopic,
                                 const std::string &_odomTopic,
                                 const std::string &_enableTopic,
                                 const double _odomPubFreq)
  {
    // Start server
    ServerConfig serverConfig;
    serverConfig.SetSdfFile(_sdfFile);

    Server server(serverConfig);
    EXPECT_FALSE(server.Running());
    EXPECT_FALSE(*server.Running(0));

    server.SetUpdatePeriod(0ns);

    // Create a system that records the vehicle poses
    test::Relay testSystem;

    std::vector<math::Pose3d> poses;
    testSystem.OnPostUpdate([&poses](const UpdateInfo &,
      const EntityComponentManager &_ecm)
      {
        auto id = _ecm.EntityByComponents(
          components::Model(),
          components::Name("vehicle"));
        EXPECT_NE(kNullEntity, id);

        auto poseComp = _ecm.Component<components::Pose>(id);
        ASSERT_NE(nullptr, poseComp);

        poses.push_back(poseComp->Data());
      });
    server.AddSystem(testSystem.systemPtr);

    // Run server and check that vehicle didn't move
    server.Run(true, 1000, false);

    EXPECT_EQ(1000u, poses.size());

    for (const auto &pose : poses)
    {
      EXPECT_EQ(poses[0], pose);
    }

    // Publish command and check that vehicle moved
    double period = 1.0 / _odomPubFreq;
    double lastMsgTime{1.0};
    std::vector<math::Pose3d> odomPoses;
    std::function<void(const msgs::Odometry &)> odomCb =
      [&](const msgs::Odometry &_msg)
      {
        ASSERT_TRUE(_msg.has_header());
        ASSERT_TRUE(_msg.header().has_stamp());

        double msgTime =
            static_cast<double>(_msg.header().stamp().sec()) +
            static_cast<double>(_msg.header().stamp().nsec()) * 1e-9;

        EXPECT_DOUBLE_EQ(msgTime, lastMsgTime + period);
        lastMsgTime = msgTime;

        odomPoses.push_back(msgs::Convert(_msg.pose()));
      };

    transport::Node node;
    auto pub = node.Advertise<msgs::Twist>(_cmdVelTopic);
    node.Subscribe(_odomTopic, odomCb);

    msgs::Twist msg;
    msgs::Set(msg.mutable_linear(), math::Vector3d(0.5, 0, 0));
    msgs::Set(msg.mutable_angular(), math::Vector3d(0.0, 0, 0.0));

    pub.Publish(msg);

    server.Run(true, 3000, false);

    // Poses for 4s
    EXPECT_EQ(4000u, poses.size());

    // Disable controller
    auto pub_enable = node.Advertise<msgs::Boolean>(_enableTopic);

    msgs::Boolean msg_enable;
    msg_enable.set_data(false);

    pub_enable.Publish(msg_enable);

    // Run for 2s and expect no movement
    server.Run(true, 2000, false);

    EXPECT_EQ(6000u, poses.size());

    // Re-enable controller
    msg_enable.set_data(true);

    pub_enable.Publish(msg_enable);

    pub.Publish(msg);

    // Run for 2s and expect movement again
    server.Run(true, 2000, false);

    EXPECT_EQ(8000u, poses.size());

    int sleep = 0;
    int maxSleep = 70;
    const auto expectedOdomCount = static_cast<size_t>(7 * _odomPubFreq);
    for (; odomPoses.size() < expectedOdomCount && sleep < maxSleep; ++sleep)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    EXPECT_NE(maxSleep, sleep);

    // Odom for 7s
    ASSERT_FALSE(odomPoses.empty());
    EXPECT_EQ(expectedOdomCount, odomPoses.size());

    EXPECT_LT(poses[0].Pos().X(), poses[3999].Pos().X());

    // Should no be moving from 5s to 6s (stopped at 3s and time to slow down)
    EXPECT_NEAR(poses[4999].Pos().X(), poses[5999].Pos().X(), tol);

    // Should be moving from 6s to 8s
    EXPECT_LT(poses[5999].Pos().X(), poses[7999].Pos().X());
  }
};

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(ResetStateContamination))
{
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(std::string(PROJECT_SOURCE_PATH) +
      "/test/worlds/diff_drive.sdf");

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  const auto running = server.Running(0);
  ASSERT_TRUE(running.has_value());
  EXPECT_FALSE(*running);

  transport::Node node;
  auto pub = node.Advertise<msgs::Twist>("/model/vehicle/cmd_vel");

  bool publishCommand{false};
  msgs::Twist cmd;
  msgs::Set(cmd.mutable_linear(), math::Vector3d(0.5, 0, 0));
  msgs::Set(cmd.mutable_angular(), math::Vector3d(0, 0, 0.2));

  // Record the real model pose from ECM as ground truth for the reset check.
  test::Relay poseRecorder;
  std::vector<math::Pose3d> modelPoses;
  poseRecorder.OnPostUpdate([&](const UpdateInfo &,
      const EntityComponentManager &_ecm)
  {
    auto model = _ecm.EntityByComponents(
        components::Model(), components::Name("vehicle"));
    ASSERT_NE(kNullEntity, model);

    auto poseComp = _ecm.Component<components::Pose>(model);
    ASSERT_NE(nullptr, poseComp);
    modelPoses.push_back(poseComp->Data());
  });
  server.AddSystem(poseRecorder.systemPtr);

  // Publish commands from the update loop so the model is actively moving
  // when reset is requested.
  test::Relay commandRelay;
  commandRelay.OnPreUpdate([&](const UpdateInfo &,
      EntityComponentManager &)
  {
    if (publishCommand)
      pub.Publish(cmd);
  });
  server.AddSystem(commandRelay.systemPtr);

  Subscription<msgs::Odometry> odom;
  odom.Subscribe(node, "/model/vehicle/odometry", 1);
  // Odom checks the plugin output; modelPoses cross-check the real ECM pose.

  server.Run(true, 1, false);
  ASSERT_FALSE(modelPoses.empty());
  const auto initialModelPose = modelPoses.back();

  ASSERT_TRUE(test::StepUntilPublisherConnected(server, pub, 3000));
  publishCommand = true;
  ASSERT_TRUE(test::StepUntilMessage(server, odom, 3000,
      [](const msgs::Odometry &_msg)
      {
        return msgs::Convert(_msg.pose()).Pos().Length() > 0.05;
      }));

  // Stop injecting commands only after the dirty pre-reset state is observed.
  publishCommand = false;
  server.ResetAll();

  transport::Node postResetNode;
  Subscription<msgs::Odometry> postResetOdom;
  postResetOdom.Subscribe(postResetNode, "/model/vehicle/odometry", 1);

  const auto postResetPoseBegin = modelPoses.size();
  ASSERT_TRUE(test::StepUntilMessage(server, postResetOdom, 3000,
      [](const msgs::Odometry &_msg)
      {
        const auto pose = msgs::Convert(_msg.pose());
        const auto linVel = msgs::Convert(_msg.twist().linear());
        const auto angVel = msgs::Convert(_msg.twist().angular());
        return std::abs(pose.Pos().X()) < 0.05 &&
            std::abs(pose.Pos().Y()) < 0.05 &&
            std::abs(pose.Rot().Yaw()) < 0.05 &&
            std::abs(linVel.X()) < 0.05 &&
            std::abs(linVel.Y()) < 0.05 &&
            std::abs(angVel.Z()) < 0.05;
      }));
  ASSERT_GT(modelPoses.size(), postResetPoseBegin);
  const auto postReset = postResetOdom.Last();
  const auto postResetPose = msgs::Convert(postReset.pose());
  const auto postResetLinVel = msgs::Convert(postReset.twist().linear());
  const auto postResetAngVel = msgs::Convert(postReset.twist().angular());

  EXPECT_NEAR(postResetPose.Pos().X(), 0.0, 0.05);
  EXPECT_NEAR(postResetPose.Pos().Y(), 0.0, 0.05);
  EXPECT_NEAR(postResetPose.Rot().Yaw(), 0.0, 0.05);
  EXPECT_NEAR(postResetLinVel.X(), 0.0, 0.05);
  EXPECT_NEAR(postResetLinVel.Y(), 0.0, 0.05);
  EXPECT_NEAR(postResetAngVel.Z(), 0.0, 0.05);

  // The real model pose should also stay at the reset pose without old input.
  EXPECT_NEAR(modelPoses.back().Pos().X(), initialModelPose.Pos().X(), 0.05);
  EXPECT_NEAR(modelPoses.back().Pos().Y(), initialModelPose.Pos().Y(), 0.05);
  EXPECT_NEAR(modelPoses.back().Rot().Yaw(), initialModelPose.Rot().Yaw(),
      0.05);

  // A fresh command after reset should still drive the system.
  ASSERT_TRUE(test::StepUntilPublisherConnected(server, pub, 3000));
  publishCommand = true;
  ASSERT_TRUE(test::StepUntilMessage(server, postResetOdom, 3000,
      [](const msgs::Odometry &_msg)
      {
        return std::abs(msgs::Convert(_msg.twist().linear()).X()) > 0.05;
      }));
}

/////////////////////////////////////////////////
// See: https://github.com/gazebosim/gz-sim/issues/1175
// See: https://github.com/gazebosim/gz-sim/issues/630
TEST_P(DiffDriveTest, GZ_UTILS_TEST_ENABLED_ONLY_ON_LINUX(PublishCmd))
{
  TestPublishCmd(
      std::string(PROJECT_SOURCE_PATH) + "/test/worlds/diff_drive.sdf",
      "/model/vehicle/cmd_vel", "/model/vehicle/odometry");
}

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(SkidPublishCmd))
{
  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(std::string(PROJECT_SOURCE_PATH) +
      "/test/worlds/diff_drive_skid.sdf");

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  // Create a system that records the vehicle poses
  test::Relay testSystem;

  std::vector<math::Pose3d> poses;
  testSystem.OnPostUpdate([&poses](const UpdateInfo &,
    const EntityComponentManager &_ecm)
    {
      auto id = _ecm.EntityByComponents(
        components::Model(),
        components::Name("vehicle"));
      EXPECT_NE(kNullEntity, id);

      auto poseComp = _ecm.Component<components::Pose>(id);
      ASSERT_NE(nullptr, poseComp);

      poses.push_back(poseComp->Data());
    });
  server.AddSystem(testSystem.systemPtr);

  // Run server and check that vehicle didn't move
  server.Run(true, 1000, false);

  EXPECT_EQ(1000u, poses.size());

  for (const auto &pose : poses)
  {
    EXPECT_EQ(poses[0], pose);
  }

  // Publish command and check that vehicle moved
  double period{1.0};
  double lastMsgTime{1.0};
  std::vector<math::Pose3d> odomPoses;
  std::function<void(const msgs::Odometry &)> odomCb =
    [&](const msgs::Odometry &_msg)
    {
      ASSERT_TRUE(_msg.has_header());
      ASSERT_TRUE(_msg.header().has_stamp());

      double msgTime =
          static_cast<double>(_msg.header().stamp().sec()) +
          static_cast<double>(_msg.header().stamp().nsec()) * 1e-9;

      EXPECT_DOUBLE_EQ(msgTime, lastMsgTime + period);
      lastMsgTime = msgTime;

      odomPoses.push_back(msgs::Convert(_msg.pose()));
    };

  transport::Node node;
  auto pub = node.Advertise<msgs::Twist>("/model/vehicle/cmd_vel");
  node.Subscribe("/model/vehicle/odometry", odomCb);

  msgs::Twist msg;
  msgs::Set(msg.mutable_linear(), math::Vector3d(0.5, 0, 0));
  msgs::Set(msg.mutable_angular(), math::Vector3d(0.0, 0, 0.2));

  pub.Publish(msg);

  server.Run(true, 3000, false);

  // Poses for 4s
  EXPECT_EQ(4000u, poses.size());

  int sleep = 0;
  int maxSleep = 30;
  for (; odomPoses.size() < 3 && sleep < maxSleep; ++sleep)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
  EXPECT_NE(maxSleep, sleep);

  // Odom for 3s
  ASSERT_FALSE(odomPoses.empty());
  EXPECT_EQ(3u, odomPoses.size());

  EXPECT_LT(poses[0].Pos().X(), poses[3999].Pos().X());
  EXPECT_NEAR(poses[0].Pos().Z(), poses[3999].Pos().Z(), tol);
  EXPECT_NEAR(poses[0].Rot().X(), poses[3999].Rot().X(), tol);
  EXPECT_NEAR(poses[0].Rot().Y(), poses[3999].Rot().Y(), tol);

  // Slip works on DART>=6.10, which isn't available on Ubuntu Focal
#ifndef __linux__
  EXPECT_LT(poses[0].Pos().Y(), poses[3999].Pos().Y());
  EXPECT_LT(poses[0].Rot().Z(), poses[3999].Rot().Z());
#endif
}

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(EnableDisableCmd))
{
  TestEnableDisableCmd(
      std::string(PROJECT_SOURCE_PATH) + "/test/worlds/diff_drive_skid.sdf",
      "/model/vehicle/cmd_vel", "/model/vehicle/odometry",
      "/model/vehicle/enable", 1.0);
}

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(OdomFrameId))
{
  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(std::string(PROJECT_SOURCE_PATH) +
      "/test/worlds/diff_drive.sdf");

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  unsigned int odomPosesCount = 0;
  std::function<void(const msgs::Odometry &)> odomCb =
    [&odomPosesCount](const msgs::Odometry &_msg)
    {
      ASSERT_TRUE(_msg.has_header());
      ASSERT_TRUE(_msg.header().has_stamp());

      ASSERT_GT(_msg.header().data_size(), 1);

      EXPECT_STREQ(_msg.header().data(0).key().c_str(), "frame_id");
      EXPECT_STREQ(
            _msg.header().data(0).value().Get(0).c_str(), "vehicle/odom");

      EXPECT_STREQ(_msg.header().data(1).key().c_str(), "child_frame_id");
      EXPECT_STREQ(
            _msg.header().data(1).value().Get(0).c_str(), "vehicle/chassis");

      odomPosesCount++;
    };

  transport::Node node;
  auto pub = node.Advertise<msgs::Twist>("/model/vehicle/cmd_vel");
  node.Subscribe("/model/vehicle/odometry", odomCb);

  msgs::Twist msg;
  msgs::Set(msg.mutable_linear(), math::Vector3d(0.5, 0, 0));
  msgs::Set(msg.mutable_angular(), math::Vector3d(0.0, 0, 0.2));

  pub.Publish(msg);

  server.Run(true, 100, false);

  int sleep = 0;
  int maxSleep = 30;
  // cppcheck-suppress knownConditionTrueFalse
  for (; odomPosesCount < 5 && sleep < maxSleep; ++sleep) // NOLINT
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_NE(maxSleep, sleep);

  EXPECT_EQ(5u, odomPosesCount);
}

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(OdomCustomFrameId))
{
  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(std::string(PROJECT_SOURCE_PATH) +
      "/test/worlds/diff_drive_custom_frame_id.sdf");

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  unsigned int odomPosesCount = 0;
  std::function<void(const msgs::Odometry &)> odomCb =
    [&odomPosesCount](const msgs::Odometry &_msg)
    {
      ASSERT_TRUE(_msg.has_header());
      ASSERT_TRUE(_msg.header().has_stamp());

      ASSERT_GT(_msg.header().data_size(), 1);

      EXPECT_STREQ(_msg.header().data(0).key().c_str(), "frame_id");
      EXPECT_STREQ(_msg.header().data(0).value().Get(0).c_str(), "odom");

      EXPECT_STREQ(_msg.header().data(1).key().c_str(), "child_frame_id");
      EXPECT_STREQ(
            _msg.header().data(1).value().Get(0).c_str(), "base_footprint");

      odomPosesCount++;
    };

  transport::Node node;
  auto pub = node.Advertise<msgs::Twist>("/model/vehicle/cmd_vel");
  node.Subscribe("/model/vehicle/odometry", odomCb);

  msgs::Twist msg;
  msgs::Set(msg.mutable_linear(), math::Vector3d(0.5, 0, 0));
  msgs::Set(msg.mutable_angular(), math::Vector3d(0.0, 0, 0.2));

  pub.Publish(msg);

  server.Run(true, 100, false);

  int sleep = 0;
  int maxSleep = 30;
  // cppcheck-suppress knownConditionTrueFalse
  for (; odomPosesCount < 5 && sleep < maxSleep; ++sleep)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_NE(maxSleep, sleep);

  EXPECT_EQ(5u, odomPosesCount);
}

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(Pose_VFrameId))
{
  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(std::string(PROJECT_SOURCE_PATH) +
      "/test/worlds/diff_drive.sdf");

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  unsigned int odomPosesCount = 0;
  std::function<void(const msgs::Pose_V &)> pose_VCb =
    [&odomPosesCount](const msgs::Pose_V &_msg)
    {
      ASSERT_TRUE(_msg.pose(0).has_header());
      ASSERT_TRUE(_msg.pose(0).header().has_stamp());

      ASSERT_GT(_msg.pose(0).header().data_size(), 1);

      EXPECT_STREQ(_msg.pose(0).header().data(0).key().c_str(),
                   "frame_id");
      EXPECT_STREQ(_msg.pose(0).header().data(0).value().Get(0).c_str(),
                   "vehicle/odom");

      EXPECT_STREQ(_msg.pose(0).header().data(1).key().c_str(),
                   "child_frame_id");
      EXPECT_STREQ(_msg.pose(0).header().data(1).value().Get(0).c_str(),
                   "vehicle/chassis");

      odomPosesCount++;
    };

  transport::Node node;
  auto pub = node.Advertise<msgs::Twist>("/model/vehicle/cmd_vel");
  node.Subscribe("/model/vehicle/tf", pose_VCb);

  msgs::Twist msg;
  msgs::Set(msg.mutable_linear(), math::Vector3d(0.5, 0, 0));
  msgs::Set(msg.mutable_angular(), math::Vector3d(0.0, 0, 0.2));

  pub.Publish(msg);

  server.Run(true, 100, false);

  int sleep = 0;
  int maxSleep = 30;
  // cppcheck-suppress knownConditionTrueFalse
  for (; odomPosesCount < 5 && sleep < maxSleep; ++sleep)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_NE(maxSleep, sleep);

  EXPECT_EQ(5u, odomPosesCount);
}

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(Pose_VCustomFrameId))
{
  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(std::string(PROJECT_SOURCE_PATH) +
      "/test/worlds/diff_drive_custom_frame_id.sdf");

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.SetUpdatePeriod(0ns);

  unsigned int odomPosesCount = 0;
  std::function<void(const msgs::Pose_V &)> Pose_VCb =
    [&odomPosesCount](const msgs::Pose_V &_msg)
    {
      ASSERT_TRUE(_msg.pose(0).has_header());
      ASSERT_TRUE(_msg.pose(0).header().has_stamp());

      ASSERT_GT(_msg.pose(0).header().data_size(), 1);

      EXPECT_STREQ(_msg.pose(0).header().data(0).key().c_str(),
                   "frame_id");
      EXPECT_STREQ(_msg.pose(0).header().data(0).value().Get(0).c_str(),
                   "odom");

      EXPECT_STREQ(_msg.pose(0).header().data(1).key().c_str(),
                   "child_frame_id");
      EXPECT_STREQ(_msg.pose(0).header().data(1).value().Get(0).c_str(),
            "base_footprint");

      odomPosesCount++;
    };

  transport::Node node;
  auto pub = node.Advertise<msgs::Twist>("/model/vehicle/cmd_vel");
  node.Subscribe("/model/vehicle/tf", Pose_VCb);

  msgs::Twist msg;
  msgs::Set(msg.mutable_linear(), math::Vector3d(0.5, 0, 0));
  msgs::Set(msg.mutable_angular(), math::Vector3d(0.0, 0, 0.2));

  pub.Publish(msg);

  server.Run(true, 100, false);

  int sleep = 0;
  int maxSleep = 30;
  // cppcheck-suppress knownConditionTrueFalse
  for (; odomPosesCount < 5 && sleep < maxSleep; ++sleep)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_NE(maxSleep, sleep);

  EXPECT_EQ(5u, odomPosesCount);
}

namespace
{
/// \brief Timestamped linear velocity sample from odometry.
struct OdomSample
{
  /// \brief Simulation time in seconds.
  double t;

  /// \brief Linear velocity along x in m/s.
  double vx;

  /// \brief Angular velocity about z in rad/s.
  double wz;
};

/// \brief Records odometry velocity samples from the vehicle.
struct OdomRecorder
{
  /// \brief Constructor.
  OdomRecorder()
  {
    this->odom.Subscribe(this->node, "/model/vehicle/odometry");
  }

  /// \brief Drain new messages and return all samples so far.
  /// \return Copy of recorded odometry samples.
  std::vector<OdomSample> Samples()
  {
    for (const auto &m : this->odom.ReadMessages())
    {
      this->samples.push_back({
          m.header().stamp().sec() + m.header().stamp().nsec() * 1e-9,
          m.twist().linear().x(),
          m.twist().angular().z()});
    }
    return this->samples;
  }

  /// \brief Samples drained so far (only touched by the test thread).
  std::vector<OdomSample> samples;

  /// \brief Transport node, declared before odom so it outlives odom.
  transport::Node node;

  /// \brief Message buffer, destroyed before node.
  Subscription<msgs::Odometry> odom;
};

/// \brief Load diff_drive.sdf and insert an element into DiffDrive plugin.
/// \param[in] _elem XML snippet to insert.
/// \return Full SDF world string.
std::string worldWithElement(const std::string &_elem)
{
  std::ifstream in(common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test", "worlds", "diff_drive.sdf"));
  std::stringstream ss;
  ss << in.rdbuf();
  std::string sdf = ss.str();
  if (_elem.empty())
  {
    return sdf;
  }
  const auto plugin = sdf.find("gz-sim-diff-drive-system");
  const auto close = sdf.find("</plugin>", plugin);
  if (plugin != std::string::npos && close != std::string::npos)
  {
    sdf.insert(close, _elem);
  }
  return sdf;
}

/// \brief Wait for connection, and publish a twist command.
/// \param[in] _pub Command velocity publisher.
/// \param[in] _x Target linear x velocity in m/s.
/// \param[in] _wz Target angular z velocity in rad/s.
/// \return True if publisher had an active subscriber connection.
bool sendCmd(transport::Node::Publisher &_pub, double _x,
    double _wz = 0.0)
{
  for (int i = 0; i < 100 && !_pub.HasConnections(); ++i)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (!_pub.HasConnections())
  {
    return false;
  }
  msgs::Twist msg;
  msg.mutable_linear()->set_x(_x);
  msg.mutable_angular()->set_z(_wz);
  _pub.Publish(msg);
  return true;
}

/// \brief Step the simulation and wait for the odometry it produces.
/// \param[in] _server Simulation server instance.
/// \param[in] _rec Odometry recorder.
/// \param[in] _steps Number of simulation iterations to run.
void advance(Server &_server, OdomRecorder &_rec, size_t _steps)
{
  _server.Run(true, _steps, false);
  // 1 ms step, 50 Hz odometry: one message every 20 iterations.
  ASSERT_TRUE(_rec.odom.WaitForMessages(
      *_server.IterationCount() / 20, std::chrono::seconds(10)));
}

/// \brief Send a command and step until odometry shows the vehicle moving.
/// \param[in] _server Simulation server instance.
/// \param[in] _rec Odometry recorder.
/// \param[in] _pub Command velocity publisher.
/// \param[in] _x Target linear x velocity in m/s.
/// \param[in] _wz Target angular z velocity in rad/s.
void startMoving(Server &_server, OdomRecorder &_rec,
    transport::Node::Publisher &_pub, double _x, double _wz = 0.0)
{
  ASSERT_TRUE(sendCmd(_pub, _x, _wz));
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(10);
  do
  {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline);
    ASSERT_NO_FATAL_FAILURE(advance(_server, _rec, 20));
  } while (_rec.Samples().back().vx <= 0.01);
}

/// \brief Get the last recorded linear velocity at or before a given time.
/// \param[in] _samples Recorded odometry samples.
/// \param[in] _t Simulation time threshold in seconds.
/// \return Linear velocity in m/s.
double velAt(const std::vector<OdomSample> &_samples, double _t)
{
  double v = 0;
  for (const auto &s : _samples)
  {
    if (s.t <= _t)
    {
      v = s.vx;
    }
  }
  return v;
}
}

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(MaxCommandAge))
{
  ServerConfig serverConfig;
  serverConfig.SetSdfString(
      worldWithElement("<max_command_age>1.0</max_command_age>"));
  Server server(serverConfig);
  server.SetUpdatePeriod(0ns);

  OdomRecorder rec;
  transport::Node node;
  auto pub = node.Advertise<msgs::Twist>("/model/vehicle/cmd_vel");

  ASSERT_NO_FATAL_FAILURE(advance(server, rec, 100));
  ASSERT_NO_FATAL_FAILURE(startMoving(server, rec, pub, 0.5, 0.2));
  ASSERT_NO_FATAL_FAILURE(advance(server, rec, 3000));

  const std::vector<OdomSample> samples = rec.Samples();
  ASSERT_GT(samples.size(), 100u);

  // Measure from the first moving sample, not from absolute sim time.
  const auto start = std::find_if(samples.begin(), samples.end(),
      [](const OdomSample &_o) { return _o.vx > 0.01; });
  ASSERT_NE(samples.end(), start);
  const double t0 = start->t;

  EXPECT_NEAR(0.5, velAt(samples, t0 + 0.8), 0.05);

  const double mid = velAt(samples, t0 + 1.25);
  EXPECT_GT(mid, 0.1);
  EXPECT_LT(mid, 0.4);

  for (size_t i = 1; i < samples.size(); ++i)
  {
    if (samples[i].t < t0 + 0.8 || samples[i].t > t0 + 1.9)
    {
      continue;
    }
    const double dt = samples[i].t - samples[i - 1].t;
    EXPECT_LT(samples[i - 1].vx - samples[i].vx, 1.0 * dt + 0.05)
        << "t=" << samples[i].t;
  }

  for (const auto &s : samples)
  {
    if (s.t > t0 + 1.7)
    {
      EXPECT_NEAR(0.0, s.vx, 0.02) << "t=" << s.t;
    }
  }

  double maxWz = 0;
  for (const auto &s : samples)
  {
    if (s.t < t0 + 0.9)
    {
      maxWz = std::max(maxWz, std::abs(s.wz));
    }
    if (s.t > t0 + 1.7)
    {
      EXPECT_NEAR(0.0, s.wz, 0.02) << "t=" << s.t;
    }
  }
  // The angular command must really have been applied before the timeout.
  EXPECT_GT(maxWz, 0.1);

  ASSERT_NO_FATAL_FAILURE(startMoving(server, rec, pub, 0.5));
  ASSERT_NO_FATAL_FAILURE(advance(server, rec, 700));
  EXPECT_NEAR(0.5, rec.Samples().back().vx, 0.05);
}

/////////////////////////////////////////////////
TEST_P(DiffDriveTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(NoCommandAge))
{
  for (const std::string &elem : {std::string(),
      std::string("<max_command_age>0</max_command_age>"),
      std::string("<max_command_age>-1</max_command_age>")})
  {
    ServerConfig serverConfig;
    serverConfig.SetSdfString(worldWithElement(elem));
    Server server(serverConfig);
    server.SetUpdatePeriod(0ns);

    OdomRecorder rec;
    transport::Node node;
    auto pub = node.Advertise<msgs::Twist>("/model/vehicle/cmd_vel");

    ASSERT_NO_FATAL_FAILURE(advance(server, rec, 100));
    ASSERT_NO_FATAL_FAILURE(startMoving(server, rec, pub, 0.5));
    ASSERT_NO_FATAL_FAILURE(advance(server, rec, 3000));
    EXPECT_NEAR(0.5, rec.Samples().back().vx, 0.05) << elem;
  }
}

// Run multiple times
INSTANTIATE_TEST_SUITE_P(ServerRepeat, DiffDriveTest,
    ::testing::Range(1, 2));
