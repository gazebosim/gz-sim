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

#include <array>
#include <cmath>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/twist.pb.h>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/msgs/Utility.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/components/AngularVelocity.hh"
#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/JointVelocity.hh"
#include "gz/sim/components/LinearVelocity.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Pose.hh"

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/Server.hh"
#include "test_config.hh"

#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Subscription.hh"

using namespace gz;
using namespace sim;
using namespace std::chrono_literals;

class MulticopterTest : public InternalFixture<::testing::Test>
{
  protected: std::unique_ptr<Server> StartServer(const std::string &_filePath)
  {
    ServerConfig serverConfig;
    const auto sdfFile = std::string(PROJECT_SOURCE_PATH) + _filePath;
    serverConfig.SetSdfFile(sdfFile);

    auto server = std::make_unique<Server>(serverConfig);
    EXPECT_FALSE(server->Running());
    EXPECT_FALSE(*server->Running(0));

    using namespace std::chrono_literals;
    server->SetUpdatePeriod(1ns);
    return server;
  }
};

/////////////////////////////////////////////////
// Test that commanded motor speed is applied
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(MulticopterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(CommandedMotorSpeed))
{
  // Start server
  auto server = this->StartServer("/test/worlds/quadcopter.sdf");

  transport::Node node;
  auto cmdMotorSpeed =
      node.Advertise<msgs::Actuators>("/X3/gazebo/command/motor_speed");

  const std::size_t iterTestStart{100};
  const std::size_t nIters{500};

  {
    auto ecm = server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    for (const auto &e : ecm->EntitiesByComponents(components::Joint()))
    {
      if (!ecm->Component<components::JointVelocity>(e))
      {
        ecm->CreateComponent(e, components::JointVelocity());
      }
    }
  }

  server->Run(true, iterTestStart, false);

  // Command a motor speed
  // After nIters iterations, check angular velocity of each of the rotors
  const double cmdSpeed{100};
  {
    msgs::Actuators msg;
#if GOOGLE_PROTOBUF_VERSION >= 7035000
    msg.mutable_velocity()->resize(4, cmdSpeed);
#else
    msg.mutable_velocity()->Resize(4, cmdSpeed);
#endif
    cmdMotorSpeed.Publish(msg);
  }

  server->Run(true, nIters, false);

  {
    auto ecm = server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    int count = 0;
    for (const auto &e : ecm->EntitiesByComponents(components::Joint()))
    {
      auto *jointVel = ecm->Component<components::JointVelocity>(e);
      ASSERT_NE(nullptr, jointVel);
      EXPECT_FALSE(jointVel->Data().empty());
      if (!jointVel->Data().empty())
      {
        ++count;
        EXPECT_NEAR(cmdSpeed, std::abs(jointVel->Data()[0]), 1e-2);
      }
    }

    EXPECT_EQ(4, count);
  }
}

/////////////////////////////////////////////////
// Test that motor speed feedback is published on motorSpeedPubTopic, with
// the nominal spin direction as positive regardless of each rotor's
// turningDirection (quadcopter.sdf mixes cw and ccw rotors).
TEST_F(MulticopterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(MotorSpeedPub))
{
  // Start server
  auto server = this->StartServer("/test/worlds/quadcopter.sdf");

  transport::Node node;
  auto cmdMotorSpeed =
      node.Advertise<msgs::Actuators>("/X3/gazebo/command/motor_speed");

  std::array<Subscription<msgs::Double>, 4> motorSpeedSubs;
  for (std::size_t i = 0; i < motorSpeedSubs.size(); ++i)
  {
    motorSpeedSubs[i].Subscribe(node, "/X3/motor_speed/" + std::to_string(i));
  }

  // Step until the plugins are subscribed to the command topic.
  for (int i = 0; i < 10 && !cmdMotorSpeed.HasConnections(); ++i)
  {
    server->Run(true, 100, false);
  }
  ASSERT_TRUE(cmdMotorSpeed.HasConnections());

  // Command the same positive speed on all 4 rotors.
  const double cmdSpeed{100};
  msgs::Actuators msg;
#if GOOGLE_PROTOBUF_VERSION >= 7035000
  msg.mutable_velocity()->resize(4, cmdSpeed);
#else
  msg.mutable_velocity()->Resize(4, cmdSpeed);
#endif
  cmdMotorSpeed.Publish(msg);

  // Step until every rotor reports a speed that has converged to the
  // command. Feedback is only published while a subscriber is connected,
  // so the first messages may lag discovery by a few steps.
  const double tol{1e-2};
  auto converged = [&]()
  {
    for (auto &sub : motorSpeedSubs)
    {
      if (sub.Count() == 0 || std::abs(sub.Last().data() - cmdSpeed) > tol)
        return false;
    }
    return true;
  };
  for (int i = 0; i < 20 && !converged(); ++i)
  {
    server->Run(true, 100, false);
  }

  for (auto &sub : motorSpeedSubs)
  {
    ASSERT_GT(sub.Count(), 0u);
    EXPECT_NEAR(cmdSpeed, sub.Last().data(), tol);
  }
}

/////////////////////////////////////////////////
TEST_F(MulticopterTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(MulticopterVelocityControl))
{
  // Start server
  auto server =
      this->StartServer("/test/worlds/quadcopter_velocity_control.sdf");

  transport::Node node;
  auto cmdVel = node.Advertise<msgs::Twist>("/X3/gazebo/command/twist");

  const std::size_t nIters{2000};

  {
    auto ecm = server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    Entity entity = ecm->EntityByComponents(
        components::Link(), components::Name("base_link"));

    ASSERT_NE(kNullEntity, entity);
    if (!ecm->Component<components::LinearVelocity>(entity))
    {
      ecm->CreateComponent(entity, components::LinearVelocity());
    }
    if (!ecm->Component<components::AngularVelocity>(entity))
    {
      ecm->CreateComponent(entity, components::AngularVelocity());
    }
  }

  // Run for one iteration so the controller system is initialized
  server->Run(true, 1, false);

  auto checkVelocity =
      [&](const math::Vector3d &_cmdLinVel, const math::Vector3d &_cmdAngVel)
  {
    msgs::Twist msg;
    msgs::Set(msg.mutable_linear(), _cmdLinVel);
    msgs::Set(msg.mutable_angular(), _cmdAngVel);
    cmdVel.Publish(msg);

    server->Run(true, nIters, false);

    auto ecm = server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    std::size_t numTests = 0;
    ecm->Each<components::Link, components::LinearVelocity,
              components::AngularVelocity>(
        [&](const Entity &, const components::Link *,
            const components::LinearVelocity *_linVel,
            const components::AngularVelocity *_angVel)
        {
          EXPECT_TRUE(_cmdLinVel.Equal(_linVel->Data(), 1e-2))
              << "Cmd: " << _cmdLinVel << " Value: " << _linVel->Data();

          EXPECT_TRUE(_cmdAngVel.Equal(_angVel->Data(), 1e-2))
              << "Cmd: " << _cmdAngVel << " Value: " << _angVel->Data();
          ++numTests;
          return true;
        });
    EXPECT_EQ(1u, numTests);
  };

  checkVelocity({0, 0, 0.2}, {0, 0, 0});
  checkVelocity({0.1, 0, 0.0}, {0, 0, 0});
  checkVelocity({0.1, 0, 0.2}, {0, 0, 0});
  checkVelocity({0.0, 0, 0.0}, {0, 0, 0.05});
  checkVelocity({0.1, 0, 0.2}, {0, 0, 0.05});
}

/////////////////////////////////////////////////
// Test the interactions between MulticopterVelocityControl and
// MulticopterMotorModel
TEST_F(MulticopterTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(ModelAndVelocityControlInteraction))
{
  // Start server
  auto server =
      this->StartServer("/test/worlds/quadcopter_velocity_control.sdf");

  transport::Node node;
  auto cmdVel = node.Advertise<msgs::Twist>("/X3/gazebo/command/twist");

  {
    auto ecm = server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    for (const auto &e : ecm->EntitiesByComponents(components::Joint()))
    {
      if (!ecm->Component<components::JointVelocity>(e))
      {
        ecm->CreateComponent(e, components::JointVelocity());
      }
    }
  }

  // Run for one iteration so the controller system is initialized
  server->Run(true, 1, false);

  // Now test that commands published to the MulticopterMotorModel are ignored
  {
    msgs::Twist msg;
    // Command to hover in place.
    msgs::Set(msg.mutable_linear(), {0, 0, 0.0});
    cmdVel.Publish(msg);
  }
  // Run for a few iterations so the rotors get to their stable velocities
  server->Run(true, 200, false);

  auto cmdMotorSpeed =
      node.Advertise<msgs::Actuators>("/X3/gazebo/command/motor_speed");

  for (int i = 0; i < 10; ++i)
  {
    // Publish a motor speed command
    {
      msgs::Actuators msg;
#if GOOGLE_PROTOBUF_VERSION >= 7035000
      msg.mutable_velocity()->resize(4, 60);
#else
      msg.mutable_velocity()->Resize(4, 60);
#endif
      cmdMotorSpeed.Publish(msg);
    }

    server->Run(true, 1, false);

    auto ecm = server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    std::size_t numJoints = 0;
    ecm->Each<components::JointVelocity>(
        [&](const Entity &, const components::JointVelocity *_jointVel)
        {
          // The joint velocity for hovering is experimentally found to be
          // around 650. The commanded motor speed is an order of magnitude
          // smaller so we can safely do a comparison.
          const double expJointVel = 650;
          EXPECT_FALSE(_jointVel->Data().empty());
          if (!_jointVel->Data().empty())
          {
            EXPECT_NEAR(expJointVel, std::abs(_jointVel->Data()[0]), 50);
          }

          ++numJoints;
          return true;
        });
    EXPECT_EQ(4u, numJoints);
  }
}

/////////////////////////////////////////////////
TEST_F(MulticopterTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(MulticopterVelocityControlNestedModel))
{
  // test that the drone is able to take off when carrying a payload
  // (nested model) with extra mass.

  // Start server
  auto server =
      this->StartServer("/test/worlds/quadcopter_velocity_control_nested.sdf");

  transport::Node node;
  auto cmdVel = node.Advertise<msgs::Twist>("/X3/gazebo/command/twist");

  auto getX3Pose = [&](math::Pose3d &_pose)
  {
    auto ecm = server->EcmScope();
    ASSERT_TRUE(ecm.Valid());

    auto x3Ent = ecm->EntityByComponents(
        components::Model(), components::Name("X3"));
    ASSERT_NE(kNullEntity, x3Ent);

    auto poseComp = ecm->Component<components::Pose>(x3Ent);
    ASSERT_NE(nullptr, poseComp);
    _pose = poseComp->Data();
  };

  server->Run(true, 101, false);

  math::Pose3d x3Pose;
  ASSERT_NO_FATAL_FAILURE(getX3Pose(x3Pose));

  // check initial z pos
  double initialZ = x3Pose.Pos().Z();
  EXPECT_GT(0.1, initialZ);

  // run for a few iterations and verify drone is still on the ground
  server->Run(true, 100, false);
  ASSERT_NO_FATAL_FAILURE(getX3Pose(x3Pose));
  EXPECT_NEAR(initialZ, x3Pose.Pos().Z(), 1e-3);

  // send linear z vel for drone to take off
  msgs::Twist msg;
  msgs::Set(msg.mutable_linear(), math::Vector3d(0, 0, 5));
  cmdVel.Publish(msg);

  // verify drone continues to fly higher over the duration of 1 second
  double zHeight = x3Pose.Pos().Z();
  for (unsigned int i = 0; i < 10; ++i)
  {
    server->Run(true, 100, false);
    ASSERT_NO_FATAL_FAILURE(getX3Pose(x3Pose));
    EXPECT_LT(zHeight, x3Pose.Pos().Z());
    zHeight = x3Pose.Pos().Z();
  }

  // one last check to verify drone is at least 5 meters off the ground
  EXPECT_LT(5.0, x3Pose.Pos().Z());
}
