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

#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <string>
#include <thread>

#include <gz/msgs/double.pb.h>
#include <gz/msgs/twist.pb.h>

#include <gz/common/Util.hh>
#include <gz/math/Pose3.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/Server.hh"
#include "test_config.hh"

#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Relay.hh"

using namespace gz;
using namespace sim;
using namespace std::chrono_literals;

/// \brief Vehicle to test
struct Vehicle
{
  /// \brief World file name
  std::string world;
  /// \brief Model name
  std::string model;
};

class NonFiniteCmdTest :
  public InternalFixture<::testing::TestWithParam<Vehicle>>
{
};

/////////////////////////////////////////////////
// See https://github.com/gazebosim/gz-sim/issues/4494
TEST_P(NonFiniteCmdTest, GZ_UTILS_TEST_ENABLED_ONLY_ON_LINUX(CmdVel))
{
  const auto &[world, model] = GetParam();
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(
      common::joinPaths(PROJECT_SOURCE_PATH, "test", "worlds", world));
  Server server(serverConfig);
  server.SetUpdatePeriod(0ns);

  math::Pose3d pose;
  test::Relay testSystem;
  testSystem.OnPostUpdate(
    [&, name = model](const UpdateInfo &, const EntityComponentManager &_ecm)
    {
      pose = _ecm.ComponentData<components::Pose>(_ecm.EntityByComponents(
          components::Model(), components::Name(name))).value();
    });
  server.AddSystem(testSystem.systemPtr);

  // Send a command and get the forward velocity after some time.
  transport::Node node;
  auto pub = node.Advertise<msgs::Twist>("/model/" + model + "/cmd_vel");
  auto drive = [&](double _x, double _yaw)
  {
    msgs::Twist msg;
    msg.mutable_linear()->set_x(_x);
    msg.mutable_angular()->set_z(_yaw);
    EXPECT_TRUE(pub.Publish(msg));
    std::this_thread::sleep_for(100ms);
    server.Run(true, 1900, false);
    const auto start = pose;
    server.Run(true, 100, false);
    return pose.Rot().RotateVectorReverse(pose.Pos() - start.Pos()).X() / 0.1;
  };

  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_GT(drive(0.2, 0), 0.1);
  // The previous command stays active
  EXPECT_GT(drive(nan, 0), 0.1);
  EXPECT_GT(drive(0.2, nan), 0.1);

  if (model == "simple_tracked")
  {
    // TrackController also receives commands directly
    msgs::Double msg;
    msg.set_data(nan);
    for (const std::string track : {
        "left_track", "right_track", "front_left_flipper",
        "rear_left_flipper", "front_right_flipper", "rear_right_flipper"})
    {
      auto trackPub = node.Advertise<msgs::Double>(
          "/model/simple_tracked/link/" + track + "/track_cmd_vel");
      EXPECT_TRUE(trackPub.Publish(msg));
    }
    std::this_thread::sleep_for(100ms);
    server.Run(true, 100, false);

    // An invalid steering efficiency doesn't affect how the vehicle turns
    auto efficiencyPub = node.Advertise<msgs::Double>(
        "/model/simple_tracked/steering_efficiency");
    for (const double efficiency : {
        nan, std::numeric_limits<double>::infinity(), 0.0, -0.5})
    {
      msg.set_data(efficiency);
      EXPECT_TRUE(efficiencyPub.Publish(msg));
      std::this_thread::sleep_for(100ms);
      const auto start = pose;
      drive(0, 0.5);
      EXPECT_GT((start.Rot().Inverse() * pose.Rot()).Yaw(), 0.1) << efficiency;
    }
  }
  EXPECT_LT(drive(-0.2, 0), -0.1);
}

INSTANTIATE_TEST_SUITE_P(Vehicles, NonFiniteCmdTest, ::testing::Values(
    Vehicle{"ackermann_steering.sdf", "vehicle"},
    Vehicle{"diff_drive.sdf", "vehicle"},
    Vehicle{"mecanum_drive.sdf", "vehicle_blue"},
    Vehicle{"swerve_drive.sdf", "vehicle_blue"},
    Vehicle{"tracked_vehicle_simple.sdf", "simple_tracked"}));
