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
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include <gz/common/Util.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Link.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/Server.hh"
#include "gz/sim/components/ExternalWorldWrenchCmd.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "test_config.hh"

#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Relay.hh"

using namespace gz;
using namespace sim;

/// \brief Test fixture for the AdvancedLiftDrag system.
class AdvancedLiftDragTest : public InternalFixture<::testing::Test>
{
};

/////////////////////////////////////////////////
TEST_F(AdvancedLiftDragTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(ForceAtZeroAngleOfAttack))
{
  using namespace std::chrono_literals;

  ServerConfig serverConfig;
  serverConfig.SetSdfFile(common::joinPaths(PROJECT_SOURCE_PATH, "test",
      "worlds", "advanced_lift_drag.sdf"));
  Server server(serverConfig);
  server.SetUpdatePeriod(0ns);

  constexpr unsigned int testIterations = 5;
  // At zero alpha, both flat-plate terms vanish and sigma = 0.0122378065.
  // CL = (1 - sigma) * CL0 and CD = (1 - sigma) * (CD0 + CL^2 / (pi*AR*eff)).
  // With q * area = 81.8788 N, lift is along +Z and drag is along -X.
  constexpr double expectedLift = 12.2835658158;
  constexpr double expectedDrag = -2.4373223442;
  constexpr double tolerance = 1e-5;

  bool sampled = false;
  test::Relay relay;
  // Read the wrenches after the SDF systems run in PreUpdate and before
  // physics consumes them in Update.
  relay.OnPreUpdate([&](const UpdateInfo &_info,
      const EntityComponentManager &_ecm)
  {
    if (_info.iterations != testIterations)
      return;

    const char *modelNames[] = {"level", "tilted"};
    for (const auto *modelName : modelNames)
    {
      SCOPED_TRACE(modelName);
      const auto model = _ecm.EntityByComponents(components::Model(),
          components::Name(modelName));
      ASSERT_NE(kNullEntity, model);
      const auto link = Model(model).LinkByName(_ecm, "base_link");
      ASSERT_NE(kNullEntity, link);

      const auto *wrench =
          _ecm.Component<components::ExternalWorldWrenchCmd>(link);
      ASSERT_NE(nullptr, wrench);

      const auto &force = wrench->Data().force();
      EXPECT_NEAR(expectedDrag, force.x(), tolerance);
      EXPECT_NEAR(0.0, force.y(), tolerance);
      EXPECT_NEAR(expectedLift, force.z(), tolerance);
    }
    sampled = true;
  });

  ASSERT_TRUE(server.AddSystem(relay.systemPtr).value_or(false));
  ASSERT_TRUE(server.Run(true, testIterations, false));
  EXPECT_TRUE(sampled);
}

/////////////////////////////////////////////////
TEST_F(AdvancedLiftDragTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(RateDerivativesFollowForwardAxis))
{
  using namespace std::chrono_literals;

  ServerConfig serverConfig;
  serverConfig.SetSdfFile(common::joinPaths(PROJECT_SOURCE_PATH, "test",
      "worlds", "advanced_lift_drag_roll_rate.sdf"));
  Server server(serverConfig);
  server.SetUpdatePeriod(0ns);

  constexpr unsigned int testIterations = 4;
  constexpr double forwardSpeed = 20.0;
  constexpr double descentSpeed = 0.5;
  constexpr double area = 0.34;
  constexpr double aspectRatio = 6.5;
  constexpr double airDensity = 1.2041;
  constexpr double rateDerivative = -0.5;
  const double speed = std::sqrt(forwardSpeed * forwardSpeed +
      descentSpeed * descentSpeed);
  const double span = std::sqrt(area * aspectRatio);
  const double chord = area / span;
  // Rate moment is derivative * rate * rho * speed * area * length^2 / 4.
  const double momentScale = rateDerivative * airDensity * speed * area / 4.0;

  struct TestModel
  {
    const char *name;
    math::Vector3d forward;
    math::Vector3d upward;
    math::Vector3d rateAxis;
    double referenceLength;
  };
  const TestModel models[] = {
    {"fwd_x", math::Vector3d::UnitX, math::Vector3d::UnitZ,
        math::Vector3d::UnitX, span},
    {"fwd_y", math::Vector3d::UnitY, math::Vector3d::UnitZ,
        math::Vector3d::UnitY, span},
    // With forward +X and upward +Y, pitch is +Z and yaw is -Y.
    {"pitch_rate", math::Vector3d::UnitX, math::Vector3d::UnitY,
        math::Vector3d::UnitZ, chord},
    {"yaw_rate", math::Vector3d::UnitX, math::Vector3d::UnitY,
        math::Vector3d(0, -1, 0), span}};

  bool sampled = false;
  test::Relay relay;
  relay.OnPreUpdate([&](const UpdateInfo &_info, EntityComponentManager &_ecm)
  {
    for (const auto &[modelName, forward, upward, rateAxis, length] : models)
    {
      SCOPED_TRACE(modelName);
      const auto model = _ecm.EntityByComponents(components::Model(),
          components::Name(modelName));
      ASSERT_NE(kNullEntity, model);
      const auto linkEntity = Model(model).LinkByName(_ecm, "base_link");
      ASSERT_NE(kNullEntity, linkEntity);
      const Link link(linkEntity);

      if (_info.iterations < testIterations)
      {
        // Descend in the model's lift/drag plane to keep alpha small.
        link.SetLinearVelocity(_ecm,
            forward * forwardSpeed - upward * descentSpeed);
        link.SetAngularVelocity(_ecm, rateAxis);
        continue;
      }

      // Sample the wrench and the pose and velocity used to compute it.
      const auto *wrench =
          _ecm.Component<components::ExternalWorldWrenchCmd>(linkEntity);
      ASSERT_NE(nullptr, wrench);
      const auto pose = link.WorldPose(_ecm);
      const auto angularVelocity = link.WorldAngularVelocity(_ecm);
      ASSERT_TRUE(pose.has_value());
      ASSERT_TRUE(angularVelocity.has_value());
      const auto worldAxis = pose->Rot().RotateVector(rateAxis);
      const double rate = angularVelocity->Dot(worldAxis);
      ASSERT_GT(rate, 0.5);

      const auto torque = msgs::Convert(wrench->Data().torque());
      const double moment = torque.Dot(worldAxis);
      EXPECT_NEAR(momentScale * rate * length * length, moment, 1e-4);
      EXPECT_NEAR(0.0, (torque - worldAxis * moment).Length(), 1e-6);
    }
    sampled = _info.iterations == testIterations;
  });

  ASSERT_TRUE(server.AddSystem(relay.systemPtr).value_or(false));
  ASSERT_TRUE(server.Run(true, testIterations, false));
  EXPECT_TRUE(sampled);
}
