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

#include <gz/msgs/entity_factory.pb.h>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/math/Pose3.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include <sdf/Sphere.hh>
#include <sdf/Cylinder.hh>

#include "gz/sim/components/Collision.hh"
#include "gz/sim/components/Geometry.hh"
#include "gz/sim/components/Gravity.hh"
#include "gz/sim/components/Inertial.hh"
#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/JointVelocity.hh"
#include "gz/sim/components/JointVelocityCmd.hh"
#include "gz/sim/components/Light.hh"
#include "gz/sim/components/LinearVelocity.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/ParentEntity.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/SlipComplianceCmd.hh"
#include "gz/sim/components/World.hh"
#include "gz/sim/Server.hh"
#include "test_config.hh"

#include "../helpers/Relay.hh"
#include "../helpers/EnvTestFixture.hh"

using namespace gz;
using namespace sim;

/// \brief Test DiffDrive system
class WheelSlipTest : public InternalFixture<::testing::Test>
{
  /// \brief Class to hold parameters for tire tests.
  public: class WheelSlipState
  {
    /// \brief Constructor.
    public: WheelSlipState()
    {
    }

    /// \brief Destructor.
    public: ~WheelSlipState() = default;

    /// \brief Axel force in lateral direction to expect.
    public: double axelForceLateral = 0.0;

    /// \brief Axel force in lateral direction to expect.
    public: double axelForceLongitudinal = 0.0;

    /// \brief Description to print during test loop.
    public: std::string description;

    /// \brief Drum spin speed in rad/s.
    public: double drumSpeed = 0.0;

    /// \brief Steer angle to apply.
    public: math::Angle steer;

    /// \brief Suspension force to apply in N.
    public: double suspForce = 0.0;

    /// \brief Wheel slip compliance in lateral direction;
    public: double wheelSlipComplianceLateral = 0.01;

    /// \brief Wheel slip compliance in longitudinal direction;
    public: double wheelSlipComplianceLongitudinal = 0.01;

    /// \brief Wheel spin speed in rad/s.
    public: double wheelSpeed = 0.0;

    /// \brief P gain with wheel spin speed.
    public: double wheelSpeedGain = 0.0;

    /// \brief Wheel torque in Nm.
    public: double wheelTorque = 0.0;
  };
};

// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(WheelSlipTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(TireDrum))
{
  const double metersPerMile = 1609.34;
  const double secondsPerHour = 3600.0;
  std::vector<std::string> linksToCheck{"wheel", "axle", "upright"};

  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/tire_drum.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.Run(true, 1, false);

  Entity tireCollisionEntity{kNullEntity};
  double wheelRadius = 0.0;
  double wheelNormalForce = 1000.0;
  double slipComplianceLongitudinal = 0.0;

  {
    auto ecm = server.EcmScope();
    ASSERT_TRUE(ecm.Valid());

    // Get world and gravity
    Entity worldEntity =
      ecm->EntityByComponents(components::World());

    EXPECT_NE(kNullEntity, worldEntity);

    // Get both models
    Entity tireEntity =
      ecm->EntityByComponents(components::Model(),
          components::Name("tire"));

    Entity drumEntity =
      ecm->EntityByComponents(components::Model(),
          components::Name("drum"));

    EXPECT_NE(kNullEntity, tireEntity);
    EXPECT_NE(kNullEntity, drumEntity);

    Entity wheelLinkEntity = ecm->EntityByComponents(
        components::ParentEntity(tireEntity),
        components::Name("wheel"),
        components::Link());

    Entity drumLinkEntity = ecm->EntityByComponents(
        components::ParentEntity(drumEntity),
        components::Name("link"),
        components::Link());

    EXPECT_NE(kNullEntity, wheelLinkEntity);
    EXPECT_NE(kNullEntity, drumLinkEntity);

    auto wheelInertialComp =
      ecm->Component<components::Inertial>(wheelLinkEntity);

    auto drumInertialComp =
      ecm->Component<components::Inertial>(drumLinkEntity);

    ASSERT_NE(nullptr, wheelInertialComp);
    ASSERT_NE(nullptr, drumInertialComp);

    const double wheelMass = wheelInertialComp->Data().MassMatrix().Mass();
    const double drumMass = drumInertialComp->Data().MassMatrix().Mass();

    EXPECT_DOUBLE_EQ(2.5, wheelMass);
    EXPECT_DOUBLE_EQ(10.0, drumMass);

    auto collisionWheelLinkEntity = ecm->EntityByComponents(
        components::ParentEntity(wheelLinkEntity),
        components::Name("collision"),
        components::Collision());

    auto collisionDrumLinkEntity = ecm->EntityByComponents(
        components::ParentEntity(drumLinkEntity),
        components::Name("collision"),
        components::Collision());

    EXPECT_NE(kNullEntity, collisionWheelLinkEntity);
    EXPECT_NE(kNullEntity, collisionDrumLinkEntity);

    auto wheelCollisionComp =
      ecm->Component<components::CollisionElement>(collisionWheelLinkEntity);

    auto drumCollisionComp =
      ecm->Component<components::CollisionElement>(collisionDrumLinkEntity);

    ASSERT_NE(nullptr, wheelCollisionComp);
    ASSERT_NE(nullptr, drumCollisionComp);

    ASSERT_TRUE(
        (wheelCollisionComp->Data().Geom()->Type() ==
         sdf::GeometryType::SPHERE) ||
        (wheelCollisionComp->Data().Geom()->Type() ==
         sdf::GeometryType::CYLINDER));

    ASSERT_TRUE(
        (drumCollisionComp->Data().Geom()->Type() ==
         sdf::GeometryType::SPHERE) ||
        (drumCollisionComp->Data().Geom()->Type() ==
         sdf::GeometryType::CYLINDER));

    double drumRadius = 0.0;

    if (wheelCollisionComp->Data().Geom()->Type() == sdf::GeometryType::SPHERE)
    {
      wheelRadius = wheelCollisionComp->Data().Geom()->SphereShape()->Radius();
    }
    if (wheelCollisionComp->Data().Geom()->Type() ==
        sdf::GeometryType::CYLINDER)
    {
      wheelRadius =
          wheelCollisionComp->Data().Geom()->CylinderShape()->Radius();
    }

    if (drumCollisionComp->Data().Geom()->Type() == sdf::GeometryType::SPHERE)
      drumRadius = drumCollisionComp->Data().Geom()->SphereShape()->Radius();
    if (drumCollisionComp->Data().Geom()->Type() == sdf::GeometryType::CYLINDER)
    {
      drumRadius = drumCollisionComp->Data().Geom()->CylinderShape()->Radius();
    }

    // TODO(anyone) enable below tests when kp is supported
    // auto elem = collisionComp->Data().Element();
    // ASSERT_TRUE(elem->HasElement("surface"));
    // auto surface = elem->GetElement("surface");
    // ASSERT_NE(nullptr, surface);
    // auto surfaceContact = surface->GetElement("contact");
    // auto surfaceContactOde = surfaceContact->GetElement("ode");
    // const double kp = surfaceContactOde->GetElement("kp")->Get<double>();
    // ASSERT_EQ(kp, 250e3);

    for (const auto &linkName : linksToCheck)
    {
      Entity linkEntity = ecm->EntityByComponents(
          components::ParentEntity(tireEntity),
          components::Name(linkName),
          components::Link());
      EXPECT_NE(kNullEntity, linkEntity);
      auto inertialComp = ecm->Component<components::Inertial>(linkEntity);

      EXPECT_NE(nullptr, inertialComp);
    }

    // Get axle wheel and steer joint of wheel model
    Entity wheelAxleJointEntity = ecm->EntityByComponents(
        components::ParentEntity(tireEntity),
        components::Name("axle_wheel"),
        components::Joint());

    ASSERT_NE(kNullEntity, wheelAxleJointEntity);

    Entity wheelSteerJointEntity = ecm->EntityByComponents(
        components::ParentEntity(tireEntity),
        components::Name("steer"),
        components::Joint());

    ASSERT_NE(kNullEntity, wheelSteerJointEntity);

    const double wheelSpeed =
      -25.0 * metersPerMile / secondsPerHour / wheelRadius;

    double wheelSlip1 = 0.0;
    double wheelSlip2 = 0.0;
    double slipComplianceLateral = 0.1;

    // Zero slip
    components::SlipComplianceCmd newSlipCmdComp({wheelSlip1, wheelSlip2});

    tireCollisionEntity = ecm->EntityByComponents(
        components::ParentEntity(tireEntity),
        components::Name("collision"),
        components::Collision());

    auto currSlipCmdComp =
      ecm->Component<components::SlipComplianceCmd>(tireCollisionEntity);

    if (currSlipCmdComp)
      *currSlipCmdComp = newSlipCmdComp;
    else
      ecm->CreateComponent(tireCollisionEntity, newSlipCmdComp);

    // TODO(john): Complete below tests to be equivalent to Gazebo classic's
    // tests
    WheelSlipState state0;
    state0.drumSpeed = -25.0 * metersPerMile / secondsPerHour / drumRadius;
    state0.wheelSpeed = -25.0 * metersPerMile / secondsPerHour / drumRadius;
    state0.wheelSpeedGain = 1e2;
    state0.suspForce = 1000.0;

    std::vector<WheelSlipState> states;
    {
      WheelSlipState state = state0;
      state.description = "Zero slip";
      state.steer.SetDegree(0.0);
      state.axelForceLateral = 0.0;
      state.axelForceLongitudinal = 0.0;
      states.push_back(state);
    }
    {
      WheelSlipState state = state0;
      state.description = "Lateral slip: low";
      state.steer.SetDegree(3.0);
      state.wheelSlipComplianceLateral = 0.1;
      state.axelForceLateral = -state.suspForce *
          sin(state.steer.Radian()) / state.wheelSlipComplianceLateral;
      state.axelForceLongitudinal = 0.0;
      states.push_back(state);
    }
    {
      WheelSlipState state = state0;
      state.description = "Lateral slip: high";
      state.steer.SetDegree(10);
      state.wheelSpeed *= cos(state.steer.Radian());
      state.axelForceLateral = -state.suspForce;
      state.axelForceLongitudinal = 0.0;
      states.push_back(state);
    }
    {
      WheelSlipState state = state0;
      state.description = "Longitudinal torque control: low";
      state.wheelSpeed = -1.055 * state.drumSpeed * drumRadius / wheelRadius;
      state.wheelTorque = 0.25 * state.suspForce * wheelRadius;
      state.steer.SetDegree(0.0);
      state.wheelSlipComplianceLateral = 0.1;
      state.axelForceLateral = 0.0;
      state.axelForceLongitudinal = -250.0;
      states.push_back(state);
    }
    {
      WheelSlipState state = state0;
      state.description = "Longitudinal torque control: moderate";
      state.wheelSpeed = -1.12 * state.drumSpeed * drumRadius / wheelRadius;
      state.wheelTorque = 0.5 * state.suspForce * wheelRadius;
      state.steer.SetDegree(0.0);
      state.wheelSlipComplianceLateral = 0.1;
      state.axelForceLateral = 0.0;
      state.axelForceLongitudinal = -600.0;
      states.push_back(state);
    }

    // Lateral slip: low
    wheelSlip1 = wheelSpeed / wheelNormalForce * slipComplianceLateral;
    wheelSlip2 = wheelSpeed / wheelNormalForce * slipComplianceLongitudinal;
    newSlipCmdComp = components::SlipComplianceCmd({wheelSlip1, wheelSlip2});
    ecm->CreateComponent(tireCollisionEntity, newSlipCmdComp);
  }

  server.Run(true, 250, false);

  // Lateral slip: high
  const double wheelSpeed =
    -25.0 * metersPerMile / secondsPerHour / wheelRadius;
  const double slipComplianceLateral = 1.0;
  const double wheelSlip1 =
    wheelSpeed / wheelNormalForce * slipComplianceLateral;
  const double wheelSlip2 =
    wheelSpeed / wheelNormalForce * slipComplianceLongitudinal;
  {
    auto ecm = server.EcmScope();
    ASSERT_TRUE(ecm.Valid());
    ecm->CreateComponent(tireCollisionEntity,
        components::SlipComplianceCmd({wheelSlip1, wheelSlip2}));
  }

  server.Run(true, 250, false);
}

TEST_F(WheelSlipTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(TricyclesUphill))
{
  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/trisphere_cycle_wheel_slip.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  server.Run(true, 1, false);

  const double angularSpeed = 6.0;
  double wheelRadius = 0.0;
  math::Vector3d gravityVec;
  Entity wheelRearLeftSpin0Entity{kNullEntity};
  Entity wheelRearRightSpin0Entity{kNullEntity};
  Entity wheelRearLeftSpin1Entity{kNullEntity};
  Entity wheelRearRightSpin1Entity{kNullEntity};
  Entity trisphere0FrameEntity{kNullEntity};
  Entity trisphere1FrameEntity{kNullEntity};

  {
    auto ecm = server.EcmScope();
    ASSERT_TRUE(ecm.Valid());

    // Get world and gravity
    Entity worldEntity =
      ecm->EntityByComponents(components::World());

    EXPECT_NE(kNullEntity, worldEntity);

    auto gravity = ecm->Component<components::Gravity>(worldEntity);

    ASSERT_NE(nullptr, gravity);
    gravityVec = gravity->Data();
    EXPECT_EQ(math::Vector3d(-2, 0, -9.8), gravityVec);

    // Get both models
    Entity trisphereCycle0Entity =
      ecm->EntityByComponents(components::Model(),
          components::Name("trisphere_cycle0"));

    EXPECT_NE(kNullEntity, trisphereCycle0Entity);

    Entity trisphereCycle1Entity =
      ecm->EntityByComponents(components::Model(),
          components::Name("trisphere_cycle1"));

    EXPECT_NE(kNullEntity, trisphereCycle1Entity);

    // Check rear left wheel of first model
    Entity wheelRearLeftEntity = ecm->EntityByComponents(
        components::ParentEntity(trisphereCycle0Entity),
        components::Name("wheel_rear_left"),
        components::Link());

    EXPECT_NE(kNullEntity, wheelRearLeftEntity);

    Entity wheelRearLeftCollisionEntity = ecm->EntityByComponents(
        components::ParentEntity(wheelRearLeftEntity),
        components::Collision());

    auto collisionGeometry =
      ecm->Component<components::Geometry>(wheelRearLeftCollisionEntity);
    ASSERT_NE(nullptr, collisionGeometry);
    EXPECT_EQ(sdf::GeometryType::SPHERE, collisionGeometry->Data().Type());
    ASSERT_NE(nullptr, collisionGeometry->Data().SphereShape());

    wheelRadius = collisionGeometry->Data().SphereShape()->Radius();
    EXPECT_DOUBLE_EQ(0.15, wheelRadius);

    // Get rear wheel spins of both models
    wheelRearLeftSpin0Entity = ecm->EntityByComponents(
        components::ParentEntity(trisphereCycle0Entity),
        components::Name("wheel_rear_left_spin"),
        components::Joint());

    EXPECT_NE(kNullEntity, wheelRearLeftSpin0Entity);

    wheelRearRightSpin0Entity = ecm->EntityByComponents(
        components::ParentEntity(trisphereCycle0Entity),
        components::Name("wheel_rear_right_spin"),
        components::Joint());

    EXPECT_NE(kNullEntity, wheelRearRightSpin0Entity);

    wheelRearLeftSpin1Entity = ecm->EntityByComponents(
        components::ParentEntity(trisphereCycle1Entity),
        components::Name("wheel_rear_left_spin"),
        components::Joint());

    EXPECT_NE(kNullEntity, wheelRearLeftSpin1Entity);

    wheelRearRightSpin1Entity = ecm->EntityByComponents(
        components::ParentEntity(trisphereCycle1Entity),
        components::Name("wheel_rear_right_spin"),
        components::Joint());

    EXPECT_NE(kNullEntity, wheelRearRightSpin1Entity);

    // Set speed of both models
    ecm->CreateComponent(
        wheelRearLeftSpin0Entity,
        components::JointVelocityCmd({angularSpeed}));

    ecm->CreateComponent(
        wheelRearRightSpin0Entity,
        components::JointVelocityCmd({angularSpeed}));

    ecm->CreateComponent(
        wheelRearLeftSpin1Entity,
        components::JointVelocityCmd({angularSpeed}));

    ecm->CreateComponent(
        wheelRearRightSpin1Entity,
        components::JointVelocityCmd({angularSpeed}));

    // Get frame link of first model
    trisphere0FrameEntity = ecm->EntityByComponents(
        components::ParentEntity(trisphereCycle0Entity),
        components::Name("frame"),
        components::Link());

    // Get frame link of second model
    trisphere1FrameEntity = ecm->EntityByComponents(
        components::ParentEntity(trisphereCycle1Entity),
        components::Name("frame"),
        components::Link());

    if (!ecm->Component<components::WorldLinearVelocity>(trisphere0FrameEntity))
    {
      ecm->CreateComponent(trisphere0FrameEntity,
          components::WorldLinearVelocity());
    }

    if (!ecm->Component<components::WorldLinearVelocity>(trisphere1FrameEntity))
    {
      ecm->CreateComponent(trisphere1FrameEntity,
          components::WorldLinearVelocity());
    }
  }

  // Physics removes JointVelocityCmd at the end of every step, so re-apply it
  // in PreUpdate throughout the simulation run.
  test::Relay testSlipSystem;
  testSlipSystem.OnPreUpdate([&](const UpdateInfo &,
        EntityComponentManager &_ecm)
      {
        _ecm.SetComponentData<components::JointVelocityCmd>(
          wheelRearLeftSpin0Entity, {angularSpeed});
        _ecm.SetComponentData<components::JointVelocityCmd>(
          wheelRearLeftSpin1Entity, {angularSpeed});
        _ecm.SetComponentData<components::JointVelocityCmd>(
          wheelRearRightSpin0Entity, {angularSpeed});
        _ecm.SetComponentData<components::JointVelocityCmd>(
          wheelRearRightSpin1Entity, {angularSpeed});
      });
  server.AddSystem(testSlipSystem.systemPtr);
  server.Run(true, 2000, false);

  // Slip works on DART>=6.10, which isn't available on Ubuntu Focal
#ifndef __linux__
  // compute expected slip
  // normal force as passed to Wheel Slip in test world
  const double wheelNormalForce = 32;
  const double mass = 14.5;
  const double forceRatio =
    (mass / 2) * std::abs(gravityVec.X()) / wheelNormalForce;
#endif
  const double noSlipLinearSpeed = wheelRadius * angularSpeed;

  {
    auto ecm = server.EcmScope();
    ASSERT_TRUE(ecm.Valid());

    auto wheelRearLeftVelocity =
      ecm->Component<components::JointVelocity>(wheelRearLeftSpin0Entity);
    auto wheelRearRightVelocity =
      ecm->Component<components::JointVelocity>(wheelRearRightSpin0Entity);
    auto worldVelTrisphere0 =
      ecm->Component<components::WorldLinearVelocity>(trisphere0FrameEntity);

    ASSERT_NE(nullptr, wheelRearLeftVelocity);
    ASSERT_NE(nullptr, wheelRearRightVelocity);
    ASSERT_NE(nullptr, worldVelTrisphere0);

    EXPECT_NEAR(angularSpeed, wheelRearLeftVelocity->Data()[0], 3e-3);
    EXPECT_NEAR(angularSpeed, wheelRearRightVelocity->Data()[0], 3e-3);
    EXPECT_NEAR(noSlipLinearSpeed - worldVelTrisphere0->Data()[0], 0.0, 5e-3);

    wheelRearLeftVelocity =
      ecm->Component<components::JointVelocity>(wheelRearLeftSpin1Entity);
    wheelRearRightVelocity =
      ecm->Component<components::JointVelocity>(wheelRearRightSpin1Entity);
    auto worldVelTrisphere1 =
      ecm->Component<components::WorldLinearVelocity>(trisphere1FrameEntity);

    ASSERT_NE(nullptr, wheelRearLeftVelocity);
    ASSERT_NE(nullptr, wheelRearRightVelocity);
    ASSERT_NE(nullptr, worldVelTrisphere1);

    EXPECT_NEAR(angularSpeed, wheelRearLeftVelocity->Data()[0], 3e-3);
    EXPECT_NEAR(angularSpeed, wheelRearRightVelocity->Data()[0], 3e-3);
    // Slip works on DART>=6.10, which isn't available on Ubuntu Focal
#ifndef __linux__
    EXPECT_NEAR(noSlipLinearSpeed - worldVelTrisphere1->Data()[0],
        noSlipLinearSpeed * forceRatio, 5e-3);
#endif
  }
}
