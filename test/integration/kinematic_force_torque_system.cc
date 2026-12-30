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

#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <gz/common/Util.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/vector3d.pb.h>
#include <gz/msgs/wrench.pb.h>
#include <sdf/Element.hh>

#include "gz/sim/Entity.hh"
#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/Server.hh"
#include "gz/sim/ServerConfig.hh"
#include "gz/sim/TestFixture.hh"
#include "gz/sim/Types.hh"
#include "gz/sim/components/ContactSensorData.hh"
#include "gz/sim/components/DetachableJoint.hh"
#include "gz/sim/components/JointPositionReset.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/WrenchMeasured.hh"

#include "../helpers/EnvTestFixture.hh"

using namespace gz;
using namespace sim;

namespace
{
bool IsBazelTest()
{
  std::string gzBazel;
  return common::env("GZ_BAZEL", gzBazel) && !gzBazel.empty();
}

std::string PhysicsPluginFilename()
{
  return IsBazelTest() ? "static://gz::sim::systems::Physics"
                       : "gz-sim-physics-system";
}

std::string KinematicForceTorquePluginFilename()
{
  return IsBazelTest() ? "static://gz::sim::systems::KinematicForceTorque"
                       : "gz-sim-kinematic-force-torque-system";
}

std::string ForceTorquePluginFilename()
{
  return IsBazelTest() ? "static://gz::sim::systems::ForceTorque"
                       : "gz-sim-forcetorque-system";
}

std::string BulletFeatherstoneEngineFilename()
{
  return IsBazelTest() ? "static://gz::physics::bullet_featherstone::Plugin"
                       : "gz-physics-bullet-featherstone-plugin";
}

// Build a kinematic bullet-featherstone world with a static table declared
// first (top surface at z = 0.0) so downstream probe collisions are collision2
// in Bullet, exercising swapped contact-normal orientation.
std::string BuildWorldSdf(const std::string &_kftPluginInnerXml,
                          const std::string &_modelsXml,
                          const std::string &_physicsExtraXml = "")
{
  return R"xml(
    <?xml version="1.0"?>
    <sdf version="1.9">
      <world name="kinematic_ft_world">
        <gravity>0 0 -9.8</gravity>
        <physics name="1ms" type="ignored">
          <max_step_size>0.001</max_step_size>
          <real_time_factor>0</real_time_factor>
        </physics>
        <plugin filename=")xml" + PhysicsPluginFilename() + R"xml("
                name="gz::sim::systems::Physics">
          )xml" + _physicsExtraXml + R"xml(
          <kinematic>
            <enabled>true</enabled>
            <contacts><enabled>false</enabled></contacts>
          </kinematic>
        </plugin>
        <plugin filename=")xml" + KinematicForceTorquePluginFilename() + R"xml("
                name="gz::sim::systems::KinematicForceTorque">
          )xml" + _kftPluginInnerXml + R"xml(
        </plugin>
        <plugin filename=")xml" + ForceTorquePluginFilename() + R"xml("
                name="gz::sim::systems::ForceTorque"/>

        <model name="table">
          <static>true</static>
          <pose>0 0 -0.5 0 0 0</pose>
          <link name="table_link">
            <collision name="table_col">
              <geometry><box><size>2.0 2.0 1.0</size></box></geometry>
            </collision>
          </link>
        </model>
        )xml" + _modelsXml + R"xml(
      </world>
    </sdf>)xml";
}

std::string ProbeModelSdf(const std::string &_tipCollisionXml,
                          const std::string &_ftJointPose = "0 0 0 0 0 0",
                          const std::string &_sensorFrame = "child",
                          const std::string &_extraXml = "")
{
  return R"xml(
    <model name="probe">
      <pose>0 0 0.20 0 0 0</pose>
      <link name="flange">
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
        <collision name="flange_col">
          <geometry><sphere><radius>0.02</radius></sphere></geometry>
        </collision>
      </link>
      <link name="tool">
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
        )xml" + _tipCollisionXml + R"xml(
      </link>
      <joint name="ft_joint" type="fixed">
        <pose>)xml" + _ftJointPose + R"xml(</pose>
        <parent>flange</parent>
        <child>tool</child>
        <sensor name="wrist_ft" type="force_torque">
          <always_on>true</always_on>
          <update_rate>0</update_rate>
          <force_torque>
            <frame>)xml" + _sensorFrame + R"xml(</frame>
            <measure_direction>child_to_parent</measure_direction>
          </force_torque>
        </sensor>
      </joint>
      )xml" + _extraXml + R"xml(
    </model>)xml";
}

const char kSphereTipXml[] = R"xml(
  <collision name="tip_col">
    <pose>0.10 0 -0.10 0 0 0</pose>
    <geometry><sphere><radius>0.05</radius></sphere></geometry>
    <surface>
      <contact><collide_without_contact>true</collide_without_contact></contact>
    </surface>
  </collision>)xml";

class ProbeHarness
{
  public: explicit ProbeHarness(const std::string &_worldSdf)
  {
    ServerConfig config;
    config.SetPhysicsEngine(BulletFeatherstoneEngineFilename());
    config.SetSdfString(_worldSdf);
    this->fixture = std::make_unique<TestFixture>(config);
    this->fixture
        ->OnConfigure([this](const Entity &,
                             const std::shared_ptr<const sdf::Element> &,
                             EntityComponentManager &_ecm, EventManager &)
        {
          this->probeModel = _ecm.EntityByName("probe").value_or(kNullEntity);
          this->ftSensor = _ecm.EntityByName("wrist_ft").value_or(kNullEntity);
          this->flangeCol =
              _ecm.EntityByName("flange_col").value_or(kNullEntity);
          this->liftJoint =
              _ecm.EntityByName("lift_joint").value_or(kNullEntity);
          ASSERT_NE(this->ftSensor, kNullEntity);
          _ecm.CreateComponent(this->ftSensor, components::WrenchMeasured());
        })
        .OnPreUpdate([this](const UpdateInfo &, EntityComponentManager &_ecm)
        {
          if (this->nextPose.has_value() && this->probeModel != kNullEntity)
          {
            Model(this->probeModel).SetWorldPoseCmd(_ecm, *this->nextPose);
            this->nextPose.reset();
          }
          if (this->nextLiftPos.has_value() && this->liftJoint != kNullEntity)
          {
            _ecm.SetComponentData<components::JointPositionReset>(
                this->liftJoint, {*this->nextLiftPos});
            this->nextLiftPos.reset();
          }
        })
        .OnPostUpdate([this](const UpdateInfo &,
                             const EntityComponentManager &_ecm)
        {
          if (this->flangeCol != kNullEntity)
          {
            this->flangeHasContactData = _ecm.EntityHasComponentType(
                this->flangeCol, components::ContactSensorData::typeId);
          }
          if (const auto *w =
                  _ecm.Component<components::WrenchMeasured>(this->ftSensor);
              w != nullptr)
          {
            this->latestWrench = w->Data();
          }
        })
        .Finalize();
  }

  public: const msgs::Wrench &Step(int _iterations = 3)
  {
    this->fixture->Server()->Run(/*_blocking=*/true, _iterations,
                                 /*_paused=*/false);
    return this->latestWrench;
  }

  public: const msgs::Wrench &MoveTo(const math::Pose3d &_pose,
                                     int _iterations = 3)
  {
    this->nextPose = _pose;
    return this->Step(_iterations);
  }

  public: const msgs::Wrench &SetLiftPos(double _pos, int _iterations = 3)
  {
    this->nextLiftPos = _pos;
    return this->Step(_iterations);
  }

  public: bool FlangeHasContactData() const
  {
    return this->flangeHasContactData;
  }

  private: std::unique_ptr<TestFixture> fixture;
  private: Entity probeModel{kNullEntity};
  private: Entity ftSensor{kNullEntity};
  private: Entity flangeCol{kNullEntity};
  private: Entity liftJoint{kNullEntity};
  private: std::optional<math::Pose3d> nextPose;
  private: std::optional<double> nextLiftPos;
  private: bool flangeHasContactData{true};
  private: msgs::Wrench latestWrench;
};

class KinematicForceTorqueIntegrationTest
    : public InternalFixture<::testing::Test>
{
};

//////////////////////////////////////////////////
// Verifies end-to-end Physics + KinematicForceTorque + ForceTorque execution:
// rotated joint frame X_CJ, moment arm, swapped col2 normal sign, parent-link
// exclusion, depth increase, and retraction back to zero.
TEST_F(KinematicForceTorqueIntegrationTest,
       SynthesizesForceAndMomentArmInRotatedJointFrameAndRetracts)
{
  ProbeHarness harness(BuildWorldSdf(
      "<contact_stiffness>10000.0</contact_stiffness>",
      ProbeModelSdf(kSphereTipXml, "0 0 0 0 0 1.5707963267948966", "sensor")));

  // 1) Free space (sphere bottom at z = +0.05 m): zero wrench, and parent
  //    collision above ft_joint must not have ContactSensorData enabled.
  const auto &w0 = harness.Step(2);
  EXPECT_FALSE(harness.FlangeHasContactData());
  EXPECT_NEAR(w0.force().x(), 0.0, 1e-5);
  EXPECT_NEAR(w0.force().y(), 0.0, 1e-5);
  EXPECT_NEAR(w0.force().z(), 0.0, 1e-5);

  // 2) Move to z = 0.149 -> 1 mm penetration -> F_ext_W = (0, 0, +10) N at
  //    x = +0.10 m -> tau_ext_W = (0, -1.0, 0) N*m.
  //    In sensor/joint frame J rotated +90 deg around +Z (+X_J = +Y_W,
  //    +Y_J = -X_W, +Z_J = +Z_W): F_J = (0, 0, +10), tau_J = (-1.0, 0, 0).
  const auto &w1 = harness.MoveTo({0.0, 0.0, 0.149, 0.0, 0.0, 0.0}, 2);
  EXPECT_NEAR(w1.force().x(), 0.0, 1e-4);
  EXPECT_NEAR(w1.force().y(), 0.0, 1e-4);
  EXPECT_NEAR(w1.force().z(), 10.0, 1e-2);
  EXPECT_NEAR(w1.torque().x(), -1.0, 1e-2);
  EXPECT_NEAR(w1.torque().y(), 0.0, 1e-4);
  EXPECT_NEAR(w1.torque().z(), 0.0, 1e-4);

  // 3) Push to z = 0.148 -> 2 mm penetration -> doubles force and torque.
  const auto &w2 = harness.MoveTo({0.0, 0.0, 0.148, 0.0, 0.0, 0.0}, 2);
  EXPECT_NEAR(w2.force().z(), 20.0, 1e-2);
  EXPECT_NEAR(w2.torque().x(), -2.0, 1e-2);

  // 4) Retract above table -> wrench returns to zero.
  const auto &w3 = harness.MoveTo({0.0, 0.0, 0.20, 0.0, 0.0, 0.0}, 2);
  EXPECT_NEAR(w3.force().z(), 0.0, 1e-5);
  EXPECT_NEAR(w3.torque().x(), 0.0, 1e-5);
}

//////////////////////////////////////////////////
// Verifies default (60,000 N/m) and invalid (< 0) <contact_stiffness> fallback,
// plus additive superposition onto Bullet's real gravitational joint feedback.
TEST_F(KinematicForceTorqueIntegrationTest,
       UsesDefaultAndFallbackStiffnessAndSuperposesGravity)
{
  // Default (omitted) and invalid non-positive stiffness both use 60,000 N/m:
  // 1 mm penetration -> +60 N.
  for (const std::string &kftXml :
       {std::string(""),
        std::string("<contact_stiffness>-100</contact_stiffness>")})
  {
    ProbeHarness harness(BuildWorldSdf(kftXml, ProbeModelSdf(kSphereTipXml)));
    const auto &w = harness.MoveTo({0.0, 0.0, 0.149, 0.0, 0.0, 0.0});
    EXPECT_NEAR(w.force().z(), 60.0, 1e-1);
  }

  // Real gravitational joint feedback superposition: anchor a base link to
  // world via a fixed joint and swing the tool over a static step via a
  // vertical-axis revolute joint. Because the Z revolute axis supports
  // gravity, Bullet populates real -9.8 N gravitational feedback on ft_joint
  // while KinematicForceTorque superposes contact wrenches onto it.
  const std::string kSwingXml = R"xml(
    <link name="base">
      <inertial>
        <mass>1.0</mass>
        <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
      </inertial>
    </link>
    <joint name="world_to_base" type="fixed">
      <parent>world</parent>
      <child>base</child>
    </joint>
    <joint name="lift_joint" type="revolute">
      <parent>base</parent>
      <child>flange</child>
      <axis><xyz>0 0 1</xyz></axis>
    </joint>)xml";
  // Static step at x = -0.10 with top surface at z = +0.051 (1 mm above the
  // sphere bottom at z = +0.050 when swung to yaw = pi).
  const std::string kStepModelXml = R"xml(
    <model name="step">
      <static>true</static>
      <pose>-0.10 0 0.0255 0 0 0</pose>
      <link name="step_link">
        <collision name="step_col">
          <geometry><box><size>0.15 0.15 0.051</size></box></geometry>
        </collision>
      </link>
    </model>)xml";
  ProbeHarness gravHarness(BuildWorldSdf(
      "<contact_stiffness>10000.0</contact_stiffness>",
      kStepModelXml +
          ProbeModelSdf(kSphereTipXml, "0 0 0 0 0 0", "child", kSwingXml),
      "<enforce_fixed_constraint>1</enforce_fixed_constraint>"));

  // 1) Free space (yaw = 0, tip at x = +0.10): pure -9.8 N real gravity.
  EXPECT_NEAR(gravHarness.Step().force().z(), -9.8, 1e-2);

  // 2) Swing to yaw = pi (tip at x = -0.10, 1 mm into step -> +10.0 N):
  //    superposed reading = -9.8 + 10.0 = +0.2 N.
  EXPECT_NEAR(gravHarness.SetLiftPos(GZ_PI).force().z(), 0.2, 1e-2);

  // 3) Swing back to yaw = 0 -> returns to pure -9.8 N gravity.
  EXPECT_NEAR(gravHarness.SetLiftPos(0.0).force().z(), -9.8, 1e-2);
}

//////////////////////////////////////////////////
// Verifies nested-model scoped link resolution, prismatic downstream links,
// runtime DetachableJoint attach/detach, internal pinch contact cancellation,
// and external contact propagation through the grasped payload.
TEST_F(KinematicForceTorqueIntegrationTest,
       ArticulatedNestedGripperAndDetachablePayloadIgnoreInternalContacts)
{
  const std::string kModelsXml = R"xml(
    <model name="robot">
      <pose>0 0 0.20 0 0 0</pose>
      <link name="flange">
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
      </link>
      <link name="tool_mount">
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
      </link>
      <model name="gripper">
        <link name="palm">
          <inertial>
            <mass>0.5</mass>
            <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
          </inertial>
        </link>
        <link name="finger">
          <pose>-0.06 0 -0.152 0 0 0</pose>
          <inertial>
            <mass>0.2</mass>
            <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
          </inertial>
          <collision name="finger_col">
            <geometry><box><size>0.04 0.04 0.04</size></box></geometry>
            <surface>
              <contact>
                <collide_without_contact>true</collide_without_contact>
              </contact>
            </surface>
          </collision>
        </link>
        <joint name="finger_joint" type="prismatic">
          <parent>palm</parent>
          <child>finger</child>
          <axis><xyz>1 0 0</xyz></axis>
        </joint>
      </model>
      <joint name="ft_joint" type="fixed">
        <parent>flange</parent>
        <child>tool_mount</child>
        <sensor name="wrist_ft" type="force_torque">
          <always_on>true</always_on>
          <update_rate>0</update_rate>
          <force_torque>
            <frame>child</frame>
            <measure_direction>child_to_parent</measure_direction>
          </force_torque>
        </sensor>
      </joint>
      <joint name="mount_to_gripper" type="fixed">
        <parent>tool_mount</parent>
        <child>gripper::palm</child>
      </joint>
    </model>

    <!-- Payload sphere (radius 0.05 m) centered at (0, 0, 0.048):
         penetrates table (z = 0) by 2 mm (+Z), and overlaps finger box
         (x in [-0.08, -0.04], z in [0.028, 0.068]) by 10 mm purely along X
         (internal pinch once attached). -->
    <model name="payload">
      <pose>0 0 0.048 0 0 0</pose>
      <link name="payload_link">
        <inertial>
          <mass>0.5</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
        <collision name="payload_col">
          <geometry><sphere><radius>0.05</radius></sphere></geometry>
          <surface>
            <contact>
              <collide_without_contact>true</collide_without_contact>
            </contact>
          </surface>
        </collision>
      </link>
    </model>)xml";

  ServerConfig config;
  config.SetPhysicsEngine(BulletFeatherstoneEngineFilename());
  config.SetSdfString(
      BuildWorldSdf("<contact_stiffness>10000.0</contact_stiffness>",
                    kModelsXml));

  TestFixture fixture(config);
  Entity ftSensor = kNullEntity;
  Entity fingerLink = kNullEntity;
  Entity payloadLink = kNullEntity;
  Entity payloadJoint = kNullEntity;
  enum class Action { kNone, kAttach, kDetach };
  Action pendingAction = Action::kNone;
  msgs::Wrench latestWrench;

  fixture
      .OnConfigure([&](const Entity &,
                       const std::shared_ptr<const sdf::Element> &,
                       EntityComponentManager &_ecm, EventManager &)
      {
        ftSensor = _ecm.EntityByName("wrist_ft").value_or(kNullEntity);
        fingerLink = _ecm.EntityByName("finger").value_or(kNullEntity);
        payloadLink = _ecm.EntityByName("payload_link").value_or(kNullEntity);
        ASSERT_NE(ftSensor, kNullEntity);
        ASSERT_NE(fingerLink, kNullEntity);
        ASSERT_NE(payloadLink, kNullEntity);
        _ecm.CreateComponent(ftSensor, components::WrenchMeasured());
      })
      .OnPreUpdate([&](const UpdateInfo &, EntityComponentManager &_ecm)
      {
        if (pendingAction == Action::kAttach)
        {
          payloadJoint = _ecm.CreateEntity();
          _ecm.CreateComponent(
              payloadJoint,
              components::DetachableJoint({fingerLink, payloadLink, "fixed"}));
          pendingAction = Action::kNone;
        }
        else if (pendingAction == Action::kDetach &&
                 payloadJoint != kNullEntity)
        {
          _ecm.RequestRemoveEntity(payloadJoint);
          payloadJoint = kNullEntity;
          pendingAction = Action::kNone;
        }
      })
      .OnPostUpdate([&](const UpdateInfo &, const EntityComponentManager &_ecm)
      {
        if (const auto *w =
                _ecm.Component<components::WrenchMeasured>(ftSensor);
            w != nullptr)
        {
          latestWrench = w->Data();
        }
      })
      .Finalize();

  // 1) Before attaching payload: finger <-> payload is an EXTERNAL contact
  //    producing lateral force along X and zero Z contact.
  fixture.Server()->Run(/*_blocking=*/true, /*_iterations=*/3,
                        /*_paused=*/false);
  EXPECT_GT(std::abs(latestWrench.force().x()), 50.0);
  EXPECT_NEAR(latestWrench.force().z(), 0.0, 1e-2);

  // 2) Attach payload via DetachableJoint: finger <-> payload becomes INTERNAL
  //    (X force drops to ~0), while payload <-> table (2 mm depth) contributes
  //    +20 N along +Z.
  pendingAction = Action::kAttach;
  fixture.Server()->Run(/*_blocking=*/true, /*_iterations=*/3,
                        /*_paused=*/false);
  EXPECT_NEAR(latestWrench.force().x(), 0.0, 1e-2);
  EXPECT_NEAR(latestWrench.force().y(), 0.0, 1e-2);
  EXPECT_NEAR(latestWrench.force().z(), 20.0, 2e-1);

  // 3) Detach payload: payload <-> table contact no longer contributes to Z,
  //    and finger <-> payload becomes external again.
  pendingAction = Action::kDetach;
  fixture.Server()->Run(/*_blocking=*/true, /*_iterations=*/3,
                        /*_paused=*/false);
  EXPECT_GT(std::abs(latestWrench.force().x()), 50.0);
  EXPECT_NEAR(latestWrench.force().z(), 0.0, 1e-2);
}

//////////////////////////////////////////////////
// Verifies that a multi-point box-on-table contact distributes contactStiffness
// across active manifold points (giving k * mean_depth instead of N * k * d)
// and produces alignment torque when tilted.
TEST_F(KinematicForceTorqueIntegrationTest,
       MultiPointBoxManifoldMaintainsMacroscopicStiffnessAndAlignmentTorque)
{
  const std::string kBoxTipXml = R"xml(
    <collision name="pad_col">
      <geometry><box><size>0.10 0.10 0.10</size></box></geometry>
      <surface>
        <contact>
          <collide_without_contact>true</collide_without_contact>
        </contact>
      </surface>
    </collision>)xml";

  ProbeHarness harness(BuildWorldSdf(
      "<contact_stiffness>10000.0</contact_stiffness>",
      ProbeModelSdf(kBoxTipXml)));

  // 1) Flat 0.10 m square face pushed 1 mm into table (z = 0.049):
  //    despite multi-point face contact, force is k * 0.001 = 10 N (not 40 N),
  //    with ~zero alignment torque.
  const auto &wFlat = harness.MoveTo({0.0, 0.0, 0.049, 0.0, 0.0, 0.0});
  EXPECT_NEAR(wFlat.force().z(), 10.0, 0.5);
  EXPECT_NEAR(wFlat.torque().x(), 0.0, 0.05);
  EXPECT_NEAR(wFlat.torque().y(), 0.0, 0.05);

  // 2) Pitch -0.01 rad around +Y at z = 0.0485 (center depth 1.5 mm):
  //    left edge (-X) penetrates deeper (~2 mm) than right edge (+X, ~1 mm),
  //    giving F_z ~ 15 N and positive +Y alignment torque.
  const auto &wTilt = harness.MoveTo({0.0, 0.0, 0.0485, 0.0, -0.01, 0.0});
  EXPECT_NEAR(wTilt.force().z(), 15.0, 1.0);
  EXPECT_GT(wTilt.torque().y(), 0.1);
}

//////////////////////////////////////////////////
// Verifies that in a mixed kinematic/dynamic subtree below a force-torque
// sensor, dynamic downstream links are skipped (avoiding double-counting on
// top of Bullet's real contact forces) while kinematic downstream links still
// synthesize Hookean contact wrenches.
TEST_F(KinematicForceTorqueIntegrationTest,
       SkipsDynamicLinksBelowSensorWhileSynthesizingKinematicContacts)
{
  // World-fixed base -> revolute lift_joint -> kinematic flange -> ft_joint ->
  // kinematic palm (mass 1 kg, sphere at x = -0.10 penetrating a static step
  // by 1 mm -> +100 N at k = 100,000 N/m) -> revolute hinge -> dynamic arm
  // (mass 2 kg, COM at x = +0.50, resting on the static table at x = +1.00
  // with soft Bullet contact kp = 10,000 N/m so equilibrium penetration is
  // ~1 mm). At static equilibrium:
  //   - Bullet provides -9.8 N (palm weight) - ~9.8 N (half of arm weight at
  //     the hinge) = ~-19.6 N.
  //   - KinematicForceTorque adds +100 N for the kinematic palm only, skipping
  //     the dynamic arm (which would otherwise add another ~+100 N).
  const std::string kStepAndMixedModelXml = R"xml(
    <model name="step">
      <static>true</static>
      <pose>-0.10 0 0.0255 0 0 0</pose>
      <link name="step_link">
        <collision name="step_col">
          <geometry><box><size>0.15 0.15 0.051</size></box></geometry>
        </collision>
      </link>
    </model>

    <model name="mixed_arm">
      <pose>0 0 0.20 0 0 0</pose>
      <link name="base">
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
      </link>
      <link name="flange">
        <kinematic>true</kinematic>
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
      </link>
      <link name="palm">
        <kinematic>true</kinematic>
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
        <collision name="palm_col">
          <pose>-0.10 0 -0.10 0 0 0</pose>
          <geometry><sphere><radius>0.05</radius></sphere></geometry>
          <surface>
            <contact>
              <collide_without_contact>true</collide_without_contact>
            </contact>
          </surface>
        </collision>
      </link>
      <link name="dyn_arm">
        <kinematic>false</kinematic>
        <inertial>
          <pose>0.5 0 0 0 0 0</pose>
          <mass>2.0</mass>
          <inertia><ixx>0.05</ixx><iyy>0.2</iyy><izz>0.2</izz></inertia>
        </inertial>
        <collision name="dyn_tip_col">
          <pose>1.0 0 -0.15 0 0 0</pose>
          <geometry><sphere><radius>0.05</radius></sphere></geometry>
          <surface>
            <contact>
              <bullet>
                <kp>10000.0</kp>
                <kd>500.0</kd>
              </bullet>
            </contact>
          </surface>
        </collision>
      </link>
      <joint name="world_to_base" type="fixed">
        <parent>world</parent>
        <child>base</child>
      </joint>
      <joint name="lift_joint" type="revolute">
        <parent>base</parent>
        <child>flange</child>
        <axis><xyz>0 0 1</xyz></axis>
      </joint>
      <joint name="ft_joint" type="fixed">
        <parent>flange</parent>
        <child>palm</child>
        <sensor name="wrist_ft" type="force_torque">
          <always_on>true</always_on>
          <update_rate>0</update_rate>
          <force_torque>
            <frame>child</frame>
            <measure_direction>child_to_parent</measure_direction>
          </force_torque>
        </sensor>
      </joint>
      <joint name="hinge" type="revolute">
        <parent>palm</parent>
        <child>dyn_arm</child>
        <axis>
          <xyz>0 1 0</xyz>
          <dynamics><damping>2.0</damping></dynamics>
        </axis>
      </joint>
    </model>)xml";

  ServerConfig config;
  config.SetPhysicsEngine(BulletFeatherstoneEngineFilename());
  config.SetSdfString(BuildWorldSdf(
      "<contact_stiffness>100000.0</contact_stiffness>",
      kStepAndMixedModelXml,
      "<enforce_fixed_constraint>1</enforce_fixed_constraint>"));

  Entity ftSensor = kNullEntity;
  Entity dynTipCol = kNullEntity;
  msgs::Wrench latestWrench;
  double dynTipMaxDepth = 0.0;

  TestFixture fixture(config);
  fixture
      .OnConfigure([&](const Entity &,
                       const std::shared_ptr<const sdf::Element> &,
                       EntityComponentManager &_ecm, EventManager &)
      {
        ftSensor = _ecm.EntityByName("wrist_ft").value_or(kNullEntity);
        dynTipCol = _ecm.EntityByName("dyn_tip_col").value_or(kNullEntity);
        ASSERT_NE(ftSensor, kNullEntity);
        ASSERT_NE(dynTipCol, kNullEntity);
        _ecm.CreateComponent(ftSensor, components::WrenchMeasured());
      })
      .OnPostUpdate([&](const UpdateInfo &, const EntityComponentManager &_ecm)
      {
        if (const auto *w =
                _ecm.Component<components::WrenchMeasured>(ftSensor);
            w != nullptr)
        {
          latestWrench = w->Data();
        }
        dynTipMaxDepth = 0.0;
        if (const auto *cd =
                _ecm.Component<components::ContactSensorData>(dynTipCol);
            cd != nullptr)
        {
          for (int i = 0; i < cd->Data().contact_size(); ++i)
          {
            const auto &c = cd->Data().contact(i);
            for (int j = 0; j < c.depth_size(); ++j)
              dynTipMaxDepth = std::max(dynTipMaxDepth, c.depth(j));
          }
        }
      })
      .Finalize();

  // Let the dynamic arm settle onto the table.
  fixture.Server()->Run(/*_blocking=*/true, /*_iterations=*/400,
                        /*_paused=*/false);

  // Confirm the dynamic tip is actually penetrating the table enough that
  // double-counting at k = 100,000 N/m would inject > 50 N.
  EXPECT_GT(dynTipMaxDepth, 5e-4);

  // Expected reading: -9.8 (palm gravity) - 9.8 (dyn_arm hinge reaction)
  // + 100.0 (kinematic palm step contact) = +80.4 N.
  EXPECT_NEAR(latestWrench.force().z(), 80.4, 1.5);
}
}  // namespace
