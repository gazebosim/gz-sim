/*
 * Copyright (C) 2019 Open Source Robotics Foundation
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
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <gz/msgs/empty.pb.h>
#include <gz/msgs/twist.pb.h>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/msgs/Utility.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Link.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/Server.hh"
#include "test_config.hh"

#include "gz/sim/components/DetachableJoint.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/PoseCmd.hh"

#include "../helpers/Relay.hh"
#include "../helpers/EnvTestFixture.hh"

using namespace gz;
using namespace sim;

/// \brief Test DetachableJoint system
class DetachableJointTest : public InternalFixture<::testing::Test>
{
  public: void StartServer(const std::string &_sdfFile)
  {
    ServerConfig serverConfig;
    serverConfig.SetSdfFile(std::string(PROJECT_SOURCE_PATH) + _sdfFile);
    this->server = std::make_unique<Server>(serverConfig);

    EXPECT_FALSE(this->server->Running());
    EXPECT_FALSE(*this->server->Running(0));
  }

  /// \brief Get the current pose of a model by name.
  /// \param[in] _modelName Name of the model.
  /// \return The model pose, or std::nullopt if not found.
  public: std::optional<math::Pose3d> ModelPose(const std::string &_modelName)
  {
    auto ecm = this->server->EcmScope();
    if (!ecm)
      return std::nullopt;

    auto entity = ecm->EntityByComponents(
        components::Model(), components::Name(_modelName));
    if (kNullEntity == entity)
      return std::nullopt;

    auto *pose = ecm->Component<components::Pose>(entity);
    if (!pose)
      return std::nullopt;

    return pose->Data();
  }

  /// \brief Get the current pose of a link by name.
  /// \param[in] _linkName Name of the link.
  /// \return The link pose, or std::nullopt if not found.
  public: std::optional<math::Pose3d> LinkPose(const std::string &_linkName)
  {
    auto ecm = this->server->EcmScope();
    if (!ecm)
      return std::nullopt;

    auto entity = ecm->EntityByComponents(
        components::Link(), components::Name(_linkName));
    if (kNullEntity == entity)
      return std::nullopt;

    auto *pose = ecm->Component<components::Pose>(entity);
    if (!pose)
      return std::nullopt;

    return pose->Data();
  }

  public: std::unique_ptr<Server> server;
};

/////////////////////////////////////////////////
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(DetachableJointTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(StartConnected))
{
  using namespace std::chrono_literals;

  this->StartServer(common::joinPaths("/test", "worlds",
       "detachable_joint.sdf"));

  const std::size_t nIters{20};
  this->server->Run(true, 1, false);
  const auto m1Initial = this->ModelPose("M1");
  const auto m2Initial = this->ModelPose("M2");
  ASSERT_TRUE(m1Initial.has_value());
  ASSERT_TRUE(m2Initial.has_value());

  this->server->Run(true, nIters - 1, false);
  const auto m1Attached = this->ModelPose("M1");
  const auto m2Attached = this->ModelPose("M2");
  ASSERT_TRUE(m1Attached.has_value());
  ASSERT_TRUE(m2Attached.has_value());

  // Model1 is on the ground. It shouldn't move
  EXPECT_EQ(*m1Initial, *m1Attached);

  // Model2 is rigidly connected to Model1 which isn't moving so it should
  // remain at rest.
  EXPECT_EQ(*m2Initial, *m2Attached);

  transport::Node node;
  auto pub = node.Advertise<msgs::Empty>("/model/M1/detachable_joint/detach");
  pub.Publish(msgs::Empty());
  std::this_thread::sleep_for(250ms);

  const std::size_t nItersAfterDetach{100};
  this->server->Run(true, 1, false);
  const auto m1DetachedStart = this->ModelPose("M1");
  const auto m2DetachedStart = this->ModelPose("M2");
  ASSERT_TRUE(m1DetachedStart.has_value());
  ASSERT_TRUE(m2DetachedStart.has_value());

  this->server->Run(true, nItersAfterDetach - 1, false);
  const auto m1DetachedEnd = this->ModelPose("M1");
  const auto m2DetachedEnd = this->ModelPose("M2");
  ASSERT_TRUE(m1DetachedEnd.has_value());
  ASSERT_TRUE(m2DetachedEnd.has_value());

  // Model1 is still on the ground. It shouldn't move
  EXPECT_EQ(*m1DetachedStart, *m1DetachedEnd);

  // Model2 is now detached. It should be falling
  const double expDist =
      0.5 * 9.8 * std::pow(static_cast<double>(nItersAfterDetach - 1) / 1000,
                           2);
  // Due integration error, we check that the travelled distance is greater than
  // the expected distance.
  EXPECT_GT(m2DetachedStart->Pos().Z() - m2DetachedEnd->Pos().Z(), expDist);
}

/////////////////////////////////////////////////
TEST_F(DetachableJointTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(ResetReattaches))
{
  using namespace std::chrono_literals;

  this->StartServer(common::joinPaths("/test", "worlds",
       "detachable_joint.sdf"));

  this->server->Run(true, 1, false);
  const auto m2Start = this->ModelPose("M2");
  ASSERT_TRUE(m2Start.has_value());

  this->server->Run(true, 19, false);
  const auto initialM2Pose = this->ModelPose("M2");
  ASSERT_TRUE(initialM2Pose.has_value());
  EXPECT_EQ(*m2Start, *initialM2Pose);

  transport::Node node;
  auto pub = node.Advertise<msgs::Empty>("/model/M1/detachable_joint/detach");
  pub.Publish(msgs::Empty());
  std::this_thread::sleep_for(250ms);

  this->server->Run(true, 1, false);
  const auto m2DetachedStart = this->ModelPose("M2");
  ASSERT_TRUE(m2DetachedStart.has_value());

  this->server->Run(true, 99, false);
  const auto m2DetachedEnd = this->ModelPose("M2");
  ASSERT_TRUE(m2DetachedEnd.has_value());
  EXPECT_GT(m2DetachedStart->Pos().Z(), m2DetachedEnd->Pos().Z());

  // Reset should restore the startup attached state, even after a detach.
  this->server->ResetAll();
  this->server->Run(true, 1, false);
  const auto m2ResetStart = this->ModelPose("M2");
  ASSERT_TRUE(m2ResetStart.has_value());

  this->server->Run(true, 99, false);
  const auto m2ResetEnd = this->ModelPose("M2");
  ASSERT_TRUE(m2ResetEnd.has_value());
  EXPECT_GE(m2ResetEnd->Pos().Z(), m2ResetStart->Pos().Z());
  EXPECT_NEAR(initialM2Pose->Pos().Z(), m2ResetEnd->Pos().Z(), 1e-3);
}

/////////////////////////////////////////////////
TEST_F(DetachableJointTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(LinksInSameModel))
{
  using namespace std::chrono_literals;

  this->StartServer(common::joinPaths("/test", "worlds",
       "detachable_joint.sdf"));

  const std::size_t nIters{20};
  this->server->Run(true, 1, false);
  const auto b1Initial = this->LinkPose("body1");
  const auto b2Initial = this->LinkPose("body2");
  ASSERT_TRUE(b1Initial.has_value());
  ASSERT_TRUE(b2Initial.has_value());

  this->server->Run(true, nIters - 1, false);
  const auto b1Attached = this->LinkPose("body1");
  const auto b2Attached = this->LinkPose("body2");
  ASSERT_TRUE(b1Attached.has_value());
  ASSERT_TRUE(b2Attached.has_value());

  // body1 is on the ground. It shouldn't move
  EXPECT_EQ(*b1Initial, *b1Attached);

  // body2 is connected to body1 with a fixed joint so it should remain at rest
  // as well.
  EXPECT_EQ(*b2Initial, *b2Attached);

  transport::Node node;
  auto pub = node.Advertise<msgs::Empty>("/model/M3/detachable_joint/detach");
  pub.Publish(msgs::Empty());
  std::this_thread::sleep_for(250ms);

  const std::size_t nItersAfterDetach{100};
  this->server->Run(true, 1, false);
  const auto b1DetachedStart = this->LinkPose("body1");
  const auto b2DetachedStart = this->LinkPose("body2");
  ASSERT_TRUE(b1DetachedStart.has_value());
  ASSERT_TRUE(b2DetachedStart.has_value());

  this->server->Run(true, nItersAfterDetach - 1, false);
  const auto b1DetachedEnd = this->LinkPose("body1");
  const auto b2DetachedEnd = this->LinkPose("body2");
  ASSERT_TRUE(b1DetachedEnd.has_value());
  ASSERT_TRUE(b2DetachedEnd.has_value());

  // body1 is still on the ground. It shouldn't move
  EXPECT_EQ(*b1DetachedStart, *b1DetachedEnd);

  // body2 is now detached. It should be falling
  const double expDist =
      0.5 * 9.81 * std::pow(static_cast<double>(nItersAfterDetach - 1) / 1000,
                            2);
  // Due integration error, we check that the travelled distance is greater than
  // the expected distance.
  EXPECT_GT(b2DetachedStart->Pos().Z() - b2DetachedEnd->Pos().Z(), expDist);
}

/////////////////////////////////////////////////
TEST_F(DetachableJointTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(NestedModelsWithSameName))
{
  using namespace std::chrono_literals;

  this->StartServer(common::joinPaths("/test", "worlds",
       "detachable_joint_child.sdf"));

  auto childPose = [&](const std::string &_parentName)
      -> std::optional<math::Pose3d>
  {
    auto ecm = this->server->EcmScope();
    if (!ecm)
      return std::nullopt;

    auto parentEntity = ecm->EntityByComponents(
        components::Model(), components::Name(_parentName));
    if (kNullEntity == parentEntity)
      return std::nullopt;

    auto childEntity = Model(parentEntity).ModelByName(*ecm, "child_model");
    if (kNullEntity == childEntity)
      return std::nullopt;

    auto *pose = ecm->Component<components::Pose>(childEntity);
    if (!pose)
      return std::nullopt;

    return pose->Data();
  };

  const std::size_t nIters{20};
  this->server->Run(true, 1, false);
  const auto childM4Initial = childPose("M4");
  const auto childM5Initial = childPose("M5");
  ASSERT_TRUE(childM4Initial.has_value());
  ASSERT_TRUE(childM5Initial.has_value());

  this->server->Run(true, nIters - 1, false);
  const auto childM4Attached = childPose("M4");
  const auto childM5Attached = childPose("M5");
  ASSERT_TRUE(childM4Attached.has_value());
  ASSERT_TRUE(childM5Attached.has_value());

  // Children of model4 and model5 should not move as they are held
  // in place
  EXPECT_EQ(*childM4Initial, *childM4Attached);
  EXPECT_EQ(*childM5Initial, *childM5Attached);

  // Release M5's child only
  transport::Node node;
  auto pub = node.Advertise<msgs::Empty>("/model/M5/detachable_joint/detach");
  pub.Publish(msgs::Empty());
  std::this_thread::sleep_for(250ms);

  this->server->Run(true, nIters, false);
  const auto childM4Final = childPose("M4");
  const auto childM5Final = childPose("M5");
  ASSERT_TRUE(childM4Final.has_value());
  ASSERT_TRUE(childM5Final.has_value());

  // M5 and M4 start at the same height
  // Only M5 should fall.
  EXPECT_LT(childM5Final->Z(), childM4Final->Z());
  EXPECT_LT(childM5Final->Z(), childM5Initial->Z());
  EXPECT_EQ(*childM4Initial, *childM4Final);
}

/////////////////////////////////////////////////
// Test for re-attaching a detached joint. This uses the vehicle_blue and B1
// box models. The B1 model is first detached from the vehicle. Although
// detached, the distance (x-direction) between B1 and vehicle is 1.5, which
// is the default offset. Then, linear velocity of 1.0 is published on the
// `/cmd_vel` topic. After 200 iterations, the B1 model will remain in the same
// position whereas the vehicle will move in the x-direction. Now the
// distance between B1 and the vehicle will be the default offset (1.5)
// in addition to the distance traveled by the vehicle. Next, B1 is re-attached
// to the vehicle. After 200 iterations, we can confirm that B1 has moved with
// the vehicle and the distance traveled by B1 is close to that of the vehicle.
// Therefore, it confirms that B1 is re-attached to the vehicle.
TEST_F(DetachableJointTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(ReAttach))
{
  using namespace std::chrono_literals;

  this->StartServer(common::joinPaths("/test", "worlds",
      "detachable_joint.sdf"));

  transport::Node node;
  // time required for the child and parent links to be attached
  gzdbg << "Initially attaching the links" << std::endl;
  const std::size_t nItersInitialize{100};
  this->server->Run(true, nItersInitialize, false);

  // detach the B1 model from the vehicle model
  auto pub = node.Advertise<msgs::Empty>("/B1/detach");
  pub.Publish(msgs::Empty());
  std::this_thread::sleep_for(250ms);
  const std::size_t nItersAfterDetach{100};
  this->server->Run(true, nItersAfterDetach, false);

  const auto b1AfterDetach = this->ModelPose("B1");
  const auto vehicleAfterDetach = this->ModelPose("vehicle_blue");
  ASSERT_TRUE(b1AfterDetach.has_value());
  ASSERT_TRUE(vehicleAfterDetach.has_value());

  // Default distance between B1 and the vehicle is 1.5.
  auto defaultDist = 1.5;
  // Although detached, distance (x-axis) between B1 and vehicle should be 1.5.
  EXPECT_NEAR(vehicleAfterDetach->Pos().X(),
      std::abs(b1AfterDetach->Pos().X()) - defaultDist, 0.0001);

  // Move the vehicle along the x-axis with linear speed of x = 1.0. Since B1
  // has been detached, it's just the vehicle moving forward.
  auto cmdVelPub = node.Advertise<msgs::Twist>("/model/vehicle_blue/cmd_vel");
  msgs::Twist msg;
  msgs::Set(msg.mutable_linear(), math::Vector3d(1.0, 0, 0));
  cmdVelPub.Publish(msg);
  std::this_thread::sleep_for(250ms);
  const std::size_t nItersAfterMoving{200};
  this->server->Run(true, 1, false);
  const auto b1MoveStart = this->ModelPose("B1");
  const auto vehicleMoveStart = this->ModelPose("vehicle_blue");
  ASSERT_TRUE(b1MoveStart.has_value());
  ASSERT_TRUE(vehicleMoveStart.has_value());

  this->server->Run(true, nItersAfterMoving - 1, false);
  const auto b1MoveEnd = this->ModelPose("B1");
  const auto vehicleMoveEnd = this->ModelPose("vehicle_blue");
  ASSERT_TRUE(b1MoveEnd.has_value());
  ASSERT_TRUE(vehicleMoveEnd.has_value());

  // Model B1 X pos is stationary. Therefore the diff will be close to 0.
  EXPECT_TRUE(std::abs(b1MoveStart->Pos().X() -
      b1MoveEnd->Pos().X()) < 0.001);

  // Model vehicle_blue X pos will be different since it moved.
  auto distTraveled = 0.1;
  EXPECT_TRUE(std::abs(vehicleMoveStart->Pos().X() -
      vehicleMoveEnd->Pos().X()) > distTraveled);

  // Distance between the B1 and vehicle model confirms that it is detached
  // and the vehicle traveled away from B1.
  auto totalDist = defaultDist + distTraveled;
  EXPECT_TRUE(std::abs(vehicleMoveEnd->Pos().X() -
      b1MoveEnd->Pos().X()) > totalDist);

  // Now re-attach the B1 model back to the vehicle. B1 will move with the
  // vehicle.
  auto attachPub = node.Advertise<msgs::Empty>("/B1/attach");
  attachPub.Publish(msgs::Empty());
  std::this_thread::sleep_for(250ms);
  const std::size_t nItersAfterMovingTogether{200};
  this->server->Run(true, 1, false);
  const auto b1AttachStart = this->ModelPose("B1");
  const auto vehicleAttachStart = this->ModelPose("vehicle_blue");
  ASSERT_TRUE(b1AttachStart.has_value());
  ASSERT_TRUE(vehicleAttachStart.has_value());

  this->server->Run(true, nItersAfterMovingTogether - 1, false);
  const auto b1AttachEnd = this->ModelPose("B1");
  const auto vehicleAttachEnd = this->ModelPose("vehicle_blue");
  ASSERT_TRUE(b1AttachEnd.has_value());
  ASSERT_TRUE(vehicleAttachEnd.has_value());

  // Model B1 should move along with the vehicle. Therefore the position should
  // change.
  EXPECT_TRUE(std::abs(b1AttachStart->Pos().X() -
      b1AttachEnd->Pos().X()) > distTraveled);

  // distance traveled along the x-axis by the B1 model
  auto distTraveledB1 = std::abs(b1AttachEnd->Pos().X() -
      b1AttachStart->Pos().X());

  // distance traveled along the x-axis by the vehicle model
  auto distTraveledVehicle = std::abs(vehicleAttachEnd->Pos().X() -
      vehicleAttachStart->Pos().X());
  gzdbg << "dist by B1: " << distTraveledB1 << " ,dist by vehicle: "
        << distTraveledVehicle << ", diff: "
        << std::abs(distTraveledB1 - distTraveledVehicle) << std::endl;

  // since the two models are attached, the distances traveled by both objects
  // should be close.
  EXPECT_TRUE(std::abs(distTraveledB1 - distTraveledVehicle) < 0.01);
}

/////////////////////////////////////////////////
// Test that initial_attach parameter works correctly when set to false
TEST_F(DetachableJointTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(InitialAttachFalse))
{
  using namespace std::chrono_literals;

  this->StartServer(common::joinPaths("/test", "worlds",
       "detachable_joint.sdf"));

  const std::size_t nIters{100};
  this->server->Run(true, 1, false);
  const auto m6Start = this->ModelPose("M6");
  const auto m7Start = this->ModelPose("M7");
  ASSERT_TRUE(m6Start.has_value());
  ASSERT_TRUE(m7Start.has_value());

  this->server->Run(true, nIters - 1, false);
  const auto m6End = this->ModelPose("M6");
  const auto m7End = this->ModelPose("M7");
  ASSERT_TRUE(m6End.has_value());
  ASSERT_TRUE(m7End.has_value());

  // Model6 is on the ground. It shouldn't move
  EXPECT_EQ(*m6Start, *m6End);

  // Model7 should be falling since initial_attach=false
  const double expDist =
      0.5 * 9.8 * std::pow(static_cast<double>(nIters - 1) / 1000, 2);
  EXPECT_GT(m7Start->Pos().Z() - m7End->Pos().Z(), expDist);

  transport::Node node;
  auto attachPub = node.Advertise<msgs::Empty>(
      "/model/M6/detachable_joint/attach");
  attachPub.Publish(msgs::Empty());
  std::this_thread::sleep_for(250ms);

  const std::size_t nItersAfterAttach{100};
  this->server->Run(true, 1, false);
  const auto m6AttachStart = this->ModelPose("M6");
  const auto m7AttachStart = this->ModelPose("M7");
  ASSERT_TRUE(m6AttachStart.has_value());
  ASSERT_TRUE(m7AttachStart.has_value());

  this->server->Run(true, nItersAfterAttach - 1, false);
  const auto m6AttachEnd = this->ModelPose("M6");
  const auto m7AttachEnd = this->ModelPose("M7");
  ASSERT_TRUE(m6AttachEnd.has_value());
  ASSERT_TRUE(m7AttachEnd.has_value());

  // Model6 is still on the ground. It shouldn't move
  EXPECT_EQ(*m6AttachStart, *m6AttachEnd);

  // Model7 should now be attached and not falling anymore
  EXPECT_NEAR(m7AttachStart->Pos().Z(), m7AttachEnd->Pos().Z(), 0.1);
}

/////////////////////////////////////////////////
TEST_F(DetachableJointTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(EnforceFixedConstraint))
{
  this->StartServer(common::joinPaths("/test", "worlds",
       "detachable_joint_enforce.sdf"));

  Entity modelM1 = kNullEntity;
  Entity modelM3 = kNullEntity;
  bool initialized = false;

  // Keep a PreUpdate relay because Physics reads
  // DetachableJointEnforceFixedConstraint during EachNew<DetachableJoint> in
  // the same step DetachableJoint::PreUpdate creates the joint entity.
  test::Relay testSystem;
  testSystem.OnPreUpdate([&](const UpdateInfo &,
                             EntityComponentManager &_ecm)
  {
    if (!initialized)
    {
      modelM1 = _ecm.EntityByComponents(
          components::Model(), components::Name("M1"));
      ASSERT_NE(kNullEntity, modelM1);
      modelM3 = _ecm.EntityByComponents(
          components::Model(), components::Name("M3"));
      ASSERT_NE(kNullEntity, modelM3);

      // Locate the detachable joints for M1/M2 and M3/M4.
      Entity jointM1M2 = kNullEntity;
      Entity jointM3M4 = kNullEntity;

      _ecm.Each<components::DetachableJoint>(
          [&](const Entity &_entity,
              const components::DetachableJoint *_joint) -> bool
          {
            auto parentComp = _ecm.Component<components::Name>(
                _joint->Data().parentLink);
            if (parentComp)
            {
              if (parentComp->Data() == "body")
                jointM1M2 = _entity;
              else if (parentComp->Data() == "body1")
                jointM3M4 = _entity;
            }
            return true;
          });

      ASSERT_NE(kNullEntity, jointM1M2);
      ASSERT_NE(kNullEntity, jointM3M4);

      // Enable enforced fixed constraint for the M1/M2 joint.
      _ecm.CreateComponent(
          jointM1M2,
          components::DetachableJointEnforceFixedConstraint(true));

      // Disable enforced fixed constraint for the M3/M4 joint.
      _ecm.CreateComponent(
          jointM3M4,
          components::DetachableJointEnforceFixedConstraint(false));

      initialized = true;
    }

    // Teleport the parent models M1 and M3.
    _ecm.SetComponentData<components::WorldPoseCmd>(
        modelM1, math::Pose3d(0, 60, 1, 0, 0, 0));
    _ecm.SetComponentData<components::WorldPoseCmd>(
        modelM3, math::Pose3d(10, 60, 1, 0, 0, 0));
  });

  this->server->AddSystem(testSystem.systemPtr);

  const std::size_t nIters{10};
  this->server->Run(true, nIters, false);

  auto ecm = this->server->EcmScope();
  ASSERT_TRUE(ecm.Valid());

  auto linkWorldPose = [&](const std::string &_modelName,
                           const std::string &_linkName)
      -> std::optional<math::Pose3d>
  {
    auto modelEntity = ecm->EntityByComponents(
        components::Model(), components::Name(_modelName));
    if (kNullEntity == modelEntity)
      return std::nullopt;

    auto linkEntity = Model(modelEntity).LinkByName(*ecm, _linkName);
    if (kNullEntity == linkEntity)
      return std::nullopt;

    return Link(linkEntity).WorldPose(*ecm);
  };

  const auto m1LinkPose = linkWorldPose("M1", "body");
  const auto m2LinkPose = linkWorldPose("M2", "body");
  const auto m3LinkPose = linkWorldPose("M3", "body1");
  const auto m4LinkPose = linkWorldPose("M4", "body2");
  ASSERT_TRUE(m1LinkPose.has_value());
  ASSERT_TRUE(m2LinkPose.has_value());
  ASSERT_TRUE(m3LinkPose.has_value());
  ASSERT_TRUE(m4LinkPose.has_value());

  // M1/M2 has enforce fixed constraint set to true:
  // the distance should remain at ~2.0m because the child is moved
  // to maintain the rigid child-to-parent pose offset.
  double M1M2Dist = (m2LinkPose->Pos() - m1LinkPose->Pos()).Length();
  EXPECT_NEAR(2.0, M1M2Dist, 1e-5);

  // M3/M4 has enforce fixed constraint set to false:
  // The parent-child pose offset is not strictly enforced. Their relative
  // distance is determined by the constraint solver.
  double M3M4Dist = (m4LinkPose->Pos() - m3LinkPose->Pos()).Length();

  // There should be non-zero difference between M1/M2 and M3/M4 pose offsets
  EXPECT_GT(std::fabs(M1M2Dist - M3M4Dist), 1e-6);
}
