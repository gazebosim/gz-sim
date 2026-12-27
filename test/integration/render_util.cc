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

#include <memory>
#include <string>
#include <vector>

#include <sdf/Root.hh>

#include <gz/math/Pose3.hh>
#include <gz/rendering/Node.hh>
#include <gz/rendering/Visual.hh>

#include "gz/sim/Entity.hh"
#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/SdfEntityCreator.hh"
#include "gz/sim/Types.hh"
#include "gz/sim/components/Light.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/Visual.hh"
#include "gz/sim/rendering/RenderUtil.hh"
#include "gz/sim/rendering/SceneManager.hh"

#include "../helpers/EnvTestFixture.hh"

using namespace gz;
using namespace gz::sim;

/// \brief A scene that follows a world with a model and a light
class RenderUtilTest : public InternalFixture<::testing::Test>
{
  /// \brief Create the world and its scene
  /// \param[in] _sensors Whether it is the scene of the sensors
  protected: void Load(bool _sensors)
  {
    sdf::Root root;
    const auto errors = root.LoadSdfString(R"(
      <sdf version="1.11">
        <world name="render_util">
          <model name="box">
            <pose>1 2 3 0 0 0</pose>
            <link name="link">
              <pose>0 0 1 0 0 0</pose>
              <visual name="visual">
                <pose>0 1 0 0 0 0</pose>
                <geometry><box><size>1 1 1</size></box></geometry>
              </visual>
            </link>
          </model>
          <light type="point" name="light">
            <pose>0 0 5 0 0 0</pose>
          </light>
        </world>
      </sdf>)");
    ASSERT_TRUE(errors.empty());
    SdfEntityCreator(this->ecm, this->events).CreateEntities(
        root.WorldByIndex(0));
    this->entities = {
        this->ecm.EntityByComponents(
            components::Model(), components::Name("box")),
        this->ecm.EntityByComponents(
            components::Link(), components::Name("link")),
        this->ecm.EntityByComponents(
            components::Visual(), components::Name("visual")),
        this->ecm.EntityByComponents(components::Name("light"))};

    this->renderUtil.SetEnableSensors(_sensors);
    this->renderUtil.SetSceneName(_sensors ? "sensors" : "gui");
    this->renderUtil.Init();
    ASSERT_NE(nullptr, this->renderUtil.Scene());
    this->Frame();
    for (const Entity entity : this->entities)
    {
      ASSERT_NE(nullptr, this->Node(entity));
      EXPECT_EQ(this->Pose(entity), this->Node(entity)->LocalPose());
    }
  }

  // Documentation inherited
  protected: void TearDown() override
  {
    this->renderUtil.Destroy();
    InternalFixture<::testing::Test>::TearDown();
  }

  /// \brief Update the scene from the world, as a step and a frame do
  protected: void Frame()
  {
    this->renderUtil.UpdateFromECM(this->info, this->ecm);
    this->ecm.ClearNewlyCreatedEntities();
    this->ecm.ProcessRemoveEntityRequests();
    this->ecm.ClearRemovedComponents();
    this->ecm.SetAllComponentsUnchanged();
    this->renderUtil.Update();
    ++this->info.iterations;
  }

  /// \brief The node of an entity
  /// \param[in] _entity The entity
  /// \return The node, null if it has none
  protected: rendering::NodePtr Node(Entity _entity)
  {
    return this->renderUtil.SceneManager().NodeById(_entity);
  }

  /// \brief The pose of an entity in the world
  /// \param[in] _entity The entity
  /// \return The pose
  protected: math::Pose3d Pose(Entity _entity) const
  {
    return this->ecm.Component<components::Pose>(_entity)->Data();
  }

  /// \brief The world
  protected: EntityComponentManager ecm;

  /// \brief The events the entity creator needs
  protected: EventManager events;

  /// \brief The step of the world
  protected: UpdateInfo info;

  /// \brief The model, its link and visual, and the light
  protected: std::vector<Entity> entities;

  /// \brief The scene
  protected: RenderUtil renderUtil;
};

/////////////////////////////////////////////////
// The poses that change are applied to the scene of the sensors, however
// small the change is, and the others are not.
TEST_F(RenderUtilTest, SensorsSceneAppliesThePosesThatChange)
{
  this->Load(true);
  const math::Pose3d away(100, 0, 0, 0, 0, 0);
  for (const Entity entity : this->entities)
  {
    SCOPED_TRACE(entity);
    math::Pose3d pose = this->Pose(entity);
    // The tolerance of math::Pose3d's comparison is 1e-3
    for (const double change : {1.0, 1e-4})
    {
      pose.Pos().X() += change;
      this->ecm.SetComponentData<components::Pose>(entity, pose);
      this->Frame();
      EXPECT_FLOAT_EQ(pose.Pos().X(),
          this->Node(entity)->LocalPose().Pos().X());

      pose.Rot() = math::Quaterniond(0, 0, change) * pose.Rot();
      this->ecm.SetComponentData<components::Pose>(entity, pose);
      this->Frame();
      EXPECT_FLOAT_EQ(pose.Rot().Z(),
          this->Node(entity)->LocalPose().Rot().Z());
    }

    this->Node(entity)->SetLocalPose(away);
    this->Frame();
    EXPECT_EQ(away, this->Node(entity)->LocalPose());

    pose.Pos().Y() += 1.0;
    this->ecm.SetComponentData<components::Pose>(entity, pose);
    this->Frame();
    EXPECT_EQ(pose, this->Node(entity)->LocalPose());
  }
}

/////////////////////////////////////////////////
// Several steps can go by between two frames. A pose that changes and goes
// back between them ends where it was.
TEST_F(RenderUtilTest, SensorsSceneAppliesTheLastOfSeveralSteps)
{
  this->Load(true);
  const Entity model = this->entities[0];
  const math::Pose3d start = this->Pose(model);
  const math::Pose3d other(7, 8, 9, 0, 0, 1);

  this->ecm.SetComponentData<components::Pose>(model, other);
  this->renderUtil.UpdateFromECM(this->info, this->ecm);
  this->ecm.SetComponentData<components::Pose>(model, start);
  this->Frame();
  EXPECT_EQ(start, this->Node(model)->LocalPose());

  this->ecm.SetComponentData<components::Pose>(model, other);
  this->renderUtil.UpdateFromECM(this->info, this->ecm);
  this->Frame();
  EXPECT_EQ(other, this->Node(model)->LocalPose());
}

/////////////////////////////////////////////////
// A pose that could not be applied is not forgotten.
TEST_F(RenderUtilTest, SensorsSceneAppliesThePosesOfPausedVisualsLater)
{
  this->Load(true);
  const Entity visual = this->entities[2];
  auto node = std::dynamic_pointer_cast<rendering::Visual>(this->Node(visual));
  ASSERT_NE(nullptr, node);
  const math::Pose3d before = node->LocalPose();
  const math::Pose3d after(7, 8, 9, 0, 0, 1);

  node->SetUserData("pause-update", static_cast<int>(1));
  this->ecm.SetComponentData<components::Pose>(visual, after);
  this->Frame();
  this->Frame();
  EXPECT_EQ(before, node->LocalPose());

  node->SetUserData("pause-update", static_cast<int>(0));
  this->Frame();
  EXPECT_EQ(after, node->LocalPose());
}

/////////////////////////////////////////////////
// The user can move the visuals of the GUI. They go back to the pose of the
// world, also if it did not change.
TEST_F(RenderUtilTest, GuiSceneAppliesEveryPose)
{
  this->Load(false);
  for (const Entity entity : this->entities)
  {
    SCOPED_TRACE(entity);
    this->Node(entity)->SetLocalPose({100, 0, 0, 0, 0, 0});
    this->Frame();
    EXPECT_EQ(this->Pose(entity), this->Node(entity)->LocalPose());
  }
}
