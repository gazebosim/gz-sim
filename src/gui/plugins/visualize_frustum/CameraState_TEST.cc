/*
 * Copyright (C) 2025 Open Source Robotics Foundation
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
#include "CameraState.hh"

#include <cmath>
#include <limits>
#include <string>
#include <gtest/gtest.h>
#include <gz/msgs/serialized_map.pb.h>
#include <sdf/Camera.hh>
#include <sdf/Model.hh>
#include <sdf/Link.hh>
#include <sdf/Root.hh>
#include <sdf/Sensor.hh>
#include <sdf/World.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/DepthCamera.hh>
#include <gz/sim/components/RgbdCamera.hh>
#include <gz/sim/components/LogicalCamera.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/World.hh>

using namespace gz::sim;
using namespace gz::sim::frustum;
using gz::math::Pose3d;

namespace
{
constexpr char kCameraPath[] = "w::base::nested::link::rgb";
constexpr char kSecondPath[] = "w::base::nested::link::second";

std::string CameraXml(const std::string &_name, const std::string &_type,
    const std::string &_extra = "", const std::string &_pose = "0.5 0 0 0 0 0")
{
  return "<sensor name='" + _name + "' type='" + _type + "'>"
      "<pose>" + _pose + "</pose><topic>/shared</topic>"
      "<camera><horizontal_fov>1.0</horizontal_fov>"
      "<image><width>640</width><height>480</height></image>"
      "<clip><near>0.2</near><far>7</far></clip>" + _extra +
      "</camera></sensor>";
}

class CameraStateTest : public ::testing::Test
{
  protected: void Load(const std::string &_sensors)
  {
    auto errors = this->root.LoadSdfString(
        "<sdf version='1.10'><world name='w'>"
        "<model name='base'><static>true</static><pose>1 2 3 0 0 0</pose>"
        "<model name='nested'><pose>0 1 0 0 0 0</pose>"
        "<link name='link'>" + _sensors +
        "</link></model></model></world></sdf>");
    ASSERT_TRUE(errors.empty()) << (errors.empty() ? "" : errors[0].Message());
    ASSERT_NE(nullptr, this->root.WorldByIndex(0));
    SdfEntityCreator creator(this->server, this->events);
    ASSERT_NE(kNullEntity, creator.CreateEntities(this->root.WorldByIndex(0)));

    // GUI runner receives serialized server state, not the original DOM.
    this->gui.SetEntityCreateOffset(1000000);
    gz::msgs::SerializedStateMap initial;
    this->server.State(initial, {}, {}, true);
    this->gui.SetState(initial);
    this->state.Refresh(this->gui);
  }
  protected: std::optional<Sample> Select(const std::string &_leaf)
  {
    this->state.selected = "w::base::nested::link::" + _leaf;
    return this->state.Read(this->gui);
  }
  protected: Entity Id(const std::string &_name)
  {
    return this->gui.EntityByComponents(components::Name(_name));
  }
  protected: sdf::Root root;
  protected: EventManager events;
  protected: EntityComponentManager server, gui;
  protected: CameraState state;
};

TEST_F(CameraStateTest, AllPerspectiveTypesAndLogicalCamera)
{
  ASSERT_NO_FATAL_FAILURE(Load(
      CameraXml("rgb", "camera") + CameraXml("depth", "depth_camera") +
      CameraXml("rgbd", "rgbd_camera") +
      CameraXml("thermal", "thermal_camera") +
      CameraXml("seg", "segmentation_camera") +
      CameraXml("bbox", "boundingbox_camera") +
      "<sensor name='logical' type='logical_camera'><logical_camera>"
      "<horizontal_fov>0.8</horizontal_fov><aspect_ratio>2</aspect_ratio>"
      "<near>0</near><far>9</far></logical_camera></sensor>"));
  ASSERT_EQ(7u, state.cameras.size());
  for (const auto *name : {"rgb", "depth", "rgbd", "thermal", "seg", "bbox"})
  {
    SCOPED_TRACE(name);
    auto sample = Select(name);
    ASSERT_TRUE(sample);
    EXPECT_EQ(Pose3d(1.5, 3, 3, 0, 0, 0), sample->pose);
    EXPECT_NEAR(1, sample->shape.horizontalFov, 1e-12);
    EXPECT_NEAR(4.0/3, sample->shape.aspectRatio, 1e-12);
    EXPECT_DOUBLE_EQ(0.2, sample->shape.nearClip);
    EXPECT_DOUBLE_EQ(7, sample->shape.farClip);
  }
  const auto logical = Select("logical");
  ASSERT_TRUE(logical);
  EXPECT_EQ(Pose3d(1, 3, 3, 0, 0, 0), logical->pose);
  EXPECT_DOUBLE_EQ(0.8, logical->shape.horizontalFov);
  EXPECT_DOUBLE_EQ(2, logical->shape.aspectRatio);
  EXPECT_DOUBLE_EQ(0, logical->shape.nearClip);
  EXPECT_DOUBLE_EQ(9, logical->shape.farClip);
}

TEST_F(CameraStateTest, IndependentSelectionAndMovement)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera") +
      CameraXml("second", "camera", "", "2 0 0 0 0 0")));
  ASSERT_EQ(2u, state.cameras.size());
  ASSERT_NE(state.cameras.at(kCameraPath), state.cameras.at(kSecondPath));
  const auto initial = Select("rgb");
  ASSERT_TRUE(initial);
  EXPECT_EQ(Pose3d(1.5, 3, 3, 0, 0, 0), initial->pose);
  const auto other = Select("second");
  ASSERT_TRUE(other);
  EXPECT_EQ(Pose3d(3, 3, 3, 0, 0, 0), other->pose);
  gui.SetComponentData<components::Pose>(Id("base"),
      Pose3d(4, 5, 6, 0, 0, GZ_PI / 2));
  for (int i = 0; i < 100; ++i)
  {
    auto current = state.Read(gui);
    ASSERT_TRUE(current);
    EXPECT_EQ(Pose3d(3, 7, 6, 0, 0, GZ_PI / 2), current->pose);
  }
}

TEST_F(CameraStateTest, RemovalAndRecreationDoNotSilentlyRetarget)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera") +
      CameraXml("second", "camera")));
  ASSERT_TRUE(Select("rgb"));
  const auto oldId = Id("rgb");
  const auto parent = gui.Component<components::ParentEntity>(oldId)->Data();
  const auto camera = gui.Component<components::CameraFrustum>(oldId)->Data();
  const auto pose = gui.Component<components::Pose>(oldId)->Data();
  gui.RequestRemoveEntity(oldId);
  gui.ProcessRemoveEntityRequests();
  EXPECT_FALSE(state.Read(gui));
  // Recreate the same path before the next refresh.
  const auto newId = gui.CreateEntity();
  ASSERT_NE(oldId, newId);
  gui.CreateComponent(newId, components::Sensor());
  gui.CreateComponent(newId, components::Name("rgb"));
  gui.CreateComponent(newId, components::CameraFrustum(camera));
  gui.CreateComponent(newId, components::Pose(pose));
  gui.CreateComponent(newId, components::ParentEntity(parent));
  gui.SetParentEntity(newId, parent);
  state.Refresh(gui);
  EXPECT_TRUE(state.selected.empty());
  EXPECT_FALSE(state.Read(gui));
  EXPECT_TRUE(Select("rgb"));
  EXPECT_EQ(newId, state.cameras.at(kCameraPath));
}

TEST_F(CameraStateTest, PendingServerRemovalHidesBeforeGuiProcessing)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera") +
      CameraXml("second", "camera")));
  ASSERT_TRUE(Select("rgb"));
  const auto id = Id("rgb");
  // Match SceneBroadcaster / GuiRunner: send the removal as a state map,
  // update GUI plugins, and only then process the remove requests.
  server.ClearNewlyCreatedEntities();
  server.SetAllComponentsUnchanged();
  server.RequestRemoveEntity(id);
  gz::msgs::SerializedStateMap changed;
  server.ChangedState(changed);
  gui.SetState(changed);
  ASSERT_TRUE(gui.HasEntity(id));
  ASSERT_TRUE(gui.HasEntitiesMarkedForRemoval());
  EXPECT_FALSE(state.Read(gui));
  state.Refresh(gui);
  EXPECT_EQ(0u, state.cameras.count(kCameraPath));
  EXPECT_EQ(1u, state.cameras.count(kSecondPath));
  EXPECT_TRUE(state.selected.empty());
  gui.ProcessRemoveEntityRequests();
  EXPECT_FALSE(gui.HasEntity(id));
}

TEST_F(CameraStateTest, PendingAncestorRemovalHidesBeforeGuiProcessing)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera")));
  ASSERT_TRUE(Select("rgb"));
  // Non-recursive removal can leave the child present during GUI Update.
  gui.RequestRemoveEntity(Id("base"), false);
  ASSERT_TRUE(gui.HasEntity(Id("rgb")));
  EXPECT_FALSE(state.Read(gui));
  state.Refresh(gui);
  EXPECT_TRUE(state.cameras.empty());
}

TEST_F(CameraStateTest, StateMapDeltaUpdatesPoseAndGeometry)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera")));
  ASSERT_TRUE(Select("rgb"));
  server.ClearNewlyCreatedEntities();
  server.SetAllComponentsUnchanged();
  const auto cam = Id("rgb");
  const auto base = Id("base");
  const std::vector<double> updated{0.65, 1.25, 0.4, 6};
  server.SetComponentData<components::CameraFrustum>(cam, updated);
  server.SetComponentData<components::Pose>(base, Pose3d(5, 6, 7, 0, 0, 0));
  // Mark the changed data as a producer would; assigning component data
  // alone is not sufficient to publish a one-time state update on Harmonic.
  server.SetChanged(cam, components::CameraFrustum::typeId,
      ComponentState::OneTimeChange);
  server.SetChanged(base, components::Pose::typeId,
      ComponentState::OneTimeChange);
  gz::msgs::SerializedStateMap changed;
  server.ChangedState(changed);
  ASSERT_GT(changed.entities_size(), 0);
  gui.SetState(changed);
  const auto sample = state.Read(gui);
  ASSERT_TRUE(sample);
  EXPECT_EQ(updated, sample->shape.Data());
  EXPECT_EQ(Pose3d(5.5, 7, 7, 0, 0, 0), sample->pose);
}

TEST_F(CameraStateTest, IncompleteHierarchyAndInvalidPose)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera")));
  ASSERT_TRUE(Select("rgb"));
  const auto link = Id("link");
  ASSERT_TRUE(gui.RemoveComponent<components::Pose>(link));
  EXPECT_FALSE(state.Read(gui));
  gui.CreateComponent(link, components::Pose());
  EXPECT_TRUE(state.Read(gui));
  auto badPose = Pose3d::Zero;
  badPose.Pos().X(std::numeric_limits<double>::quiet_NaN());
  gui.SetComponentData<components::Pose>(link, badPose);
  EXPECT_FALSE(state.Read(gui));
  state.Refresh(gui);
  EXPECT_TRUE(state.cameras.empty());
}

TEST_F(CameraStateTest, InvalidGeometryAndAmbiguousPath)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera") +
      CameraXml("second", "camera")));
  ASSERT_TRUE(Select("rgb"));
  const auto id = Id("rgb");
  const auto valid = gui.Component<components::CameraFrustum>(id)->Data();
  auto invalid = valid;
  invalid[3] = invalid[2];
  gui.SetComponentData<components::CameraFrustum>(id, invalid);
  EXPECT_FALSE(state.Read(gui));
  state.Refresh(gui);
  EXPECT_EQ(1u, state.cameras.size());
  gui.SetComponentData<components::CameraFrustum>(id, valid);
  gui.SetComponentData<components::Name>(Id("second"), std::string("rgb"));
  state.Refresh(gui);
  EXPECT_TRUE(state.cameras.empty());
}

TEST_F(CameraStateTest, RejectMalformedSerializedPayload)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera")));
  ASSERT_TRUE(Select("rgb"));
  const auto id = Id("rgb");
  for (const auto &data : {std::vector<double>{},
      std::vector<double>{1, 4.0/3, 0.1},
      std::vector<double>{1, 4.0/3, 0.1,
          std::numeric_limits<double>::infinity()},
      std::vector<double>{1, 0, 0.1, 10},
      std::vector<double>{GZ_PI, 1, 0.1, 10}})
  {
    gui.SetComponentData<components::CameraFrustum>(id, data);
    EXPECT_FALSE(state.Read(gui));
  }
}

TEST_F(CameraStateTest, UpdatedSerializedGeometry)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera")));
  ASSERT_TRUE(Select("rgb"));
  const auto id = this->server.EntityByComponents(components::Name("rgb"));
  ASSERT_NE(kNullEntity, id);
  const std::vector<double> updated{0.7, 1.5, 0.3, 5};
  this->server.SetComponentData<components::CameraFrustum>(id, updated);
  this->gui.SetState(this->server.State());
  const auto sample = this->state.Read(this->gui);
  ASSERT_TRUE(sample);
  EXPECT_EQ(updated, sample->shape.Data());
}

TEST_F(CameraStateTest, DefaultAndCustomFrameIdProduceSameGeometry)
{
  auto custom = CameraXml("second", "camera");
  const auto pos = custom.find("<camera>");
  ASSERT_NE(std::string::npos, pos);
  custom.insert(pos, "<gz_frame_id>external_optical_frame</gz_frame_id>");
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera") + custom));
  const auto original = Select("rgb");
  const auto changed = Select("second");
  ASSERT_TRUE(original);
  ASSERT_TRUE(changed);
  EXPECT_EQ(original->shape.Data(), changed->shape.Data());
  EXPECT_EQ(original->pose, changed->pose);
}

TEST_F(CameraStateTest, LateArrivalAndRename)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera")));
  CameraState waiting;
  EntityComponentManager empty;
  waiting.Refresh(empty);
  EXPECT_TRUE(waiting.selected.empty());
  waiting.Refresh(gui);
  EXPECT_EQ(kCameraPath, waiting.selected);
  gui.SetComponentData<components::Name>(Id("rgb"), std::string("renamed"));
  EXPECT_FALSE(waiting.Read(gui));
  waiting.Refresh(gui);
  EXPECT_TRUE(waiting.selected.empty());
  EXPECT_EQ(1u, waiting.cameras.size());
  waiting.selected = "w::base::nested::link::renamed";
  EXPECT_TRUE(waiting.Read(gui));
}

TEST_F(CameraStateTest, ExplicitCenteredIntrinsics)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera",
      "<lens><intrinsics><fx>400</fx><fy>500</fy><cx>320</cx>"
      "<cy>240</cy><s>0</s></intrinsics></lens>")));
  const auto sample = Select("rgb");
  ASSERT_TRUE(sample);
  EXPECT_NEAR(2 * std::atan(640.0/800), sample->shape.horizontalFov, 1e-12);
  EXPECT_NEAR((640.0/400)/(480.0/500), sample->shape.aspectRatio, 1e-12);
}

TEST_F(CameraStateTest, ExplicitCenteredProjection)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("rgb", "camera",
      "<lens><projection><p_fx>350</p_fx><p_fy>450</p_fy>"
      "<p_cx>320</p_cx><p_cy>240</p_cy>"
      "<tx>0</tx><ty>0</ty></projection></lens>")));
  const auto sample = Select("rgb");
  ASSERT_TRUE(sample);
  EXPECT_NEAR(2 * std::atan(640.0/700), sample->shape.horizontalFov, 1e-12);
  EXPECT_NEAR((640.0/350)/(480.0/450), sample->shape.aspectRatio, 1e-12);
}

TEST_F(CameraStateTest, NonPerspectiveWideAngleNotMisrepresented)
{
  ASSERT_NO_FATAL_FAILURE(Load(CameraXml("fish", "wide_angle_camera",
      "<lens><type>equidistant</type></lens>") +
      CameraXml("perspective", "wide_angle_camera",
      "<lens><type>gnomonical</type></lens>")));
  EXPECT_EQ(1u, state.cameras.size());
  EXPECT_FALSE(Select("fish"));
  EXPECT_TRUE(Select("perspective"));
}
}
