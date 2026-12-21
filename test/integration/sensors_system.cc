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
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include <gz/rendering/Camera.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/SdfEntityCreator.hh"
#include "gz/sim/Server.hh"
#include "gz/sim/SystemLoader.hh"
#include "gz/sim/Types.hh"
#include "test_config.hh"

#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Sensor.hh"
#include "gz/sim/components/World.hh"

#include "gz/sim/rendering/Events.hh"

#include "plugins/MockSystem.hh"
#include "../helpers/EnvTestFixture.hh"

using namespace gz;
using namespace std::chrono_literals;
namespace components = gz::sim::components;

// Protects g_sensorEntityIds and g_scene. OnPostRender is called from the
// render thread, which can still be running after server.Run returns.
std::mutex g_mutex;
std::unordered_set<sim::Entity> g_sensorEntityIds;
rendering::ScenePtr g_scene;

/////////////////////////////////////////////////
void OnPostRender()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  if (!g_scene)
  {
    g_scene = rendering::sceneFromFirstRenderEngine();
  }
  ASSERT_TRUE(g_scene);

  EXPECT_LT(0u, g_scene->SensorCount());
  for (unsigned int i = 0; i < g_scene->SensorCount(); ++i)
  {
    auto sensor = g_scene->SensorByIndex(i);
    ASSERT_TRUE(sensor);
    EXPECT_TRUE(sensor->HasUserData("gazebo-entity"));
    auto variant = sensor->UserData("gazebo-entity");

    const uint64_t *value = std::get_if<uint64_t>(&variant);
    ASSERT_TRUE(value);
    g_sensorEntityIds.insert(*value);
  }
}

/////////////////////////////////////////////////
void testSensorEntityIds(const sim::EntityComponentManager &_ecm,
    const std::unordered_set<sim::Entity> &_ids)
{
  EXPECT_FALSE(_ids.empty());
  for (const auto & id : _ids)
  {
    auto sensorComp = _ecm.Component<sim::components::Sensor>(id);
    EXPECT_TRUE(sensorComp);
  }
}

/////////////////////////////////////////////////
void testSensorTopicComponents(const sim::EntityComponentManager &_ecm,
    const std::unordered_set<sim::Entity> &_ids,
    const std::vector<std::string> &_topics)
{
  EXPECT_FALSE(_ids.empty());
  for (const auto & id : _ids)
  {
    auto sensorTopicComp = _ecm.Component<sim::components::SensorTopic>(id);
    EXPECT_TRUE(sensorTopicComp);
    std::string topicStr = sensorTopicComp->Data();
    if (!topicStr.empty() && topicStr.front() != '/')
    {
      topicStr = "/" + topicStr;
    }
    EXPECT_FALSE(topicStr.empty());

    // verify that the topic string stored in sensor topic component
    // exits in the list of topics
    // For rendering sensors, they may advertise more than one topics but
    // the sensor topic component will only contain one of them, e.g.
    //   * <topic_prefix>/image - stored in sensor topic component
    //   * <topic_prefix>/camera_info
    bool foundTopic = false;
    for (auto it = _topics.begin(); it != _topics.end(); ++it)
    {
      std::string topic = *it;
      if (topic.find(topicStr) == 0u)
      {
        foundTopic = true;
        break;
      }
    }
    EXPECT_TRUE(foundTopic);
  }
}

//////////////////////////////////////////////////
class SensorsFixture : public InternalFixture<InternalFixture<::testing::Test>>
{
  protected: void SetUp() override
  {
    InternalFixture::SetUp();

    sdf::Plugin sdfPlugin;
    sdfPlugin.SetFilename("libMockSystem.so");
    sdfPlugin.SetName("gz::sim::MockSystem");
    auto plugin = sm.LoadPlugin(sdfPlugin);
    EXPECT_TRUE(plugin.has_value());
    this->systemPtr = plugin.value();
    this->mockSystem = static_cast<sim::MockSystem *>(
        systemPtr->QueryInterface<sim::System>());
  }

  public: gz::sim::SystemPluginPtr systemPtr;
  public: sim::MockSystem *mockSystem;

  private: sim::SystemLoader sm;
};

//////////////////////////////////////////////////
void testTopics(
  const std::vector<std::string> &_publishedTopics,
  const std::vector<std::string> &_subscribedTopics)
{
  // TODO(anyone) This should be a new test, but running multiple tests with
  // sensors is not currently working
  std::vector<transport::MessagePublisher> publishers;
  std::vector<transport::MessagePublisher> subscribers;
  transport::Node node;

  // Sensors are created in a separate thread, so we sleep here to give them
  // time
  int sleep{0};
  int maxSleep{30};
  for (; sleep < maxSleep &&
      !node.TopicInfo(_publishedTopics.front(), publishers, subscribers);
      ++sleep)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_LT(sleep, maxSleep);

  std::vector<transport::TopicInfo> topicInfo;
  node.AllTopicInfo(topicInfo);

  auto checkTopics = [&topicInfo](
      const std::vector<std::string> &_topics, bool _checkPublishers)
  {
    for (const auto &topic : _topics)
    {
      auto info = std::find_if(topicInfo.begin(), topicInfo.end(),
          [&topic](const transport::TopicInfo &_info)
          {
            return _info.topicName == topic;
          });

      if (info == topicInfo.end())
      {
        ADD_FAILURE() << "Could not find topic info for " << topic;
        continue;
      }

      EXPECT_EQ(1u, _checkPublishers ?
        info->publishers.size() : info->subscribers.size());
    }
  };
  checkTopics(_publishedTopics, true);
  checkTopics(_subscribedTopics, false);
}

/////////////////////////////////////////////////
/// This test checks that the sensors system handles cases where entities
/// are removed and then added back
TEST_F(SensorsFixture, HandleRemovedEntities)
{
  gz::sim::ServerConfig serverConfig;

  const std::string sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/sensor_topics.sdf";

  serverConfig.SetSdfFile(sdfFile);

  sdf::Root root;
  root.Load(sdfFile);
  const sdf::World *sdfWorld = root.WorldByIndex(0);
  const sdf::Model *sdfModel = sdfWorld->ModelByIndex(0);

  sim::Server server(serverConfig);

  common::ConnectionPtr postRenderConn;

  this->mockSystem->configureCallback =
    [&](const sim::Entity &,
           const std::shared_ptr<const sdf::Element> &,
           sim::EntityComponentManager &,
           sim::EventManager &_eventMgr)
    {
      postRenderConn = _eventMgr.Connect<sim::events::PostRender>(
          std::bind(&::OnPostRender));
    };

  server.AddSystem(this->systemPtr);
  server.Run(true, 50, false);

  std::string prefix{"/world/camera_sensor/model/default_topics/"};
  std::vector<std::string> publishedTopics{
      prefix + "link/camera_link/sensor/camera/image",
      prefix + "link/camera_link/sensor/camera/camera_info",
      prefix + "link/gpu_lidar_link/sensor/gpu_lidar/scan",
      prefix + "link/gpu_lidar_link/sensor/gpu_lidar/scan/points",
      prefix + "link/depth_camera_link/sensor/depth_camera/depth_image",
      prefix + "link/depth_camera_link/sensor/depth_camera/camera_info",
      prefix + "link/depth_camera_link/sensor/depth_camera/depth_image/points",
      prefix + "link/rgbd_camera_link/sensor/rgbd_camera/image",
      prefix + "link/rgbd_camera_link/sensor/rgbd_camera/depth_image",
      prefix + "link/rgbd_camera_link/sensor/rgbd_camera/camera_info",
      prefix + "link/rgbd_camera_link/sensor/rgbd_camera/points",
      prefix + "link/thermal_camera_link/sensor/thermal_camera/image",
      prefix + "link/thermal_camera_link/sensor/thermal_camera/camera_info",
      prefix + "link/segmentation_camera_link/sensor/segmentation_camera/"
             + "segmentation/colored_map",
      prefix + "link/segmentation_camera_link/sensor/segmentation_camera/"
             + "segmentation/labels_map",
      prefix + "link/segmentation_camera_link/sensor/segmentation_camera/"
             + "segmentation/camera_info",
      prefix + "link/wide_angle_camera_link/sensor/wide_angle_camera/image",
      prefix + "link/wide_angle_camera_link/sensor/wide_angle_camera/"
             + "camera_info",
      "/camera",
      "/test_camera_info"
  };

  std::vector<std::string> subscribedTopics{
      prefix + "link/camera_link/sensor/camera/image/trigger",
      prefix + "link/depth_camera_link/sensor/depth_camera/depth_image/"
             + "trigger",
      prefix + "link/rgbd_camera_link/sensor/rgbd_camera/trigger",
      prefix + "link/thermal_camera_link/sensor/thermal_camera/image/trigger",
      prefix + "link/segmentation_camera_link/sensor/segmentation_camera/"
             + "segmentation/trigger",
      prefix + "link/wide_angle_camera_link/sensor/wide_angle_camera/image/"
             + "trigger",
      "/test_trigger"
  };

  testTopics(publishedTopics, subscribedTopics);
  {
    auto ecm = server.EcmScope();
    ASSERT_TRUE(ecm.Valid());
    std::lock_guard<std::mutex> lock(g_mutex);
    testSensorEntityIds(*ecm, g_sensorEntityIds);
    testSensorTopicComponents(*ecm, g_sensorEntityIds, publishedTopics);

    g_sensorEntityIds.clear();
    g_scene.reset();
  }

  // We won't use the event manager but it's required to create an
  // SdfEntityCreator
  sim::EventManager dummyEventMgr;

  unsigned int runs = 100;
  unsigned int runIterations = 2;
  for (unsigned int i = 0; i < runs; ++i)
  {
    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      auto modelEntity = ecm->EntityByComponents(
          components::Model(), components::Name(sdfModel->Name()));
      EXPECT_NE(sim::kNullEntity, modelEntity);

      // Remove the first model in the world
      ecm->RequestRemoveEntity(modelEntity, true);
    }

    server.Run(true, runIterations, false);

    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      auto modelEntity = ecm->EntityByComponents(components::Model(),
          components::Name(sdfModel->Name()));

      // Since the model is removed, we should get a null entity
      EXPECT_EQ(sim::kNullEntity, modelEntity);

      // Create the model again
      sim::SdfEntityCreator creator(*ecm, dummyEventMgr);
      auto newModelEntity = creator.CreateEntities(sdfModel);
      creator.SetParent(newModelEntity,
                        ecm->EntityByComponents(components::World()));
    }

    // This would throw if entities that have not been properly removed from the
    // scene manager in the Sensor system
    EXPECT_NO_THROW(server.Run(true, runIterations, false));

    {
      auto ecm = server.EcmScope();
      ASSERT_TRUE(ecm.Valid());
      auto modelEntity = ecm->EntityByComponents(components::Model(),
          components::Name(sdfModel->Name()));
      EXPECT_NE(sim::kNullEntity, modelEntity);
    }
  }
}

/////////////////////////////////////////////////
TEST_F(SensorsFixture, SensorNamespace)
{
  gz::sim::ServerConfig serverConfig;

  const std::string sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/sensor_ns.sdf";

  serverConfig.SetSdfFile(sdfFile);

  sim::Server server(serverConfig);

  // Run the server so rendering sensors are created and start advertising.
  server.Run(true, 50, false);

  std::vector<std::string> publishedTopics{
      "/relative_topics_ns/camera_relative",
      "/relative_topics_ns/camera_info_relative",
      "/camera_absolute",
      "/camera_info_absolute",
      "/default_topics_ns/image",
      "/default_topics_ns/camera_info",
      "/rgbd_default_topics_ns/image",
      "/rgbd_default_topics_ns/depth_image",
      "/rgbd_default_topics_ns/camera_info",
      "/rgbd_default_topics_ns/points",
      "/rgbd_default_topics_absolute_ns/image",
      "/rgbd_default_topics_absolute_ns/depth_image",
      "/rgbd_default_topics_absolute_ns/camera_info",
      "/rgbd_default_topics_absolute_ns/points",
      "/image",
      "/depth_image",
      "/camera_info",
      "/points",
  };

  std::vector<std::string> subscribedTopics{
      "/relative_topics_ns/trigger_relative",
      "/trigger_absolute",
      "/default_topics_ns/image/trigger",
      "/rgbd_default_topics_ns/trigger",
      "/rgbd_default_topics_absolute_ns/trigger",
      "/trigger",
  };
  testTopics(publishedTopics, subscribedTopics);
}
