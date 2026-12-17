/*
 * Copyright (C) 2021 Open Source Robotics Foundation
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
#include <cstddef>
#include <string>
#include <thread>

#include <gz/common/Util.hh>
#include <gz/math/Color.hh>
#include <gz/math/Helpers.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/particle_emitter.pb.h>
#include <gz/msgs/particle_emitter_v.pb.h>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/Entity.hh"
#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Server.hh"
#include "gz/sim/SystemLoader.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/ParticleEmitter.hh"
#include "gz/sim/components/Pose.hh"
#include "test_config.hh"

#include "helpers/EnvTestFixture.hh"

using namespace gz;
using namespace sim;

class ParticleEmitterTest : public InternalFixture<::testing::Test>
{
  public: void LoadWorld(const std::string &_path, bool _useLevels = false)
  {
    this->serverConfig.SetSdfFile(
        common::joinPaths(PROJECT_SOURCE_PATH, _path));
    this->serverConfig.SetUseLevels(_useLevels);

    this->server = std::make_unique<Server>(this->serverConfig);
    EXPECT_FALSE(this->server->Running());
    EXPECT_FALSE(*this->server->Running(0));
    using namespace std::chrono_literals;
    this->server->SetUpdatePeriod(1ns);
  }

  public: bool RequestEmitters(
      transport::Node &_node,
      const std::string &_serviceName,
      msgs::ParticleEmitter_V &_res) const
  {
    bool result{false};
    constexpr unsigned int kTimeoutMs{5000};
    return _node.Request(_serviceName, kTimeoutMs, _res, result) && result;
  }

  public: bool WaitConnections(
      const transport::Node::Publisher &_pub,
      bool _expected) const
  {
    for (int i = 0; i < 30; ++i)
    {
      if (_pub.HasConnections() == _expected)
        return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return _pub.HasConnections() == _expected;
  }

  public: ServerConfig serverConfig;
  public: std::unique_ptr<Server> server;
};

/////////////////////////////////////////////////
// Load an SDF with a particle emitter and verify its properties.
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(ParticleEmitterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(SDFLoad))
{
  this->LoadWorld("test/worlds/particle_emitter.sdf");
  this->server->Run(true, 1, false);

  auto ecm = this->server->EcmScope();
  ASSERT_TRUE(ecm.Valid());

  // The world has exactly two emitters, one with custom and one with default
  // properties
  std::size_t emitterCount{0};
  ecm->Each<components::ParticleEmitter>(
      [&emitterCount](const Entity &, const components::ParticleEmitter *)
      {
        ++emitterCount;
        return true;
      });
  EXPECT_EQ(2u, emitterCount);

  auto emitterByName = [&ecm](const std::string &_name)
  {
    return ecm->EntityByComponents(components::Name(_name));
  };

  // Emitter with custom properties
  {
    const Entity entity = emitterByName("smoke_emitter");
    ASSERT_NE(kNullEntity, entity);
    const auto *emitter = ecm->Component<components::ParticleEmitter>(entity);
    ASSERT_NE(nullptr, emitter);
    const auto *pose = ecm->Component<components::Pose>(entity);
    ASSERT_NE(nullptr, pose);

    EXPECT_EQ("smoke_emitter", emitter->Data().name());
    EXPECT_EQ(msgs::ParticleEmitter_EmitterType_BOX,
        emitter->Data().type());
    EXPECT_EQ(math::Pose3d(0, 1, 0, 0, 0, 0), pose->Data());
    EXPECT_EQ(pose->Data(),
        msgs::Convert(emitter->Data().pose()));
    EXPECT_EQ(math::Vector3d(2, 2, 2),
        msgs::Convert(emitter->Data().size()));
    EXPECT_DOUBLE_EQ(5.0, emitter->Data().rate().data());
    EXPECT_DOUBLE_EQ(1.0, emitter->Data().duration().data());
    EXPECT_TRUE(emitter->Data().emitting().data());
    EXPECT_EQ(math::Vector3d(3, 3, 3),
        msgs::Convert(emitter->Data().particle_size()));
    EXPECT_DOUBLE_EQ(2.0, emitter->Data().lifetime().data());
    // TODO(anyone) add material check here
    EXPECT_DOUBLE_EQ(10.0,
        emitter->Data().min_velocity().data());
    EXPECT_DOUBLE_EQ(20.0,
        emitter->Data().max_velocity().data());
    EXPECT_EQ(math::Color::Blue,
        msgs::Convert(emitter->Data().color_start()));
    EXPECT_EQ(math::Color::Green,
        msgs::Convert(emitter->Data().color_end()));
    EXPECT_DOUBLE_EQ(10.0, emitter->Data().scale_rate().data());

    // color range image is empty because the emitter system
    // will not be able to find a file that does not exist
    EXPECT_EQ("/path/to/dummy_image.png",
        emitter->Data().color_range_image().data());

    EXPECT_TRUE(emitter->Data().has_particle_scatter_ratio());
    EXPECT_FLOAT_EQ(0.01f,
        emitter->Data().particle_scatter_ratio().data());
  }

  // Emitter with default properties
  {
    const Entity entity = emitterByName("smoke_generator");
    ASSERT_NE(kNullEntity, entity);
    const auto *emitter = ecm->Component<components::ParticleEmitter>(entity);
    ASSERT_NE(nullptr, emitter);
    const auto *pose = ecm->Component<components::Pose>(entity);
    ASSERT_NE(nullptr, pose);

    EXPECT_EQ("smoke_generator", emitter->Data().name());
    EXPECT_EQ(msgs::ParticleEmitter_EmitterType_POINT,
        emitter->Data().type());
    EXPECT_EQ(math::Pose3d(0, 0, 0, 0, 0, 0), pose->Data());
    EXPECT_EQ(pose->Data(),
        msgs::Convert(emitter->Data().pose()));
    EXPECT_EQ(math::Vector3d(1, 1, 1),
        msgs::Convert(emitter->Data().size()));
    EXPECT_DOUBLE_EQ(10.0, emitter->Data().rate().data());
    EXPECT_DOUBLE_EQ(0.0, emitter->Data().duration().data());
    EXPECT_TRUE(emitter->Data().emitting().data());
    EXPECT_EQ(math::Vector3d(1, 1, 1),
        msgs::Convert(emitter->Data().particle_size()));
    EXPECT_DOUBLE_EQ(5.0, emitter->Data().lifetime().data());
    // TODO(anyone) add material check here
    EXPECT_DOUBLE_EQ(1.0, emitter->Data().min_velocity().data());
    EXPECT_DOUBLE_EQ(1.0, emitter->Data().max_velocity().data());
    EXPECT_EQ(math::Color::White,
        msgs::Convert(emitter->Data().color_start()));
    EXPECT_EQ(math::Color::White,
        msgs::Convert(emitter->Data().color_end()));
    EXPECT_DOUBLE_EQ(0.0, emitter->Data().scale_rate().data());
    EXPECT_EQ("", emitter->Data().color_range_image().data());
  }
}

/////////////////////////////////////////////////
// See https://github.com/gazebosim/gz-sim/issues/3977
TEST_F(ParticleEmitterTest,
    GZ_UTILS_TEST_DISABLED_ON_WIN32(CleanupOnEntityRemoval))
{
  this->LoadWorld("test/worlds/particle_emitter.sdf");
  this->server->Run(true, 1, false);

  Entity removedEmitterEntity{kNullEntity};
  Entity survivingEmitterEntity{kNullEntity};
  {
    auto ecm = this->server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    removedEmitterEntity = ecm->EntityByComponents(
        components::Name("smoke_emitter"));
    survivingEmitterEntity = ecm->EntityByComponents(
        components::Name("smoke_generator"));
  }
  ASSERT_NE(kNullEntity, removedEmitterEntity);
  ASSERT_NE(kNullEntity, survivingEmitterEntity);

  transport::Node node;
  const std::string serviceName =
      "/world/particle_emitters/particle_emitters";
  const std::string removedTopic =
      "/model/smoke_generator_demo_model/link/link/"
      "particle_emitter/smoke_emitter/cmd";
  const std::string survivingTopic =
      "/model/smoke_generator_demo_model_2/link/link/"
      "particle_emitter/smoke_generator/cmd";

  msgs::ParticleEmitter_V emittersRes;
  ASSERT_TRUE(this->RequestEmitters(node, serviceName, emittersRes));
  ASSERT_EQ(2, emittersRes.particle_emitter_size());

  auto pubRemoved = node.Advertise<msgs::ParticleEmitter>(removedTopic);
  auto pubSurviving = node.Advertise<msgs::ParticleEmitter>(survivingTopic);

  ASSERT_TRUE(this->WaitConnections(pubRemoved, true));
  ASSERT_TRUE(this->WaitConnections(pubSurviving, true));

  ASSERT_TRUE(this->server->RequestRemoveEntity(
      "smoke_generator_demo_model", true));
  this->server->Run(true, 1, false);

  {
    auto ecm = this->server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    EXPECT_FALSE(ecm->HasEntity(removedEmitterEntity));
    EXPECT_TRUE(ecm->HasEntity(survivingEmitterEntity));
  }

  ASSERT_TRUE(this->RequestEmitters(node, serviceName, emittersRes));
  ASSERT_EQ(1, emittersRes.particle_emitter_size());
  EXPECT_EQ("smoke_generator", emittersRes.particle_emitter(0).name());

  EXPECT_TRUE(this->WaitConnections(pubRemoved, false));
  EXPECT_TRUE(pubSurviving.HasConnections());

  // Publishing on the stale topic must not recreate or route commands.
  msgs::ParticleEmitter staleCmd;
  staleCmd.mutable_rate()->set_data(12.0);
  pubRemoved.Publish(staleCmd);
  this->server->Run(true, 1, false);

  // The surviving emitter must still receive commands.
  msgs::ParticleEmitter survivingCmd;
  survivingCmd.mutable_rate()->set_data(42.0);
  survivingCmd.mutable_emitting()->set_data(false);
  ASSERT_TRUE(pubSurviving.Publish(survivingCmd));

  bool cmdApplied{false};
  for (int i = 0; i < 30 && !cmdApplied; ++i)
  {
    this->server->Run(true, 1, false);
    auto ecm = this->server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    const auto *cmdComp = ecm->Component<components::ParticleEmitterCmd>(
        survivingEmitterEntity);
    if (cmdComp != nullptr &&
        cmdComp->Data().has_rate() &&
        math::equal(cmdComp->Data().rate().data(), 42.0f) &&
        cmdComp->Data().has_emitting() &&
        !cmdComp->Data().emitting().data())
    {
      cmdApplied = true;
    }
    else
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  EXPECT_TRUE(cmdApplied);

  // Queue a command while paused and then remove the surviving emitter's model.
  msgs::ParticleEmitter pendingCmd;
  pendingCmd.mutable_rate()->set_data(99.0);
  ASSERT_TRUE(pubSurviving.Publish(pendingCmd));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  this->server->RunOnce(true);

  ASSERT_TRUE(this->server->RequestRemoveEntity(
      "smoke_generator_demo_model_2", true));
  this->server->Run(true, 2, false);

  ASSERT_TRUE(this->RequestEmitters(node, serviceName, emittersRes));
  EXPECT_EQ(0, emittersRes.particle_emitter_size());
  EXPECT_TRUE(this->WaitConnections(pubSurviving, false));

  {
    auto ecm = this->server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    EXPECT_FALSE(ecm->HasEntity(survivingEmitterEntity));
    std::size_t cmdCount{0};
    ecm->Each<components::ParticleEmitterCmd>(
        [&cmdCount](const Entity &, const components::ParticleEmitterCmd *)
        {
          ++cmdCount;
          return true;
        });
    EXPECT_EQ(0u, cmdCount);
  }
}

/////////////////////////////////////////////////
// See https://github.com/gazebosim/gz-sim/issues/3977
TEST_F(ParticleEmitterTest,
    GZ_UTILS_TEST_DISABLED_ON_WIN32(SharedTopicCleanup))
{
  const std::string sdfString = R"(
<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="shared_emitters">
    <plugin
      filename="gz-sim-particle-emitter-system"
      name="gz::sim::systems::ParticleEmitter">
    </plugin>
    <model name="emitter_model_a">
      <static>true</static>
      <link name="link">
        <particle_emitter name="emitter_a" type="point">
          <topic>/shared_particle_emitter/cmd</topic>
        </particle_emitter>
      </link>
    </model>
    <model name="emitter_model_b">
      <static>true</static>
      <link name="link">
        <particle_emitter name="emitter_b" type="point">
          <topic>/shared_particle_emitter/cmd</topic>
        </particle_emitter>
      </link>
    </model>
  </world>
</sdf>)";

  this->serverConfig.SetSdfString(sdfString);
  this->server = std::make_unique<Server>(this->serverConfig);
  using namespace std::chrono_literals;
  this->server->SetUpdatePeriod(1ns);
  this->server->Run(true, 1, false);

  Entity emitterBEntity{kNullEntity};
  {
    auto ecm = this->server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    emitterBEntity = ecm->EntityByComponents(components::Name("emitter_b"));
  }
  ASSERT_NE(kNullEntity, emitterBEntity);

  transport::Node node;
  const std::string serviceName =
      "/world/shared_emitters/particle_emitters";
  const std::string sharedTopic = "/shared_particle_emitter/cmd";

  msgs::ParticleEmitter_V emittersRes;
  ASSERT_TRUE(this->RequestEmitters(node, serviceName, emittersRes));
  ASSERT_EQ(2, emittersRes.particle_emitter_size());

  auto pub = node.Advertise<msgs::ParticleEmitter>(sharedTopic);
  ASSERT_TRUE(this->WaitConnections(pub, true));

  ASSERT_TRUE(this->server->RequestRemoveEntity("emitter_model_a", true));
  this->server->Run(true, 1, false);

  ASSERT_TRUE(this->RequestEmitters(node, serviceName, emittersRes));
  ASSERT_EQ(1, emittersRes.particle_emitter_size());
  EXPECT_EQ("emitter_b", emittersRes.particle_emitter(0).name());
  EXPECT_TRUE(pub.HasConnections());

  msgs::ParticleEmitter cmd;
  cmd.mutable_rate()->set_data(17.0);
  ASSERT_TRUE(pub.Publish(cmd));

  bool cmdApplied{false};
  for (int i = 0; i < 30 && !cmdApplied; ++i)
  {
    this->server->Run(true, 1, false);
    auto ecm = this->server->EcmScope();
    ASSERT_TRUE(ecm.Valid());
    const auto *cmdComp = ecm->Component<components::ParticleEmitterCmd>(
        emitterBEntity);
    if (cmdComp != nullptr &&
        cmdComp->Data().has_rate() &&
        math::equal(cmdComp->Data().rate().data(), 17.0f))
    {
      cmdApplied = true;
    }
    else
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  EXPECT_TRUE(cmdApplied);

  ASSERT_TRUE(this->server->RequestRemoveEntity("emitter_model_b", true));
  this->server->Run(true, 1, false);

  ASSERT_TRUE(this->RequestEmitters(node, serviceName, emittersRes));
  EXPECT_EQ(0, emittersRes.particle_emitter_size());
  EXPECT_TRUE(this->WaitConnections(pub, false));
}
