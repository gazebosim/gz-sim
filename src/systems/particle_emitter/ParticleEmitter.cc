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

#include <gz/msgs/particle_emitter.pb.h>
#include <gz/msgs/particle_emitter_v.pb.h>

#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Profiler.hh>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>

#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/ParticleEmitter.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/Util.hh>
#include "ParticleEmitter.hh"

using namespace std::chrono_literals;

using namespace gz;
using namespace sim;
using namespace systems;

// Private data class.
class gz::sim::systems::ParticleEmitterPrivate
{
  /// \brief Callback for receiving particle emitter commands.
  /// \param[in] _msg Particle emitter message.
  public: void OnCmd(const gz::msgs::ParticleEmitter &_msg,
              const transport::MessageInfo &_info);

  public: bool EmittersService(gz::msgs::ParticleEmitter_V &_res);

  /// \brief Remove tracking state for an emitter entity.
  /// Must be called with both mutex and serviceMutex held.
  /// \param[in] _entity Particle emitter entity to remove.
  /// \param[out] _topicsToUnsubscribe Topics with no remaining emitters.
  public: void RemoveEmitterLocked(Entity _entity,
              std::vector<std::string> &_topicsToUnsubscribe);

  /// \brief The transport node.
  public: gz::transport::Node node;

  /// \brief Map of topic name to particle emitter entity.
  public: std::map<std::string, Entity> emitterTopicMap;

  /// \brief Map of particle emitter entity to command topic name.
  public: std::map<Entity, std::string> entityTopicMap;

  /// \brief Map of Entity to particle emitter command requested externally.
  public: std::map<Entity, gz::msgs::ParticleEmitter> userCmd;

  /// \brief A mutex to protect the user command.
  public: std::mutex mutex;

  /// \brief Protects serviceEmitters.
  public: std::mutex serviceMutex;

  /// \brief Cached emitter descriptions keyed by entity for the emitter
  /// service.
  public: std::map<Entity, msgs::ParticleEmitter> serviceEmitters;
};

//////////////////////////////////////////////////
void ParticleEmitterPrivate::OnCmd(const msgs::ParticleEmitter &_msg,
    const transport::MessageInfo &_info)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  std::map<std::string, Entity>::const_iterator iter =
    this->emitterTopicMap.find(_info.Topic());
  if (iter != this->emitterTopicMap.end())
  {
    this->userCmd[iter->second].CopyFrom(_msg);
  }
  else
  {
    gzwarn << "Topic[" << _info.Topic() << "] is not known to the particle "
      "emitter system. The requested command will be ignored.\n";
  }
}

//////////////////////////////////////////////////
bool ParticleEmitterPrivate::EmittersService(
    gz::msgs::ParticleEmitter_V &_res)
{
  _res.Clear();

  std::scoped_lock<std::mutex> lock(this->serviceMutex);
  for (const auto & entry : this->serviceEmitters)
  {
    _res.add_particle_emitter()->CopyFrom(entry.second);
  }
  return true;
}

//////////////////////////////////////////////////
void ParticleEmitterPrivate::RemoveEmitterLocked(
    Entity _entity, std::vector<std::string> &_topicsToUnsubscribe)
{
  this->userCmd.erase(_entity);
  this->serviceEmitters.erase(_entity);

  auto topicIt = this->entityTopicMap.find(_entity);
  if (topicIt == this->entityTopicMap.end())
    return;

  const std::string topic = topicIt->second;
  this->entityTopicMap.erase(topicIt);

  auto mapIt = this->emitterTopicMap.find(topic);
  if (mapIt != this->emitterTopicMap.end() && mapIt->second == _entity)
  {
    Entity replacement = kNullEntity;
    for (const auto & entry : this->entityTopicMap)
    {
      if (entry.second == topic)
      {
        replacement = entry.first;
        break;
      }
    }

    if (replacement != kNullEntity)
    {
      mapIt->second = replacement;
    }
    else
    {
      this->emitterTopicMap.erase(mapIt);
      _topicsToUnsubscribe.push_back(topic);
    }
  }
}

//////////////////////////////////////////////////
ParticleEmitter::ParticleEmitter()
  : System(), dataPtr(std::make_unique<ParticleEmitterPrivate>())
{
}

//////////////////////////////////////////////////
void ParticleEmitter::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> & /*_sdf*/,
    EntityComponentManager &_ecm,
    EventManager & /*_eventMgr*/)
{
  // World
  const components::Name *name = _ecm.Component<components::Name>(_entity);
  if (name == nullptr)
  {
    gzerr << "World with id: " << _entity
           << " has no name. ParticleEmitter cannot create transport topics\n";
    return;
  }

  std::string emittersService = "/world/" + name->Data() + "/particle_emitters";
  if (this->dataPtr->node.Advertise(emittersService,
        &ParticleEmitterPrivate::EmittersService, this->dataPtr.get()))
  {
    gzmsg << "Serving particle emitter information on ["
      << emittersService << "]" << std::endl;
  }
  else
  {
    gzerr << "Something went wrong, failed to advertise [" << emittersService
           << "]" << std::endl;
  }
}

//////////////////////////////////////////////////
void ParticleEmitter::PreUpdate(const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm)
{
  GZ_PROFILE("ParticleEmitter::PreUpdate");

  std::vector<std::string> topicsToUnsubscribe;
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    std::lock_guard<std::mutex> serviceLock(this->dataPtr->serviceMutex);

    _ecm.EachRemoved<components::ParticleEmitter>(
        [&](const Entity &_entity,
            const components::ParticleEmitter *) -> bool
        {
          this->dataPtr->RemoveEmitterLocked(_entity, topicsToUnsubscribe);
          return true;
        });

    std::vector<Entity> staleEntities;
    for (const auto & entry : this->dataPtr->entityTopicMap)
    {
      if (!_ecm.HasEntity(entry.first) ||
          !_ecm.EntityHasComponentType(
              entry.first, components::ParticleEmitter::typeId))
      {
        staleEntities.push_back(entry.first);
      }
    }
    for (const Entity entity : staleEntities)
    {
      this->dataPtr->RemoveEmitterLocked(entity, topicsToUnsubscribe);
    }
  }

  // Unsubscribe outside mutex to avoid lock-order inversion with OnCmd.
  for (const auto & topic : topicsToUnsubscribe)
  {
    this->dataPtr->node.Unsubscribe(topic);
  }

  std::lock_guard<std::mutex> lock(this->dataPtr->mutex);

  // Create particle emitters
  {
    std::lock_guard<std::mutex> serviceLock(this->dataPtr->serviceMutex);
    _ecm.EachNew<components::ParticleEmitter, components::ParentEntity,
      components::Pose>(
      [&](const Entity &_entity,
          const components::ParticleEmitter *_emitter,
          const components::ParentEntity *_parent,
          const components::Pose *_pose)->bool
        {
          std::string topic = _emitter->Data().topic().data();

          // If a topic has not been specified, then generate topic based
          // on the scoped name.
          if (topic.empty())
          {
            topic = topicFromScopedName(_entity, _ecm) + "/cmd";
          }

          if (this->dataPtr->emitterTopicMap.find(topic) ==
              this->dataPtr->emitterTopicMap.end())
          {
            if (!this->dataPtr->node.Subscribe(
                  topic, &ParticleEmitterPrivate::OnCmd, this->dataPtr.get()))
            {
              gzerr << "Error subscribing to topic [" << topic << "]. "
                << "Particle emitter will not receive updates." << std::endl;
              return false;
            }
          }
          gzmsg << "Particle emitter["
            << scopedName(_entity, _ecm, "::", false) << "] subscribed "
            << "to command messages on topic[" << topic << "]\n";

          // Store the topic name so that we can apply user commands
          // correctly.
          this->dataPtr->emitterTopicMap[topic] = _entity;
          this->dataPtr->entityTopicMap[_entity] = topic;

          // Store the emitter information in the service map, which
          // can then be used in the particle_emitters service.
          msgs::ParticleEmitter emitterMsg;
          emitterMsg.CopyFrom(_emitter->Data());
          msgs::Set(emitterMsg.mutable_pose(), _pose->Data());

          // Set the particle emitter frame
          auto frameData = emitterMsg.mutable_header()->add_data();
          frameData->set_key("frame");
          frameData->add_value(
              removeParentScope(
                scopedName(_parent->Data(), _ecm, "::", false), "::"));

          this->dataPtr->serviceEmitters[_entity] = std::move(emitterMsg);

          return true;
        });
  }

  if (this->dataPtr->userCmd.empty() || _info.paused)
    return;

  // Process each command
  for (const auto & cmd : this->dataPtr->userCmd)
  {
    if (!_ecm.HasEntity(cmd.first) ||
        this->dataPtr->entityTopicMap.find(cmd.first) ==
            this->dataPtr->entityTopicMap.end())
    {
      continue;
    }

    // Create component.
    auto emitterComp = _ecm.Component<components::ParticleEmitterCmd>(
        cmd.first);
    if (!emitterComp)
    {
      _ecm.CreateComponent(cmd.first,
          components::ParticleEmitterCmd(cmd.second));
    }
    else
    {
      emitterComp->Data() = cmd.second;

      // Note: we process the cmd component in RenderUtil but if there is only
      // rendering on the gui side, it will not be able to remove the cmd
      // component from the ECM. It seems like adding OneTimeChange here will
      // make sure the cmd component is found again in Each call on GUI side.
      // todo(anyone) find a better way to process this cmd component in
      // RenderUtil.cc
      _ecm.SetChanged(cmd.first,
          components::ParticleEmitterCmd::typeId,
          ComponentState::OneTimeChange);
    }
  }
  this->dataPtr->userCmd.clear();
}

GZ_ADD_PLUGIN(ParticleEmitter,
                    gz::sim::System,
                    ParticleEmitter::ISystemConfigure,
                    ParticleEmitter::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(ParticleEmitter,
                          "gz::sim::systems::ParticleEmitter")
