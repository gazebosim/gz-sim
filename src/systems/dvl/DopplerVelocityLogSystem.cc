/*
 * Copyright (C) 2022 Open Source Robotics Foundation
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

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include <gz/common/Profiler.hh>

#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/CustomSensor.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/SphericalCoordinates.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/Util.hh>

#include <gz/sim/rendering/Events.hh>

#include <gz/plugin/Register.hh>

#include <gz/rendering/Camera.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>

#include <gz/sensors/DopplerVelocityLog.hh>
#include <gz/sensors/Manager.hh>

#include "DopplerVelocityLogSystem.hh"

namespace gz
{
namespace sim
{
namespace requests
{
/// \brief A request for sensor creation.
struct CreateSensor
{
  sdf::Sensor sdf;
  gz::sim::Entity entity;
  gz::sim::Entity parent;
  std::string parentName;
};

/// \brief A request for sensor destruction.
struct DestroySensor
{
  /// \brief Entity to destroy
  gz::sim::Entity entity;
};

/// \brief A request for a world state update for sensors.
struct SetWorldState
{
  /// \brief World state
  gz::sensors::WorldState worldState;

  /// \brief Simulation time of the iteration the world state is from
  std::chrono::steady_clock::duration simTime{0};
};

/// \brief A request for an environmental data update for sensors.
struct SetEnvironmentalData
{
  /// \brief Environment data
  std::shared_ptr<gz::sensors::EnvironmentalData> environmentalData;
};

/// \brief Union request type.
using SomeRequest = std::variant<
  CreateSensor, DestroySensor,
  SetWorldState, SetEnvironmentalData>;

}  // namespace requests
}
}

/// \brief Private data class.
class gz::sim::systems::DopplerVelocityLogSystem::Implementation
{
  /// \brief Callback invoked in the rendering thread before a rendering update
  public: void OnPreRender();

  /// \brief Callback invoked in the rendering thread during a rendering update
  public: void OnRender();

  /// \brief Callback invoked in the rendering thread after a rendering update
  public: void OnPostRender();

  /// \brief Callback invoked in the rendering thread before stopping
  public: void OnRenderTeardown();

  /// \brief Find visual with given entity id
  /// \param[in] _scene Pointer to Scene
  /// \param[in] _entity Entity ID
  public: gz::rendering::VisualPtr FindEntityVisual(
    gz::rendering::ScenePtr _scene, gz::sim::Entity _entity);

  /// \brief Overload to handle sensor creation requests. Reports the
  /// outcome to the simulation thread, in creationResults.
  public: void Handle(requests::CreateSensor _request);

  /// \brief Create a sensor.
  /// \return True if the sensor was created.
  public: bool Create(requests::CreateSensor &_request);

  /// \brief Overload to handle sensor destruction requests.
  public: void Handle(requests::DestroySensor _request);

  /// \brief Overload to handle world state update requests.
  public: void Handle(requests::SetWorldState _request);

  /// \brief Overload to handle environment data update requests.
  public: void Handle(requests::SetEnvironmentalData _request);

  /// \brief Take the world state for a frame from the queue: the newest
  /// one that is not newer than the frame. Older ones are dropped, newer
  /// ones are kept for the frames of their own iterations.
  /// Call it with requestsMutex locked.
  /// \param[in] _frameTime Simulation time of the frame, see Scene::Time
  /// \return The world state, if there is one for the frame
  public: std::optional<requests::SetWorldState> TakeWorldState(
      const std::chrono::steady_clock::duration &_frameTime);

  /// \brief Implementation for Configure() hook.
  public: void DoConfigure(
      const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &_eventMgr);

  /// \brief Implementation for PreUpdate() hook.
  public: void DoPreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm);

  /// \brief Implementation for Update() hook.
  public: void DoUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm);

  /// \brief Implementation for PostUpdate() hook.
  public: void DoPostUpdate(
      const gz::sim::UpdateInfo &_info,
      const gz::sim::EntityComponentManager &_ecm);

  /// \brief State of all entities in the world in simulation thread
  public: std::optional<gz::sensors::WorldState> latestWorldState;

  /// \brief State of all entities in the world in simulation thread
  public: std::shared_ptr<
    gz::sensors::EnvironmentalData> latestEnvironmentalData;

  /// \brief The world's environmental data set last handed to the sensors,
  /// to notice a reload.
  public: std::shared_ptr<
    gz::sim::components::EnvironmentalData> lastEnvironmentalData;

  /// \brief Connection to the pre-render event.
  public: gz::common::ConnectionPtr preRenderConn;

  /// \brief Connection to the render event.
  public: gz::common::ConnectionPtr renderConn;

  /// \brief Connection to the post-render event.
  public: gz::common::ConnectionPtr postRenderConn;

  /// \brief Connection to the render teardown event.
  public: gz::common::ConnectionPtr renderTeardownConn;

  /// \brief Pointer to the event manager
  public: gz::sim::EventManager *eventMgr = nullptr;

  //// \brief Pointer to the rendering scene
  public: gz::rendering::ScenePtr scene;

  /// \brief Sensor managers
  public: gz::sensors::Manager sensorManager;

  /// \brief Entities of known sensors (in simulation thread)
  public: std::unordered_set<gz::sim::Entity> knownSensorEntities;

  /// \brief Entities of sensors whose creation the rendering thread has not
  /// reported yet (in simulation thread)
  public: std::unordered_set<gz::sim::Entity> awaitedCreations;

  /// \brief Entities of sensors the rendering thread created (in simulation
  /// thread)
  public: std::unordered_set<gz::sim::Entity> createdSensors;

  /// \brief Outcome of each creation request handled by the rendering
  /// thread, true if the sensor was created, for the simulation thread to
  /// take. Protected by requestsMutex.
  public: std::vector<std::pair<gz::sim::Entity, bool>> creationResults;

  /// \brief Sensor ID per sensor entity mapping in rendering thread
  public: std::unordered_map<
    gz::sim::Entity, gz::sensors::SensorId> sensorIdPerEntity;

  /// \brief IDs of sensors updated in the last rendering pass
  public: std::vector<gz::sensors::SensorId> updatedSensorIds;

  /// \brief Queue of requests from simulation thread to rendering thread
  public: std::vector<requests::SomeRequest> perStepRequests;

  /// \brief Mutex to synchronize access to queued requests
  public: std::mutex requestsMutex;

  /// \brief Create/Destroy sensor requests queue, popped by the rendering
  /// thread.
  public: std::vector<requests::SomeRequest> queuedRequests;

  /// \brief SetWorldState requests queue, in simulation time order, popped
  /// by the rendering thread.
  public: std::vector<requests::SetWorldState> queuedSetWorldRequests;

  /// \brief Simulation time of the iteration for which a frame was asked
  /// for in DoPreUpdate, while that iteration's DoPostUpdate, which queues
  /// the world state for the frame, has not finished. Protected by
  /// requestsMutex.
  public: std::optional<std::chrono::steady_clock::duration>
      awaitedPostUpdateTime;

  /// \brief Notified when DoPostUpdate clears awaitedPostUpdateTime.
  public: std::condition_variable postUpdateDone;

  /// \brief Flag for pending (ie. queued) requests.
  public: std::atomic<bool> pendingRequests{false};

  /// \brief Flag for pending (ie. queued) set world state requests.
  public: std::atomic<bool> pendingSetWorldRequests{false};

  /// \brief Flag for
  public: bool needsUpdate{false};

  /// \brief Simulation time of the last world state applied (in rendering
  /// thread).
  public: std::chrono::steady_clock::duration simTime{0};

  /// \brief Simulation time at which the next DVL sensor is due; max while
  /// no sensor has been updated.
  public: std::chrono::steady_clock::duration nextUpdateTime{
    std::chrono::steady_clock::duration::max()};

  /// \brief Whether any DVL had a subscriber when last updated (set in the
  /// rendering thread). True until the first update.
  public: std::atomic<bool> anySensorConnected{true};

  /// \brief Simulation time of the last frame asked for while no DVL had a
  /// subscriber.
  public: std::chrono::steady_clock::duration lastIdleFrame{0};

  /// \brief No DVL has a subscriber and this iteration asks for no frame
  /// to find out whether one has: queue no world state either.
  public: bool idle{false};

  /// \brief Mutex to protect current simulation times
  public: std::mutex timeMutex;
};

using namespace gz;
using namespace sim;
using namespace systems;

/// \brief While no DVL has a subscriber, the longest a new subscriber waits
/// for the first update.
static constexpr std::chrono::seconds kIdleFramePeriod{1};

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::DoConfigure(
    const gz::sim::Entity &,
    const std::shared_ptr<const sdf::Element> &,
    gz::sim::EntityComponentManager &,
    gz::sim::EventManager &_eventMgr)
{
  // DVL sensors ask for the frames that they need with ForceRender in
  // DoPreUpdate. Connecting to the on-demand render events instead of
  // PreRender, Render and PostRender keeps the Sensors system from rendering
  // on every iteration for them.
  this->preRenderConn =
      _eventMgr.Connect<gz::sim::events::OnDemandPreRender>(
          std::bind(&Implementation::OnPreRender, this));

  this->renderConn =
      _eventMgr.Connect<gz::sim::events::OnDemandRender>(
          std::bind(&Implementation::OnRender, this));

  this->postRenderConn =
      _eventMgr.Connect<gz::sim::events::OnDemandPostRender>(
          std::bind(&Implementation::OnPostRender, this));

  this->renderTeardownConn =
      _eventMgr.Connect<gz::sim::events::RenderTeardown>(
          std::bind(&Implementation::OnRenderTeardown, this));

  this->eventMgr = &_eventMgr;
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::DoPreUpdate(
  const gz::sim::UpdateInfo &_info,
  gz::sim::EntityComponentManager &_ecm)
{
  // Read the world's environmental data whenever it changes, not only
  // while the world entity is new, so a data set reloaded at run time
  // reaches the sensors too.
  {
    const auto *env = _ecm.Component<gz::sim::components::Environment>(
        gz::sim::worldEntity(_ecm));
    if (nullptr != env && env->Data() != this->lastEnvironmentalData)
    {
      this->lastEnvironmentalData = env->Data();
      // \todo(anyone) Create an EnvironmentalData DOM class
      // in sdformat and make gz-sensors and gz-sim use this
      // generic data structure? Currently the data structure is
      // duplicated in the two libraries.
      auto envData = sensors::EnvironmentalData::MakeShared(
          env->Data()->frame, env->Data()->reference,
          static_cast<gz::sensors::EnvironmentalData::ReferenceUnits>(
              env->Data()->units),
          env->Data()->staticTime);

      this->perStepRequests.push_back(
        requests::SetEnvironmentalData{envData});
    }
  }

  _ecm.EachNew<gz::sim::components::CustomSensor,
               gz::sim::components::ParentEntity>(
    [&](const gz::sim::Entity &_entity,
        const gz::sim::components::CustomSensor *_custom,
        const gz::sim::components::ParentEntity *_parent) -> bool
    {
      using namespace gz::sim;
      // Get sensor's scoped name without the world
      std::string sensorScopedName = removeParentScope(
          scopedName(_entity, _ecm, "::", false), "::");

      // Check sensor's type before proceeding
      sdf::Sensor sdf = _custom->Data();
      sdf::ElementPtr root = sdf.Element();
      if (!root->HasAttribute("gz:type"))
      {
        gzmsg << "No 'gz:type' attribute in custom sensor "
               << "[" << sensorScopedName << "]. Ignoring."
               << std::endl;
        return true;
      }
      auto type = root->Get<std::string>("gz:type");
      if (type != "dvl")
      {
        gzdbg << "Found custom sensor [" << sensorScopedName << "]"
               << " of '" << type << "' type. Ignoring." << std::endl;
        return true;
      }
      gzdbg << "Found custom sensor [" << sensorScopedName << "]"
             << " of '" << type << "' type!" << std::endl;

      sdf.SetName(sensorScopedName);

      // Check topic
      TopicNameOptions topicNameOptions;
      topicNameOptions.sdfElementName = "topic";
      topicNameOptions.topicNamespace = scopedNamespace(_ecm, _entity);
      topicNameOptions.defaultTopicPrefix = scopedName(_entity, _ecm);
      topicNameOptions.defaultTopicSuffix = "dvl/velocity";
      auto topic = resolvedTopicName(sdf.Element(), topicNameOptions);
      sdf.SetTopic(topic);
      _ecm.CreateComponent(_entity, components::SensorTopic(topic));

      auto parentName =
          _ecm.Component<components::Name>(_parent->Data());

      enableComponent<components::WorldPose>(_ecm, _entity);
      enableComponent<components::WorldAngularVelocity>(_ecm, _entity);
      enableComponent<components::WorldLinearVelocity>(_ecm, _entity);

      this->perStepRequests.push_back(requests::CreateSensor{
          sdf, _entity, _parent->Data(), parentName->Data()});

      this->knownSensorEntities.insert(_entity);
      this->awaitedCreations.insert(_entity);
      return true;
    });

  // What the rendering thread created, or failed to create
  {
    std::lock_guard<std::mutex> lock(this->requestsMutex);
    for (const auto &[entity, created] : this->creationResults)
    {
      // Removed meanwhile: nothing to track
      if (this->awaitedCreations.erase(entity) > 0u && created)
        this->createdSensors.insert(entity);
    }
    this->creationResults.clear();
  }

  // Ask for a frame here and not in DoPostUpdate: the Sensors system
  // decides whether to render in this iteration in its PostUpdate, which may
  // run before ours or in parallel with it, while all PreUpdate calls are
  // done by then.
  std::lock_guard<std::mutex> timeLock(this->timeMutex);
  bool sensorsDue =
      !_info.paused && this->nextUpdateTime <= _info.simTime;
  // A DVL with no subscriber skips its update (DopplerVelocityLog::Update
  // returns before rendering), so its frames would be rendered for nothing.
  // While no DVL has one, ask for a frame at most once a second, to find
  // out whether one has subscribed since, and queue no world state between
  // those frames: a queued state is a pending request, which asks for a
  // frame too.
  this->idle = false;
  if (!this->anySensorConnected && !_info.paused)
  {
    // (after a reset to an earlier time, the next frame is asked for now)
    if (_info.simTime >= this->lastIdleFrame &&
        _info.simTime - this->lastIdleFrame < kIdleFramePeriod)
    {
      sensorsDue = false;
      this->idle = true;
    }
    else if (sensorsDue)
    {
      this->lastIdleFrame = _info.simTime;
    }
  }
  // From a creation request until the rendering thread has handled it and,
  // if it created the sensor, updated it once, ask for a frame on every
  // iteration, like the Sensors system does for its own sensors: until then
  // nextUpdateTime is unknown here, so DoPreUpdate can't tell when the sensor
  // is due, and the frames keep the simulation in step with the rendering
  // thread, which takes a long frame to create the sensor. A sensor that
  // could not be created asks for nothing.
  const bool sensorsPending = !this->awaitedCreations.empty() ||
      (!this->createdSensors.empty() &&
       this->nextUpdateTime == std::chrono::steady_clock::duration::max());
  if (sensorsDue || sensorsPending || !this->perStepRequests.empty() ||
      (this->pendingRequests && !this->idle))
  {
    // The frame can start before our DoPostUpdate has queued the world
    // state for it; OnPreRender waits for it. Not while paused: the wait
    // tells iterations apart by their simulation time, which paused
    // iterations share, so the frame of one would wait for the DoPostUpdate
    // of the next, which runs after the Sensors system has waited for that
    // frame. A paused iteration doesn't move the world in time anyway.
    if (!_info.paused)
    {
      std::lock_guard<std::mutex> lock(this->requestsMutex);
      this->awaitedPostUpdateTime = _info.simTime;
    }
    // this is a non-blocking call that force render to occur in the next
    // render iteration in the render thread
    this->eventMgr->Emit<gz::sim::events::ForceRender>();
  }
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::DoPostUpdate(
  const gz::sim::UpdateInfo &_info,
  const gz::sim::EntityComponentManager &_ecm)
{
  _ecm.EachRemoved<gz::sim::components::CustomSensor>(
    [&](const gz::sim::Entity &_entity,
        const gz::sim::components::CustomSensor *)
    {
      if (this->knownSensorEntities.count(_entity))
      {
        this->perStepRequests.push_back(
            requests::DestroySensor{_entity});
        this->knownSensorEntities.erase(_entity);
        this->awaitedCreations.erase(_entity);
        this->createdSensors.erase(_entity);
      }
      return true;
    });

  std::lock_guard<std::mutex> timeLock(this->timeMutex);

  // With no sensor left, none is due: the last one's due time would ask for
  // a frame on every iteration. The rendering thread, once it has destroyed
  // the sensors, finds none due either.
  if (this->knownSensorEntities.empty())
    this->nextUpdateTime = std::chrono::steady_clock::duration::max();

  if (!this->perStepRequests.empty() || (
        !_info.paused && this->nextUpdateTime <= _info.simTime &&
        !this->idle))
  {
    requests::SetWorldState request;
    request.simTime = _info.simTime;
    auto component = _ecm.Component<
      gz::sim::components::SphericalCoordinates
    >(gz::sim::worldEntity(_ecm));
    if (component)
    {
      request.worldState.origin = component->Data();
    }

    _ecm.Each<gz::sim::components::WorldPose,
              gz::sim::components::WorldLinearVelocity,
              gz::sim::components::WorldAngularVelocity>(
      [&](const gz::sim::Entity &_entity,
          const gz::sim::components::WorldPose *_pose,
          const gz::sim::components::WorldLinearVelocity *_linearVelocity,
          const gz::sim::components::WorldAngularVelocity *_angularVelocity)
      {
        auto & kinematicState = request.worldState.kinematics[_entity];

        kinematicState.pose = _pose->Data();
        kinematicState.linearVelocity = _linearVelocity->Data();
        kinematicState.angularVelocity = _angularVelocity->Data();
        return true;
      });;

    {
      std::lock_guard<std::mutex> lock(this->requestsMutex);

      this->queuedRequests.insert(
          this->queuedRequests.end(),
          std::make_move_iterator(this->perStepRequests.begin()),
          std::make_move_iterator(this->perStepRequests.end()));
      this->perStepRequests.clear();

      // Keep the world states in simulation time order, one per iteration
      // at most: drop those that are not older than this one (the same
      // iteration while paused, or from before a reset). Each frame takes
      // the one of its own iteration, see TakeWorldState.
      auto &states = this->queuedSetWorldRequests;
      states.erase(std::remove_if(states.begin(), states.end(),
          [&](const requests::SetWorldState &_state)
          {
            return _state.simTime >= request.simTime;
          }), states.end());
      states.push_back(std::move(request));
    }

    this->pendingRequests = true;
    this->pendingSetWorldRequests = true;
  }

  // A frame asked for in DoPreUpdate may be waiting for this, see
  // OnPreRender.
  {
    std::lock_guard<std::mutex> lock(this->requestsMutex);
    this->awaitedPostUpdateTime.reset();
  }
  this->postUpdateDone.notify_all();
}

//////////////////////////////////////////////////
gz::rendering::VisualPtr
    DopplerVelocityLogSystem::Implementation::FindEntityVisual(
    gz::rendering::ScenePtr _scene, gz::sim::Entity _entity)
{
  for (unsigned int i = 0; i < _scene->VisualCount(); ++i)
  {
    gz::rendering::VisualPtr visual = _scene->VisualByIndex(i);
    if (visual->HasUserData("gazebo-entity"))
    {
      auto userData = visual->UserData("gazebo-entity");
      if (_entity == std::get<uint64_t>(userData))
      {
        return visual;
      }
    }
  }
  return gz::rendering::VisualPtr();
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::Handle(
    requests::CreateSensor _request)
{
  const bool created = this->Create(_request);
  std::lock_guard<std::mutex> lock(this->requestsMutex);
  this->creationResults.emplace_back(_request.entity, created);
}

//////////////////////////////////////////////////
bool DopplerVelocityLogSystem::Implementation::Create(
    requests::CreateSensor &_request)
{
  auto *sensor =
      this->sensorManager.CreateSensor<
          gz::sensors::DopplerVelocityLog>(_request.sdf);
  if (nullptr == sensor)
  {
    gzerr << "Failed to create sensor "
           << "[" << _request.sdf.Name() << "]"
           << std::endl;
    return false;
  }

  sensor->SetEntity(_request.entity);
  sensor->SetParent(_request.parentName);

  // Set the scene so it can create the rendering sensor
  sensor->SetScene(this->scene);
  sensor->SetManualSceneUpdate(true);

  if (this->latestWorldState)
  {
    sensor->SetWorldState(*this->latestWorldState);
  }

  if (this->latestEnvironmentalData)
  {
    sensor->SetEnvironmentalData(*this->latestEnvironmentalData);
  }

  gz::rendering::VisualPtr parentVisual =
      this->FindEntityVisual(this->scene, _request.parent);
  if (!parentVisual)
  {
    gzerr << "Failed to find parent visual for sensor "
           << "[" << _request.sdf.Name() << "]" << std::endl;
    if (!this->sensorManager.Remove(sensor->Id()))
    {
      gzerr << "Internal error, missing sensor "
             << "[" << _request.sdf.Name() << "]"
             << std::endl;
    }
    return false;
  }
  for (auto renderingSensor : sensor->RenderingSensors())
  {
    parentVisual->AddChild(renderingSensor);
  }

  // Track sensor id for this sensor entity
  this->sensorIdPerEntity.insert({_request.entity, sensor->Id()});

  // Force (first) sensor update
  this->needsUpdate = true;
  return true;
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::Handle(
    requests::DestroySensor _request)
{
  auto it = this->sensorIdPerEntity.find(_request.entity);
  if (it != this->sensorIdPerEntity.end())
  {
    auto *sensor = dynamic_cast<gz::sensors::DopplerVelocityLog *>(
        this->sensorManager.Sensor(it->second));
    if (sensor)
    {
      for (auto renderingSensor : sensor->RenderingSensors())
      {
        renderingSensor->RemoveParent();
      }
      this->sensorManager.Remove(it->second);
    }
    else
    {
      gzerr << "Internal error, missing DVL sensor for entity "
             << "[" << _request.entity << "]" << std::endl;
    }
    this->sensorIdPerEntity.erase(it);
  }
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::Handle(
    requests::SetWorldState _request)
{
  this->simTime = _request.simTime;
  this->latestWorldState = std::move(_request.worldState);
  for (const auto& [_, sensorId] : this->sensorIdPerEntity)
  {
    auto *sensor = dynamic_cast<gz::sensors::DopplerVelocityLog *>(
        this->sensorManager.Sensor(sensorId));
    sensor->SetWorldState(*this->latestWorldState);
  }
  this->needsUpdate = true;
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::Handle(
    requests::SetEnvironmentalData _request)
{
  this->latestEnvironmentalData = std::move(_request.environmentalData);
  for (const auto& [_, sensorId] : this->sensorIdPerEntity)
  {
    auto *sensor = dynamic_cast<gz::sensors::DopplerVelocityLog *>(
        this->sensorManager.Sensor(sensorId));
    sensor->SetEnvironmentalData(*this->latestEnvironmentalData);
  }
  this->needsUpdate = true;
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::OnPreRender()
{
  GZ_PROFILE("DopplerVelocityLogSystem::Implementation::OnPreRender");

  if (!this->scene)
  {
    this->scene = gz::rendering::sceneFromFirstRenderEngine();
  }

  // The scene time is the simulation time of the iteration this frame is
  // for.
  const auto frameTime = this->scene ? this->scene->Time() :
      std::chrono::steady_clock::duration::max();

  std::vector<requests::SomeRequest> requests;
  std::optional<requests::SetWorldState> worldState;
  {
    std::unique_lock<std::mutex> lock(this->requestsMutex);
    // If DoPreUpdate asked for this frame, the DoPostUpdate of the same
    // iteration may not have queued the world state yet: the Sensors system
    // starts the frame in its PostUpdate, which may run before ours or in
    // parallel with it. Wait for it, so that the frame gets the world state
    // of its own iteration and not of the next one. DoPostUpdate never
    // waits for the rendering thread.
    this->postUpdateDone.wait(lock, [&]
    {
      return this->awaitedPostUpdateTime != frameTime;
    });

    if (!this->pendingRequests.exchange(false))
      return;

    requests = std::move(this->queuedRequests);
    this->queuedRequests.clear();
    worldState = this->TakeWorldState(frameTime);
    // World states of later iterations wait for their own frames
    if (!this->queuedSetWorldRequests.empty())
      this->pendingRequests = true;
  }

  // handle requests - create/destroy sensor
  for (auto &request : requests)
  {
    std::visit([this](auto & req) {
      this->Handle(std::move(req));
    }, request);
  }
  // handle set world state request
  if (worldState)
    this->Handle(std::move(*worldState));
}

//////////////////////////////////////////////////
std::optional<requests::SetWorldState>
DopplerVelocityLogSystem::Implementation::TakeWorldState(
    const std::chrono::steady_clock::duration &_frameTime)
{
  std::optional<requests::SetWorldState> worldState;
  auto &states = this->queuedSetWorldRequests;
  auto it = states.begin();
  for (; it != states.end() && it->simTime <= _frameTime; ++it)
    worldState = std::move(*it);
  states.erase(states.begin(), it);
  return worldState;
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::OnRender()
{
  GZ_PROFILE("DopplerVelocityLogSystem::Implementation::OnRender");
  if (!this->scene->IsInitialized() ||
      this->scene->SensorCount() == 0)
  {
    return;
  }

  if (this->needsUpdate)
  {
    if (this->pendingSetWorldRequests.exchange(false))
    {
      std::optional<requests::SetWorldState> worldState;
      {
        std::lock_guard<std::mutex> lock(this->requestsMutex);
        worldState = this->TakeWorldState(this->scene->Time());
      }
      // handle set world state request
      if (worldState)
        this->Handle(std::move(*worldState));
    }

    auto closestUpdateTime = std::chrono::steady_clock::duration::max();

    std::lock_guard<std::mutex> timeLock(this->timeMutex);

    bool anyConnected = false;
    for (const auto & [_, sensorId] : this->sensorIdPerEntity)
    {
      gz::sensors::Sensor *sensor =
          this->sensorManager.Sensor(sensorId);

      constexpr bool kForce = true;
      if (sensor->Update(this->simTime, !kForce))
      {
        this->updatedSensorIds.push_back(sensorId);
      }
      anyConnected = anyConnected || sensor->HasConnections();

      closestUpdateTime = std::min(
          sensor->NextDataUpdateTime(), closestUpdateTime);
    }
    this->nextUpdateTime = closestUpdateTime;
    this->anySensorConnected = anyConnected;

    this->needsUpdate = false;
  }
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::OnPostRender()
{
  GZ_PROFILE("DopplerVelocityLogSystem::Implementation::OnPostRender");

  std::lock_guard<std::mutex> timeLock(this->timeMutex);

  for (const auto & sensorId : this->updatedSensorIds)
  {
    auto *sensor =
        dynamic_cast<gz::sensors::DopplerVelocityLog *>(
            this->sensorManager.Sensor(sensorId));
    sensor->PostUpdate(this->simTime);
  }
  this->updatedSensorIds.clear();
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Implementation::OnRenderTeardown()
{
  GZ_PROFILE("DopplerVelocityLogSystem::Implementation::OnRenderTeardown");
  for (const auto & [entityId, sensorId] : this->sensorIdPerEntity)
  {
    auto *sensor = dynamic_cast<gz::sensors::DopplerVelocityLog *>(
        this->sensorManager.Sensor(sensorId));
    if (sensor)
    {
      for (auto renderingSensor : sensor->RenderingSensors())
      {
        renderingSensor->RemoveParent();
      }
      this->sensorManager.Remove(sensorId);
    }
    else
    {
      gzerr << "Internal error, missing DVL sensor for entity "
             << "[" << entityId << "]" << std::endl;
    }
  }
  this->sensorIdPerEntity.clear();
}

//////////////////////////////////////////////////
DopplerVelocityLogSystem::DopplerVelocityLogSystem()
  : dataPtr(gz::utils::MakeUniqueImpl<Implementation>())
{
}

//////////////////////////////////////////////////
DopplerVelocityLogSystem::~DopplerVelocityLogSystem()
{
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &_eventMgr)
{
  GZ_PROFILE("DopplerVelocityLogSystem::Configure");
  this->dataPtr->DoConfigure(_entity, _sdf, _ecm, _eventMgr);
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::PreUpdate(
  const gz::sim::UpdateInfo &_info,
  gz::sim::EntityComponentManager &_ecm)
{
  GZ_PROFILE("DopplerVelocityLogSystem::PreUpdate");
  this->dataPtr->DoPreUpdate(_info, _ecm);
}

//////////////////////////////////////////////////
void DopplerVelocityLogSystem::PostUpdate(
  const gz::sim::UpdateInfo &_info,
  const gz::sim::EntityComponentManager &_ecm)
{
  GZ_PROFILE("DopplerVelocityLogSystem::PostUpdate");
  this->dataPtr->DoPostUpdate(_info, _ecm);
}

GZ_ADD_PLUGIN(DopplerVelocityLogSystem,
  System,
  DopplerVelocityLogSystem::ISystemConfigure,
  DopplerVelocityLogSystem::ISystemPreUpdate,
  DopplerVelocityLogSystem::ISystemPostUpdate
)

GZ_ADD_PLUGIN_ALIAS(DopplerVelocityLogSystem,
  "gz::sim::systems::DopplerVelocityLogSystem"
)
