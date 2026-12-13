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

#include "src/systems/rfid_reader/RfidReader.hh"

#include <gz/msgs/double.pb.h>
#include <gz/msgs/stringmsg.pb.h>

#include <atomic>
#include <chrono>
#include <string>

#include <gz/common/Console.hh>
#include <gz/common/Profiler.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

using gz::sim::systems::RfidReader;
using gz::sim::systems::RfidReaderPrivate;

class gz::sim::systems::RfidReaderPrivate {
  /// \brief Callback for runtime detection range updates.
  /// \param[in] _msg New maximum detection range in meters.
 public:
  void OnRangeUpdate(const gz::msgs::Double &_msg) {
    if (_msg.data() >= 0.0) {
      this->maxRange.store(_msg.data());
      gzdbg << "[RfidReader] Detection range updated to: "
            << _msg.data() << " m" << std::endl;
    } else {
      gzwarn << "[RfidReader] Ignored negative range value: "
             << _msg.data() << std::endl;
    }
  }

  /// \brief Entity to which this plugin is attached.
 public:
  gz::sim::Entity readerEntity{gz::sim::kNullEntity};

  /// \brief Prefix identifying RFID tag models in the world.
 public:
  std::string tagPrefix{"rfid_tag_"};

  /// \brief Maximum detection range in meters.
 public:
  std::atomic<double> maxRange{2.0};

  /// \brief Period between detection scans.
 public:
  std::chrono::steady_clock::duration updatePeriod{
      std::chrono::milliseconds(100)};

  /// \brief Simulation time of the last detection scan.
 public:
  std::chrono::steady_clock::duration lastUpdateTime{0};

  /// \brief Gazebo Transport node.
 public:
  gz::transport::Node node;

  /// \brief Publisher for detected tag payloads.
 public:
  gz::transport::Node::Publisher detectionPub;
};

//////////////////////////////////////////////////
RfidReader::RfidReader()
    : dataPtr(std::make_unique<RfidReaderPrivate>()) {
}

//////////////////////////////////////////////////
RfidReader::~RfidReader() = default;

//////////////////////////////////////////////////
void RfidReader::Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &/*_ecm*/,
                           EventManager &/*_eventMgr*/) {
  this->dataPtr->readerEntity = _entity;

  std::string pubTopic = "/rfid/detections";
  std::string rangeTopic = "/rfid/set_range";

  if (_sdf->HasElement("topic"))
    pubTopic = _sdf->Get<std::string>("topic");

  if (_sdf->HasElement("range_topic"))
    rangeTopic = _sdf->Get<std::string>("range_topic");

  if (_sdf->HasElement("tag_prefix"))
    this->dataPtr->tagPrefix = _sdf->Get<std::string>("tag_prefix");

  if (_sdf->HasElement("max_range")) {
    const double configuredRange = _sdf->Get<double>("max_range");
    if (configuredRange >= 0.0) {
      this->dataPtr->maxRange.store(configuredRange);
    } else {
      gzwarn << "[RfidReader] Negative <max_range> ignored; using default "
             << this->dataPtr->maxRange.load() << " m" << std::endl;
    }
  }

  if (_sdf->HasElement("update_rate")) {
    const double updateRate = _sdf->Get<double>("update_rate");
    if (updateRate > 0.0) {
      auto periodSec = std::chrono::duration<double>(1.0 / updateRate);
      this->dataPtr->updatePeriod =
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              periodSec);
    } else {
      gzwarn << "[RfidReader] Non-positive <update_rate> ignored; using 10 Hz"
             << std::endl;
    }
  }

  this->dataPtr->detectionPub =
      this->dataPtr->node.Advertise<gz::msgs::StringMsg>(pubTopic);

  this->dataPtr->node.Subscribe(
      rangeTopic, &RfidReaderPrivate::OnRangeUpdate, this->dataPtr.get());

  gzdbg << "[RfidReader] Initialized on entity [" << _entity
        << "] | Prefix: '" << this->dataPtr->tagPrefix
        << "' | Range: " << this->dataPtr->maxRange.load() << " m"
        << " | Pub: " << pubTopic
        << " | Range Sub: " << rangeTopic << std::endl;
}

//////////////////////////////////////////////////
void RfidReader::PostUpdate(const UpdateInfo &_info,
                            const EntityComponentManager &_ecm) {
  GZ_PROFILE("RfidReader::PostUpdate");

  if (_info.paused)
    return;

  if ((_info.simTime - this->dataPtr->lastUpdateTime) <
      this->dataPtr->updatePeriod) {
    return;
  }

  this->dataPtr->lastUpdateTime = _info.simTime;

  if (!_ecm.EntityHasComponentType(this->dataPtr->readerEntity,
                                   gz::sim::components::Pose::typeId)) {
    return;
  }

  const gz::math::Pose3d readerPose =
      gz::sim::worldPose(this->dataPtr->readerEntity, _ecm);
  const double currentMaxRange = this->dataPtr->maxRange.load();

  _ecm.Each<gz::sim::components::Model,
            gz::sim::components::Name,
            gz::sim::components::Pose>(
      [&](const gz::sim::Entity &_entity,
          const gz::sim::components::Model *,
          const gz::sim::components::Name *_name,
          const gz::sim::components::Pose *) -> bool {
        if (_entity == this->dataPtr->readerEntity)
          return true;

        const std::string &modelName = _name->Data();
        if (modelName.rfind(this->dataPtr->tagPrefix, 0) == 0) {
          const gz::math::Pose3d tagPose =
              gz::sim::worldPose(_entity, _ecm);
          const double distance = readerPose.Pos().Distance(tagPose.Pos());

          if (distance <= currentMaxRange) {
            const std::string tagPayload =
                modelName.substr(this->dataPtr->tagPrefix.size());

            gz::msgs::StringMsg msg;
            msg.set_data(tagPayload);
            this->dataPtr->detectionPub.Publish(msg);
          }
        }
        return true;
      });
}

//////////////////////////////////////////////////
void RfidReader::Reset(const UpdateInfo &/*_info*/,
                       EntityComponentManager &/*_ecm*/) {
  this->dataPtr->lastUpdateTime = std::chrono::steady_clock::duration::zero();
}

GZ_ADD_PLUGIN(RfidReader,
              gz::sim::System,
              RfidReader::ISystemConfigure,
              RfidReader::ISystemPostUpdate,
              RfidReader::ISystemReset)

GZ_ADD_PLUGIN_ALIAS(RfidReader, "gz::sim::systems::RfidReader")
