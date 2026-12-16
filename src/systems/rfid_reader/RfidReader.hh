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

#ifndef SRC_SYSTEMS_RFID_READER_RFIDREADER_HH_
#define SRC_SYSTEMS_RFID_READER_RFIDREADER_HH_

#include <memory>
#include <gz/sim/System.hh>

namespace gz {
namespace sim {
// Inline bracket to help doxygen filtering.
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems {
// Forward declaration
class RfidReaderPrivate;

/// \brief System plugin that simulates an RFID proximity reader by detecting
/// named tag entities within a configurable range and publishing their tag
/// payloads over Gazebo Transport.
///
/// ## System Parameters
///
/// - `<topic>` (string, optional): Gazebo Transport topic on which detected
///   tag payloads (`gz.msgs.StringMsg`) are published. Defaults to
///   `/rfid/detections`.
/// - `<range_topic>` (string, optional): Gazebo Transport topic subscribed
///   to for dynamic runtime range updates (`gz.msgs.Double`, in meters).
///   Defaults to `/rfid/set_range`.
/// - `<tag_prefix>` (string, optional): Model name prefix used to identify
///   RFID tag entities in the world. Defaults to `rfid_tag_`.
/// - `<max_range>` (double, optional): Maximum detection radius in meters.
///   Defaults to `2.0`.
/// - `<update_rate>` (double, optional): Detection scan frequency in Hz.
///   Defaults to `10.0`.
class RfidReader
    : public System,
      public ISystemConfigure,
      public ISystemPostUpdate,
      public ISystemReset {
  /// \brief Constructor
 public:
  RfidReader();

  /// \brief Destructor
 public:
  ~RfidReader() override;

  // Documentation inherited
 public:
  void Configure(const Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm,
                 EventManager &_eventMgr) override;

  // Documentation inherited
 public:
  void PostUpdate(const UpdateInfo &_info,
                  const EntityComponentManager &_ecm) override;

  // Documentation inherited
 public:
  void Reset(const UpdateInfo &_info,
             EntityComponentManager &_ecm) override;

  /// \brief Private data pointer
 private:
  std::unique_ptr<RfidReaderPrivate> dataPtr;
};
}  // namespace systems
}
}  // namespace sim
}  // namespace gz

#endif  // SRC_SYSTEMS_RFID_READER_RFIDREADER_HH_
