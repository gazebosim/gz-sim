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
#pragma once
#include <map>
#include <optional>
#include <string>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/math/Pose3.hh>
#include <gz/sim/components/CameraFrustum.hh>

namespace gz::sim::frustum
{
using Geometry = gz::sim::components::CameraFrustumGeometry;
struct Sample
{
  Geometry shape;
  gz::math::Pose3d pose;
};

class
#if defined(GZ_SIM_FRUSTUM_TESTS) && defined(__GNUC__)
    __attribute__((visibility("default")))
#endif
    CameraState
{
  public: using Catalog = std::map<std::string, gz::sim::Entity>;
  public: void Refresh(const gz::sim::EntityComponentManager &_ecm);
  public: std::optional<Sample> Read(
      const gz::sim::EntityComponentManager &_ecm) const;
  public: Catalog cameras;
  public: std::string selected;
  private: bool firstSelection{true};
};
}
