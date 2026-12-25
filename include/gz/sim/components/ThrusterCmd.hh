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
#ifndef GZ_SIM_COMPONENTS_THRUSTERCMD_HH_
#define GZ_SIM_COMPONENTS_THRUSTERCMD_HH_

#include <gz/sim/components/Factory.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/config.hh>

namespace gz
{
namespace sim
{
// Inline bracket to help doxygen filtering.
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace components
{
  /// \brief Commanded thrust (or propeller angular velocity) of a thruster, in
  /// SI units (N for thrust, rad/s for angular velocity). This is set on the
  /// propeller joint. The Thruster system reads it as a thrust, unless
  /// `<use_angvel_cmd>` is true.
  /// \note The Thruster system does not clear this component after reading it.
  /// The value is used on every step until it is changed.
  using ThrusterCmd = Component<double, class ThrusterCmdTag>;
  GZ_SIM_DECLARE_COMPONENT("gz_sim_components.ThrusterCmd", ThrusterCmd)
}
}
}
}

#endif
