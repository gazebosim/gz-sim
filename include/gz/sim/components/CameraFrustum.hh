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
#ifndef GZ_SIM_COMPONENTS_CAMERA_FRUSTUM_HH_
#define GZ_SIM_COMPONENTS_CAMERA_FRUSTUM_HH_

#include <optional>
#include <vector>
#include <cmath>
#include <sdf/Camera.hh>
#include <sdf/Sensor.hh>
#include <gz/math/Helpers.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>
#include <gz/sim/components/Serialization.hh>
#include <gz/sim/config.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{
namespace components
{
/// \brief A symmetric camera viewing volume, independent of frame IDs.
/// The vector is [horizontal FOV (radians), aspect ratio,
/// near clip (m), far clip (m)]. It is populated from the server-side SDF
/// configuration before it is serialized to the GUI ECM.
using CameraFrustum = Component<std::vector<double>, class CameraFrustumTag,
    serializers::VectorDoubleSerializer>;
GZ_SIM_DECLARE_COMPONENT("gz_sim_components.CameraFrustum", CameraFrustum)

struct CameraFrustumGeometry
{
  double horizontalFov, aspectRatio, nearClip, farClip;

  /// \brief Serialize in a fixed, documented order.
  std::vector<double> Data() const
  {
    return {horizontalFov, aspectRatio, nearClip, farClip};
  }
};

inline bool ValidCameraFrustum(const CameraFrustumGeometry &_g)
{
  return std::isfinite(_g.horizontalFov) && _g.horizontalFov > 0 &&
      _g.horizontalFov < GZ_PI && std::isfinite(_g.aspectRatio) &&
      _g.aspectRatio > 0 && std::isfinite(_g.nearClip) && _g.nearClip >= 0 &&
      std::isfinite(_g.farClip) && _g.farClip > _g.nearClip &&
      std::isfinite(std::tan(_g.horizontalFov * 0.5) * _g.farClip) &&
      std::isfinite(std::tan(_g.horizontalFov * 0.5) *
          _g.farClip / _g.aspectRatio);
}

inline std::optional<CameraFrustumGeometry> CameraShape(const sdf::Camera &_cam)
{
  const auto width = static_cast<double>(_cam.ImageWidth());
  const auto height = static_cast<double>(_cam.ImageHeight());
  if (width <= 0 || height <= 0)
    return {};
  CameraFrustumGeometry g{_cam.HorizontalFov().Radian(), width / height,
      _cam.NearClip(), _cam.FarClip()};

  // The visual is a symmetric perspective frustum. Match explicitly
  // configured focal lengths, including non-square pixels. Off-axis
  // principal points and skew cannot be represented by this visual.
  if (_cam.HasLensProjection() || _cam.HasLensIntrinsics())
  {
    const auto fx = _cam.HasLensProjection() ?
        _cam.LensProjectionFx() : _cam.LensIntrinsicsFx();
    const auto fy = _cam.HasLensProjection() ?
        _cam.LensProjectionFy() : _cam.LensIntrinsicsFy();
    if (!(std::isfinite(fx) && fx > 0 && std::isfinite(fy) && fy > 0))
      return {};
    g.horizontalFov = 2 * std::atan(width / (2 * fx));
    g.aspectRatio = (width / fx) / (height / fy);
  }
  if (!ValidCameraFrustum(g))
    return {};
  return g;
}


/// \brief Extract geometry from the full server-side SDF sensor.
/// A perspective frustum cannot express fisheye or off-axis distortion.
/// Off-axis principal points and skew use the same symmetric approximation
/// as the existing frustum display; non-perspective wide-angle lenses are
/// excluded.
inline std::optional<CameraFrustumGeometry> CameraFrustumFromSensor(
    const sdf::Sensor &_sensor)
{
  if (_sensor.Type() == sdf::SensorType::LOGICAL_CAMERA)
  {
    auto el = _sensor.Element();
    if (el && el->HasElement("logical_camera"))
      el = el->FindElement("logical_camera");
    if (!el || !el->HasElement("horizontal_fov") ||
        !el->HasElement("aspect_ratio") || !el->HasElement("near") ||
        !el->HasElement("far"))
      return {};
    CameraFrustumGeometry g{el->Get<double>("horizontal_fov"),
        el->Get<double>("aspect_ratio"), el->Get<double>("near"),
        el->Get<double>("far")};
    return ValidCameraFrustum(g) ?
        std::optional<CameraFrustumGeometry>(g) : std::nullopt;
  }

  switch (_sensor.Type())
  {
    case sdf::SensorType::CAMERA:
    case sdf::SensorType::DEPTH_CAMERA:
    case sdf::SensorType::RGBD_CAMERA:
    case sdf::SensorType::THERMAL_CAMERA:
    case sdf::SensorType::SEGMENTATION_CAMERA:
    case sdf::SensorType::BOUNDINGBOX_CAMERA:
    case sdf::SensorType::WIDE_ANGLE_CAMERA:
      break;
    default:
      return {};
  }
  const auto *cam = _sensor.CameraSensor();
  if (!cam || (_sensor.Type() == sdf::SensorType::WIDE_ANGLE_CAMERA &&
      cam->LensType() != "gnomonical"))
    return {};
  return CameraShape(*cam);
}

/// \brief Safely decode the payload received by the GUI.
inline std::optional<CameraFrustumGeometry> DecodeCameraFrustum(
    const std::vector<double> &_values)
{
  if (_values.size() != 4u)
    return {};
  CameraFrustumGeometry g{_values[0], _values[1], _values[2], _values[3]};
  return ValidCameraFrustum(g) ?
      std::optional<CameraFrustumGeometry>(g) : std::nullopt;
}
}
}
}
}

#endif
