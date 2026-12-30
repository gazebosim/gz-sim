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

#include "VisualizeFrustum.hh"

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <gz/common/Console.hh>
#include <gz/common/Profiler.hh>

#include <gz/plugin/Register.hh>

#include <gz/math/Pose3.hh>

#include "CameraState.hh"

#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Entity.hh"

#include "gz/rendering/RenderTypes.hh"
#include "gz/rendering/RenderingIface.hh"
#include "gz/rendering/RenderEngine.hh"
#include "gz/rendering/Scene.hh"
#include "gz/rendering/FrustumVisual.hh"

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{
  /// \brief Private data class for VisualizeFrustum
  class VisualizeFrustumPrivate
  {
    public: rendering::ScenePtr scene;
    public: rendering::FrustumVisualPtr frustum;
    public: frustum::CameraState state;
    public: std::optional<frustum::Sample> sample;
    public: std::optional<frustum::Sample> drawn;
    public: std::chrono::steady_clock::time_point nextRefresh{};
    public: std::mutex serviceMutex;
    public: bool initialized{false};
    public: bool displayVisual{true};
  };
}
}
}

using namespace gz;
using namespace sim;

/////////////////////////////////////////////////
VisualizeFrustum::VisualizeFrustum()
  : GuiSystem(), dataPtr(new VisualizeFrustumPrivate)
{
}

/////////////////////////////////////////////////
VisualizeFrustum::~VisualizeFrustum()
{
  std::lock_guard<std::mutex> lock(this->dataPtr->serviceMutex);
  if (this->dataPtr->scene && this->dataPtr->frustum)
    this->dataPtr->scene->DestroyVisual(this->dataPtr->frustum);
}

/////////////////////////////////////////////////
void VisualizeFrustum::LoadFrustum()
{
  auto scene = rendering::sceneFromFirstRenderEngine();
  if (!scene)
  {
    gzerr << "Internal error: scene is null." << std::endl;
    return;
  }

  // Create frustum visual
  gzdbg << "Creating frustum visual" << std::endl;
  auto root = scene->RootVisual();

  // Create a frustum visual
  this->dataPtr->frustum = scene->CreateFrustumVisual();
  if (!this->dataPtr->frustum)
  {
    gzwarn << "Failed to create frustum, visualize frustum plugin won't work."
           << std::endl;

    gz::gui::App()->findChild<
        gz::gui::MainWindow *>()->removeEventFilter(this);
  }
  else
  {
    this->dataPtr->scene = scene;
    root->AddChild(this->dataPtr->frustum);
    this->dataPtr->frustum->SetVisible(false);
    this->dataPtr->initialized = true;
  }
}

/////////////////////////////////////////////////
void VisualizeFrustum::LoadConfig(const tinyxml2::XMLElement *)
{
  if (this->title.empty())
    this->title = "Visualize frustum";

  gz::gui::App()->findChild<
    gz::gui::MainWindow *>()->installEventFilter(this);
}

/////////////////////////////////////////////////
bool VisualizeFrustum::eventFilter(QObject *_obj, QEvent *_event)
{
  if (_event->type() == gz::gui::events::Render::kType)
  {
    // This event is called in the RenderThread, so it's safe to make
    // rendering calls here

    std::lock_guard<std::mutex> lock(this->dataPtr->serviceMutex);
    if (!this->dataPtr->initialized)
    {
      this->LoadFrustum();
    }

    if (this->dataPtr->frustum)
    {
      auto &d = *this->dataPtr;
      const bool visible = d.displayVisual && d.sample.has_value();
      if (visible)
      {
        const auto &g = d.sample->shape;
        // A geometry snapshot is copied unchanged between updates.
        // Keep even small calibration changes without allocating a vector.
        const auto parameters = [](const frustum::Geometry &_shape)
        {
          return std::array<double, 4>{_shape.horizontalFov,
              _shape.aspectRatio, _shape.nearClip, _shape.farClip};
        };
        const bool geometryChanged = !d.drawn ||
            parameters(d.drawn->shape) != parameters(g);
        const bool poseChanged = !d.drawn || d.drawn->pose != d.sample->pose;
        if (geometryChanged)
        {
          d.frustum->SetNearClipPlane(g.nearClip);
          d.frustum->SetFarClipPlane(g.farClip);
          d.frustum->SetHFOV(gz::math::Angle(g.horizontalFov));
          d.frustum->SetAspectRatio(g.aspectRatio);
        }
        if (geometryChanged || poseChanged)
        {
          d.frustum->SetWorldPose(d.sample->pose);
          d.frustum->Update();
          d.drawn = d.sample;
        }
      }
      d.frustum->SetVisible(visible);
    }
  }
  return QObject::eventFilter(_obj, _event);
}

void VisualizeFrustum::Update(const UpdateInfo &, EntityComponentManager &_ecm)
{
  GZ_PROFILE("VisualizeFrustum::Update");
  auto &d = *this->dataPtr;
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(d.serviceMutex);
    // Refresh the catalog separately from per-tick pose updates.
    const auto now = std::chrono::steady_clock::now();
    if (now >= d.nextRefresh || _ecm.HasEntitiesMarkedForRemoval())
    {
      const auto old = d.state.cameras;
      const auto oldSelection = d.state.selected;
      d.state.Refresh(_ecm);
      changed = old != d.state.cameras || oldSelection != d.state.selected;
      d.nextRefresh = now + std::chrono::milliseconds(500);
    }
    d.sample = d.state.Read(_ecm);
  }
  if (changed)
    emit this->camerasChanged();
}

QStringList VisualizeFrustum::Cameras() const
{
  std::lock_guard<std::mutex> lock(this->dataPtr->serviceMutex);
  QStringList names;
  for (const auto &entry : this->dataPtr->state.cameras)
    names.append(QString::fromStdString(entry.first));
  return names;
}

QString VisualizeFrustum::Selection() const
{
  std::lock_guard<std::mutex> lock(this->dataPtr->serviceMutex);
  return QString::fromStdString(this->dataPtr->state.selected);
}

void VisualizeFrustum::Select(const QString &_name)
{
  auto &d = *this->dataPtr;
  {
    std::lock_guard<std::mutex> lock(d.serviceMutex);
    const auto key = _name.toStdString();
    if (!d.state.cameras.count(key) || key == d.state.selected)
      return;
    d.state.selected = key;
    d.sample.reset();
  }
  emit this->camerasChanged();
}

void VisualizeFrustum::OnRefresh()
{
  std::lock_guard<std::mutex> lock(this->dataPtr->serviceMutex);
  this->dataPtr->nextRefresh = {};
}

void VisualizeFrustum::DisplayVisual(bool _value)
{
  std::lock_guard<std::mutex> lock(this->dataPtr->serviceMutex);
  this->dataPtr->displayVisual = _value;
}

GZ_ADD_PLUGIN(gz::sim::VisualizeFrustum, gz::gui::Plugin)
