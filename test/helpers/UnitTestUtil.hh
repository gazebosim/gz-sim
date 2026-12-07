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
#ifndef GZ_SIM_UNIT_TEST_UTIL_HH_
#define GZ_SIM_UNIT_TEST_UTIL_HH_

#include <string>

#include <gtest/gtest.h>

#include <sdf/Root.hh>
#include <sdf/World.hh>
#include <sdf/Model.hh>
#include <sdf/Plugin.hh>

#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/ParentEntity.hh"
#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/SdfEntityCreator.hh"

namespace gz::sim::test
{
/////////////////////////////////////////////////
/// \brief Load a world from an SDF string, create entities, and copy the
/// world's first plugin SDF.
/// \param[in] _sdfString The SDF string to load.
/// \param[in] _ecm Mutable reference to ECM.
/// \param[in] _eventMgr Event manager used while creating entities.
/// \param[out] _entity The entity corresponding to the world.
/// \param[out] _pluginSdf Copy of the world's first plugin SDF.
/// \param[in] _loadPlugins If true, copy the world's first plugin SDF.
inline void LoadWorldContextImpl(
  const std::string &_sdfString,
  EntityComponentManager &_ecm,
  EventManager &_eventMgr,
  Entity &_entity,
  sdf::Plugin &_pluginSdf,
  bool _loadPlugins)
{
  sdf::Root root;
  root.LoadSdfString(_sdfString);

  ASSERT_EQ(1u, root.WorldCount());
  const sdf::World *worldSdf = root.WorldByIndex(0);
  ASSERT_NE(nullptr, worldSdf);

  if (_loadPlugins)
  {
    ASSERT_FALSE(worldSdf->Plugins().empty());
    _pluginSdf = worldSdf->Plugins()[0];
  }

  SdfEntityCreator entityCreator(_ecm, _eventMgr);

  _entity = entityCreator.CreateEntities(worldSdf);
  ASSERT_NE(kNullEntity, _entity);
}

/////////////////////////////////////////////////
/// \brief Load a world from an SDF string, create entities, and copy the
/// world's first plugin SDF.
/// \param[in] _sdfString The SDF string to load.
/// \param[in] _ecm Mutable reference to ECM.
/// \param[in] _eventMgr Event manager used while creating entities.
/// \param[out] _entity The entity corresponding to the world.
/// \param[out] _pluginSdf Copy of the world's first plugin SDF.
inline void LoadWorldContext(
  const std::string &_sdfString,
  EntityComponentManager &_ecm,
  EventManager &_eventMgr,
  Entity &_entity,
  sdf::Plugin &_pluginSdf)
{
  LoadWorldContextImpl(_sdfString, _ecm, _eventMgr, _entity, _pluginSdf, true);
}

/////////////////////////////////////////////////
/// \brief Load a world from an SDF string and create entities without
/// copying the plugin SDF.
/// \param[in] _sdfString The SDF string to load.
/// \param[in] _ecm Mutable reference to ECM.
/// \param[in] _eventMgr Event manager used while creating entities.
/// \param[out] _entity The entity corresponding to the world.
inline void LoadWorldContext(
  const std::string &_sdfString,
  EntityComponentManager &_ecm,
  EventManager &_eventMgr,
  Entity &_entity)
{
  sdf::Plugin pluginSdf;
  LoadWorldContextImpl(_sdfString, _ecm, _eventMgr, _entity, pluginSdf, false);
}

/////////////////////////////////////////////////
/// \brief Load a model from an SDF string, create entities, and copy the
/// model's first plugin SDF.
/// \param[in] _sdfString The SDF string to load.
/// \param[in] _ecm Mutable reference to ECM.
/// \param[in] _eventMgr Event manager used while creating entities.
/// \param[out] _entity The entity corresponding to the model.
/// \param[out] _pluginSdf Copy of the Model's first plugin SDF.
/// \param[in] _loadPlugins If true, copy the world's first plugin SDF.
inline void LoadModelContextImpl(
  const std::string &_sdfString,
  EntityComponentManager &_ecm,
  EventManager &_eventMgr,
  Entity &_entity,
  sdf::Plugin &_pluginSdf,
  bool _loadPlugins)
{
  sdf::Root root;
  root.LoadSdfString(_sdfString);

  ASSERT_EQ(1u, root.WorldCount());
  const sdf::World *worldSdf = root.WorldByIndex(0);
  ASSERT_NE(nullptr, worldSdf);

  ASSERT_EQ(1u, worldSdf->ModelCount());
  const sdf::Model *modelSdf = worldSdf->ModelByIndex(0);
  ASSERT_NE(nullptr, modelSdf);

  if (_loadPlugins)
  {
    ASSERT_FALSE(modelSdf->Plugins().empty());
    _pluginSdf = modelSdf->Plugins()[0];
  }

  SdfEntityCreator entityCreator(_ecm, _eventMgr);
  _entity = entityCreator.CreateEntitiesWithoutLoadingPlugins(modelSdf);
  ASSERT_NE(kNullEntity, _entity);
}

/////////////////////////////////////////////////
/// \brief Load a model from an SDF string, create entities, and copy the
/// model's first plugin SDF.
/// \param[in] _sdfString The SDF string to load.
/// \param[in] _ecm Mutable reference to ECM.
/// \param[in] _eventMgr Event manager used while creating entities.
/// \param[out] _entity The entity corresponding to the model.
/// \param[out] _pluginSdf Copy of the Model's first plugin SDF.
inline void LoadModelContext(
  const std::string &_sdfString,
  EntityComponentManager &_ecm,
  EventManager &_eventMgr,
  Entity &_entity,
  sdf::Plugin &_pluginSdf)
{
  LoadModelContextImpl(_sdfString, _ecm, _eventMgr, _entity, _pluginSdf, true);

}

/////////////////////////////////////////////////
/// \brief Load a model from an SDF string and create entities without
/// copying the plugin SDF.
/// \param[in] _sdfString The SDF string to load.
/// \param[in] _ecm Mutable reference to ECM.
/// \param[in] _eventMgr Event manager used while creating entities.
/// \param[out] _entity The entity corresponding to the model.
inline void LoadModelContext(
  const std::string &_sdfString,
  EntityComponentManager &_ecm,
  EventManager &_eventMgr,
  Entity &_entity)
{
  sdf::Plugin pluginSdf;
  LoadModelContextImpl(_sdfString, _ecm, _eventMgr, _entity, pluginSdf, false);
}

/////////////////////////////////////////////////
/// \brief Load a world and its model from an SDF string, create entities, and copy the
/// model's first plugin SDF.
/// \param[in] _sdfString The SDF string to load.
/// \param[in] _ecm Mutable reference to ECM.
/// \param[in] _eventMgr Event manager used while creating entities.
/// \param[out] _modelEntity The entity corresponding to the model.
/// \param[out] _pluginSdf Copy of the Model's first plugin SDF.
inline void LoadWorldModelContext(
  const std::string &_sdfString,
  EntityComponentManager &_ecm,
  EventManager &_eventMgr,
  Entity &_modelEntity,
  sdf::Plugin &_pluginSdf)
{
  sdf::Root root;
  root.LoadSdfString(_sdfString);

  ASSERT_EQ(1u, root.WorldCount());
  const sdf::World *worldSdf = root.WorldByIndex(0);
  ASSERT_NE(nullptr, worldSdf);

  ASSERT_EQ(1u, worldSdf->ModelCount());
  const sdf::Model *modelSdf = worldSdf->ModelByIndex(0);
  ASSERT_NE(nullptr, modelSdf);

  ASSERT_FALSE(modelSdf->Plugins().empty());
  _pluginSdf = modelSdf->Plugins()[0];

  SdfEntityCreator entityCreator(_ecm, _eventMgr);
  auto worldEntity = entityCreator.CreateEntities(worldSdf);
  ASSERT_NE(kNullEntity, worldEntity);

  _modelEntity = _ecm.EntityByComponents(
    components::Model(),
    components::Name(modelSdf->Name()),
    components::ParentEntity(worldEntity));
  ASSERT_NE(kNullEntity, _modelEntity);
}

} // namespace gz::sim::test

#endif  // GZ_SIM_UNIT_TEST_UTIL_HH_
