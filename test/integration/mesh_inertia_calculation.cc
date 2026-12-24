/*
 * Copyright (C) 2023 Open Source Robotics Foundation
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
#include <cstddef>
#include <optional>
#include <string>

#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>

#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

#include <gz/common/Filesystem.hh>

#include <gz/math/Inertial.hh>
#include <gz/math/MassMatrix3.hh>
#include <gz/math/Material.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Matrix3.hh>
#include <gz/math/Vector3.hh>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "test_config.hh"
#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Util.hh"

using namespace gz;
using namespace sim;

/// \brief Test Mesh Inertia Calculation
class MeshInertiaCalculationTest : public InternalFixture<::testing::Test>
{
};

/// \brief Load an SDF world and run mesh inertia tests. Two options for
/// running the test:
/// 1) the server is launched with path to SDF file, or
/// 2) the server is launched from an sdf string.
/// \param[in] _path Path to SDF
/// \param[in] _testFunc Test function that checks mesh inertia values
/// \param[in] _loadFromSdfStr True to load from SDF string instead of file
void loadSdfAndTest(const std::string &_path,
    std::function<void(const gz::sim::ServerConfig &)> _testFunc,
    bool _loadFromSdfStr)
{
  common::setenv(
      "GZ_SIM_RESOURCE_PATH",
      common::joinPaths(PROJECT_SOURCE_PATH, "test", "worlds", "models"));

  gz::sim::ServerConfig serverConfig;
  if (_loadFromSdfStr)
  {
    // Test mesh inertial calculator with sdf loaded from string
    std::ifstream sdfFile(_path);
    std::stringstream buffer;
    buffer << sdfFile.rdbuf();
    serverConfig.SetSdfString(buffer.str());
    sdfFile.close();
  }
  else
  {
    // Test mesh inertial calculator with sdf loaded from file
    serverConfig.SetSdfFile(_path);
  }

  _testFunc(serverConfig);
}

void cylinderColladaMeshInertiaCalculation(
    const gz::sim::ServerConfig &_serverConfig)
{
  size_t kIter = 100u;

  // Start server and run.
  gz::sim::Server server(_serverConfig);

  ASSERT_FALSE(server.Running());
  ASSERT_FALSE(*server.Running(0));
  ASSERT_TRUE(server.Run(true, kIter, false));

  auto ecm = server.EcmScope();
  ASSERT_TRUE(ecm.Valid());

  // Get link of collada cylinder
  gz::sim::Entity modelEntity = ecm->EntityByComponents(
    gz::sim::components::Name("cylinder_dae"),
    gz::sim::components::Model()
  );

  gz::sim::Model model = gz::sim::Model(modelEntity);
  ASSERT_TRUE(model.Valid(*ecm));

  gz::sim::Entity linkEntity = model.LinkByName(*ecm, "cylinder_dae");
  gz::sim::Link link = gz::sim::Link(linkEntity);
  ASSERT_TRUE(link.Valid(*ecm));

  // Enable checks for pose values
  link.EnableVelocityChecks(*ecm);

  ASSERT_NE(link.WorldInertiaMatrix(*ecm), std::nullopt);
  ASSERT_NE(link.WorldInertialPose(*ecm), std::nullopt);
  ASSERT_NE(link.WorldPose(*ecm), std::nullopt);

  // The cylinder has a radius of 1m, length of 2m, and density of 1240 kg/m³.
  // Volume: πr²h = 2π ≈ 6.283
  // Mass: ρV = (1240.0) * 2π ≈ 7791.1497
  // Ix = Iy : 1/12 * m(3r² + h²)  = m/12 * (3 + 4) ≈ 4544.83
  // Iz : ½mr² ≈ 3895.57
  gz::math::Inertiald meshInertial;
  meshInertial.SetMassMatrix(gz::math::MassMatrix3d(
      7791.1497,
      gz::math::Vector3d(4544.83, 4544.83, 3895.57),
      gz::math::Vector3d::Zero
    ));
    meshInertial.SetPose(gz::math::Pose3d::Zero);
  gz::math::Matrix3 inertiaMatrix = meshInertial.Moi();

  // Check the Inertia Matrix within a tolerance of 0.005 since we are
  // comparing a mesh cylinder with an ideal cylinder. For values more closer
  // to the ideal, a higher number of vertices would be required in mesh
  EXPECT_TRUE(
    link.WorldInertiaMatrix(*ecm).value().Equal(inertiaMatrix, 0.005));

  // Check the Inertial Pose and Link Pose. Their world poses should be the
  // same since the inertial pose relative to the link is zero.
  EXPECT_EQ(link.WorldInertialPose(*ecm).value(),
    worldPose(linkEntity, *ecm) * gz::math::Pose3d::Zero);
}

// Tests are disabled on Windows
// See https://github.com/gazebosim/gz-sim/issues/2801
TEST(MeshInertiaCalculationTest,
  GZ_UTILS_TEST_DISABLED_ON_WIN32(
  CylinderColladaMeshInertiaCalculation))
{
  std::string sdfFilePath = common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds", "mesh_inertia_calculation.sdf");
  loadSdfAndTest(sdfFilePath, cylinderColladaMeshInertiaCalculation, false);
}

TEST(MeshInertiaCalculationTest,
  GZ_UTILS_TEST_DISABLED_ON_WIN32(
  CylinderColladaMeshInertiaCalculationSdfStr))
{
  std::string sdfFilePath = common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds", "mesh_inertia_calculation.sdf");
  loadSdfAndTest(sdfFilePath, cylinderColladaMeshInertiaCalculation, true);
}

void cylinderColladaMeshWithNonCenterOriginInertiaCalculation(
    const gz::sim::ServerConfig &_serverConfig)
{
  size_t kIter = 100u;

  // Start server and run.
  gz::sim::Server server(_serverConfig);

  ASSERT_FALSE(server.Running());
  ASSERT_FALSE(*server.Running(0));
  ASSERT_TRUE(server.Run(true, kIter, false));

  auto ecm = server.EcmScope();
  ASSERT_TRUE(ecm.Valid());

  // Get link of collada cylinder
  gz::sim::Entity modelEntity = ecm->EntityByComponents(
    gz::sim::components::Name("cylinder_dae_bottom_origin"),
    gz::sim::components::Model()
  );

  gz::sim::Model model = gz::sim::Model(modelEntity);
  ASSERT_TRUE(model.Valid(*ecm));

  gz::sim::Entity linkEntity = model.LinkByName(*ecm,
    "cylinder_dae_bottom_origin");
  gz::sim::Link link = gz::sim::Link(linkEntity);
  ASSERT_TRUE(link.Valid(*ecm));

  // Enable checks for pose values
  link.EnableVelocityChecks(*ecm);

  ASSERT_NE(link.WorldInertiaMatrix(*ecm), std::nullopt);
  ASSERT_NE(link.WorldInertialPose(*ecm), std::nullopt);
  ASSERT_NE(link.WorldPose(*ecm), std::nullopt);

  // The cylinder has a radius of 1m, length of 2m, and density of 1240 kg/m³.
  // Volume: πr²h = 2π ≈ 6.283
  // Mass: ρV = (1240.0) * 2π ≈ 7791.1497
  // Ix = Iy : 1/12 * m(3r² + h²)  = m/12 * (3 + 4) ≈ 4544.83
  // Iz : ½mr² ≈ 3895.57
  gz::math::Inertiald meshInertial;
  meshInertial.SetMassMatrix(gz::math::MassMatrix3d(
      7791.1497,
      gz::math::Vector3d(4544.83, 4544.83, 3895.57),
      gz::math::Vector3d::Zero
    ));
    meshInertial.SetPose(gz::math::Pose3d::Zero);
  gz::math::Matrix3 inertiaMatrix = meshInertial.Moi();

  // Check the Inertia Matrix within a tolerance of 0.005 since we are
  // comparing a mesh cylinder with an ideal cylinder. For values more closer
  // to the ideal, a higher number of vertices would be required in mesh
  EXPECT_TRUE(
    link.WorldInertiaMatrix(*ecm).value().Equal(inertiaMatrix, 0.005));

  // Check the Inertial Pose
  // Since the height of cylinder is 2m and origin is at center of bottom face
  // the center of mass (inertial pose) will be 1m above the ground
  EXPECT_EQ(link.WorldInertialPose(*ecm).value(),
    worldPose(linkEntity, *ecm) * gz::math::Pose3d(0, 0, 1, 0, 0, 0));
}

// Tests are disabled on Windows
// See https://github.com/gazebosim/gz-sim/issues/2801
TEST(MeshInertiaCalculationTest,
  GZ_UTILS_TEST_DISABLED_ON_WIN32(
  CylinderColladaMeshWithNonCenterOriginInertiaCalculation))
{
  std::string sdfFilePath = common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds", "mesh_inertia_calculation.sdf");
  loadSdfAndTest(sdfFilePath,
                 cylinderColladaMeshWithNonCenterOriginInertiaCalculation,
                 false);
}

TEST(MeshInertiaCalculationTest,
  GZ_UTILS_TEST_DISABLED_ON_WIN32(
  CylinderColladaMeshWithNonCenterOriginInertiaCalculationSdfStr))
{
  std::string sdfFilePath = common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds", "mesh_inertia_calculation.sdf");
  loadSdfAndTest(sdfFilePath,
                 cylinderColladaMeshWithNonCenterOriginInertiaCalculation,
                 true);
}

void cylinderColladaOptimizedMeshInertiaCalculation(
    const gz::sim::ServerConfig &_serverConfig)
{
  size_t kIter = 100u;

  // Start server and run.
  gz::sim::Server server(_serverConfig);

  ASSERT_FALSE(server.Running());
  ASSERT_FALSE(*server.Running(0));
  ASSERT_TRUE(server.Run(true, kIter, false));

  auto ecm = server.EcmScope();
  ASSERT_TRUE(ecm.Valid());

  // Get link of collada cylinder
  gz::sim::Entity modelEntity = ecm->EntityByComponents(
    gz::sim::components::Name("cylinder_dae_convex_decomposition"),
    gz::sim::components::Model()
  );

  gz::sim::Model model = gz::sim::Model(modelEntity);
  ASSERT_TRUE(model.Valid(*ecm));

  gz::sim::Entity linkEntity =
      model.LinkByName(*ecm, "cylinder_dae_convex_decomposition");
  gz::sim::Link link = gz::sim::Link(linkEntity);
  ASSERT_TRUE(link.Valid(*ecm));

  // Enable checks for pose values
  link.EnableVelocityChecks(*ecm);

  ASSERT_NE(link.WorldInertiaMatrix(*ecm), std::nullopt);
  ASSERT_NE(link.WorldInertialPose(*ecm), std::nullopt);
  ASSERT_NE(link.WorldPose(*ecm), std::nullopt);

  // The cylinder has a radius of 1m, length of 2m, and density of 1240 kg/m³.
  // Volume: πr²h = 2π ≈ 6.283
  // Mass: ρV = (1240.0) * 2π ≈ 7791.1497
  // Ix = Iy : 1/12 * m(3r² + h²)  = m/12 * (3 + 4) ≈ 4544.83
  // Iz : ½mr² ≈ 3895.57
  gz::math::Inertiald meshInertial;
  meshInertial.SetMassMatrix(gz::math::MassMatrix3d(
      7791.1497,
      gz::math::Vector3d(4544.83, 4544.83, 3895.57),
      gz::math::Vector3d::Zero
    ));
    meshInertial.SetPose(gz::math::Pose3d::Zero);

  // Check the Inertia Matrix within a larger tolerance since we are
  // comparing a mesh cylinder made of convex hulls with an ideal cylinder.
  // For values more closer to the ideal, a higher number convex decomposition
  // parameters would be required in the mesh sdf.
  double ixxyyzzTol = meshInertial.MassMatrix().DiagonalMoments().Max() * 0.1;
  gz::math::Vector3d actualIxxyyzz(link.WorldInertiaMatrix(*ecm).value()(0, 0),
                                   link.WorldInertiaMatrix(*ecm).value()(1, 1),
                                   link.WorldInertiaMatrix(*ecm).value()(2, 2));
  gz::math::Vector3d actualIxyxzyz(link.WorldInertiaMatrix(*ecm).value()(0, 1),
                                   link.WorldInertiaMatrix(*ecm).value()(0, 2),
                                   link.WorldInertiaMatrix(*ecm).value()(1, 2));
  EXPECT_TRUE(actualIxxyyzz.Equal(meshInertial.MassMatrix().DiagonalMoments(),
              ixxyyzzTol));
  EXPECT_TRUE(actualIxyxzyz.Equal(
              meshInertial.MassMatrix().OffDiagonalMoments(), 3.5));
  // Check the Inertial Pose
  EXPECT_TRUE(link.WorldInertialPose(*ecm).value().Equal(
              worldPose(linkEntity, *ecm) * gz::math::Pose3d::Zero, 1e-2));
}

// Tests are disabled on Windows
// See https://github.com/gazebosim/gz-sim/issues/2801
TEST(MeshInertiaCalculationTest,
  GZ_UTILS_TEST_DISABLED_ON_WIN32(
  CylinderColladaOptimizedMeshInertiaCalculation))
{
  std::string sdfFilePath = common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds", "mesh_inertia_calculation.sdf");
  loadSdfAndTest(sdfFilePath, cylinderColladaOptimizedMeshInertiaCalculation,
                 false);
}

TEST(MeshInertiaCalculationTest,
  GZ_UTILS_TEST_DISABLED_ON_WIN32(
  CylinderColladaOptimizedMeshInertiaCalculationSdfStr))
{
  std::string sdfFilePath = common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds", "mesh_inertia_calculation.sdf");
  loadSdfAndTest(sdfFilePath, cylinderColladaOptimizedMeshInertiaCalculation,
                 true);
}

//////////////////////////////////////////////////
TEST(MeshInertiaCalculationTest,
    GZ_UTILS_TEST_DISABLED_ON_WIN32(CreateMeshWithAutoInertia))
{
  const auto modelDir = common::joinPaths(
      PROJECT_SOURCE_PATH, "test", "worlds", "models", "cylinder_dae");
  const auto modelPath = common::joinPaths(modelDir, "model.sdf");
  const auto modelSdf = test::readFileContents(modelPath);
  ASSERT_TRUE(modelSdf.has_value());
  // The string case has no file path, so meshes/cylinder.dae is resolved
  // through GZ_SIM_RESOURCE_PATH.
  common::setenv("GZ_SIM_RESOURCE_PATH", modelDir);
  common::setenv("GZ_SIM_SYSTEM_PLUGIN_PATH",
      common::joinPaths(PROJECT_BINARY_PATH, "lib"));

  ServerConfig config;
  config.SetSdfString(TestWorldSansPhysics::World());
  Server server(config);
  ASSERT_TRUE(server.Run(true, 1, false));

  // Compare the mesh with a solid cylinder of the same density and dimensions.
  math::MassMatrix3d expected;
  ASSERT_TRUE(expected.SetFromCylinderZ(math::Material(1240.0), 2.0, 1.0));

  transport::Node node;
  auto spawn = [&](const msgs::EntityFactory &_req)
  {
    msgs::Boolean res;
    bool result{false};
    EXPECT_TRUE(
        node.Request("/world/default/create", _req, 5000, res, result));
    EXPECT_TRUE(result);
    EXPECT_TRUE(res.data());
    EXPECT_TRUE(server.Run(true, 1, false));
  };

  for (bool fromString : {true, false})
  {
    msgs::EntityFactory req;
    req.set_name(fromString ? "from_string" : "from_file");
    SCOPED_TRACE(req.name());
    if (fromString)
      req.set_sdf(*modelSdf);
    else
      req.set_sdf_filename(modelPath);
    spawn(req);

    auto ecm = server.EcmScope();
    ASSERT_TRUE(ecm.Valid());
    Model model(ecm->EntityByComponents(
        components::Model(), components::Name(req.name())));
    ASSERT_TRUE(model.Valid(*ecm));
    const auto *inertial = ecm->Component<components::Inertial>(
        model.LinkByName(*ecm, "cylinder_dae"));
    ASSERT_NE(nullptr, inertial);
    EXPECT_NEAR(expected.Mass(), inertial->Data().MassMatrix().Mass(), 0.01);
    EXPECT_TRUE(inertial->Data().Moi().Equal(expected.Moi(), 0.01));
  }

  // A mesh whose inertia can't be computed spawns with the default inertial.
  msgs::EntityFactory req;
  req.set_name("missing_mesh");
  auto missingMeshSdf = *modelSdf;
  const std::string meshUri = "meshes/cylinder.dae";
  for (auto pos = missingMeshSdf.find(meshUri); pos != std::string::npos;
       pos = missingMeshSdf.find(meshUri, pos))
  {
    missingMeshSdf.replace(pos, meshUri.size(), "meshes/missing.dae");
  }
  req.set_sdf(missingMeshSdf);
  spawn(req);

  auto ecm = server.EcmScope();
  ASSERT_TRUE(ecm.Valid());
  Model missingMeshModel(ecm->EntityByComponents(
      components::Model(), components::Name("missing_mesh")));
  ASSERT_TRUE(missingMeshModel.Valid(*ecm));
  const auto *missingMeshInertial = ecm->Component<components::Inertial>(
      missingMeshModel.LinkByName(*ecm, "cylinder_dae"));
  ASSERT_NE(nullptr, missingMeshInertial);
  EXPECT_DOUBLE_EQ(1.0, missingMeshInertial->Data().MassMatrix().Mass());
  EXPECT_EQ(math::Matrix3d::Identity, missingMeshInertial->Data().Moi());
}
