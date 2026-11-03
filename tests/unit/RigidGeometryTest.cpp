#include <CollisionAlgorithm/algorithm/ClosestProximityAlgorithm.h>
#include <CollisionAlgorithm/geometry/EdgeGeometry.h>
#include <gtest/gtest.h>
#include <sofa/core/ExecParams.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/testing/BaseSimulationTest.h>

#include <sstream>

using namespace sofa::collisionalgorithm;
using sofa::simulation::Node;
using sofa::simulation::SceneLoaderXML;
using sofa::testing::BaseSimulationTest;

class RigidGeometryTest : public BaseSimulationTest {
public:
    Node::SPtr root;

    void doSetUp() override {
        this->loadPlugins(
            {"Sofa.Component.StateContainer", "Sofa.Component.Topology.Container.Dynamic", "CollisionAlgorithm"});
    }

    void doTearDown() override {
        if (root) sofa::simulation::node::unload(root);
        root.reset();
    }

    Node::SPtr load(const std::string& scene) {
        root = SceneLoaderXML::loadFromMemory("testscene", scene.c_str());
        if (root) root->init(sofa::core::execparams::defaultInstance());
        return root;
    }
};

// A rod of two edges on Rigid3d frames: EdgeGeometry directly on the frames, no Vec3d state mapped from them
static std::string rodScene(const std::string& edges) {
    std::stringstream s;
    s << "<Node name='root'><Node name='rod'>"
      << "<EdgeSetTopologyContainer name='topology' position='0 0 2  4 0 2  8 0 2' edges='" << edges << "'/>"
      << "<MechanicalObject name='state' template='Rigid3d' position='0 0 2 0 0 0 1  4 0 2 0 0 0 1  8 0 2 0 0 0 1'/>"
      << "<EdgeGeometry name='geometry' mstate='@state' topology='@topology'/></Node>"
      << "<Node name='surface'>"
      << "<TriangleSetTopologyContainer name='topology' position='-10 -10 0  30 -10 0  -10 20 0' triangles='0 1 2'/>"
      << "<MechanicalObject name='state' template='Vec3d' position='-10 -10 0  30 -10 0  -10 20 0'/>"
      << "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/></Node>"
      << "<ClosestProximityAlgorithm name='algorithm' from='@rod/geometry' dest='@surface/geometry' "
         "distance='5'/></Node>";
    return s.str();
}

TEST_F(RigidGeometryTest, EdgeGeometryOnRigidFramesFindsTheSurface) {
    ASSERT_NE(load(rodScene("0 1  1 2")), nullptr);
    auto* algorithm = dynamic_cast<ClosestProximityAlgorithm*>(root->getObject("algorithm"));
    ASSERT_NE(algorithm, nullptr);
    algorithm->doDetection();

    const auto& output = algorithm->d_output.getValue();
    ASSERT_EQ(output.size(), 2u);
    for (const auto& pair : output) {
        EXPECT_NEAR(pair.first->getPosition()[2], 2.0, 1e-9);   // the rod is flat at z = 2
        EXPECT_NEAR(pair.second->getPosition()[2], 0.0, 1e-9);  // the closest point of the plane is straight below
    }
}

TEST_F(RigidGeometryTest, EdgeOutsideTheStateBuildsNoEdge) {
    EXPECT_MSG_EMIT(Error);                          // the geometry says what is wrong
    ASSERT_NE(load(rodScene("0 1  1 9")), nullptr);  // the second edge refers to a frame that does not exist
    auto* algorithm = dynamic_cast<ClosestProximityAlgorithm*>(root->getObject("algorithm"));
    ASSERT_NE(algorithm, nullptr);
    EXPECT_NO_THROW(algorithm->doDetection());
    EXPECT_EQ(algorithm->d_output.getValue().size(), 0u);
}

// Vec3d and Rigid3d geometries are both registered: a geometry made without template, whose `mstate` is a Vec3d state,
// must be a Vec3d one even when the parent node holds a Rigid3d state (it used to pick the Rigid3d template and crash
// at init).
TEST_F(RigidGeometryTest, TemplateFollowsTheNamedStateNotTheParent) {
    std::stringstream s;
    s << "<Node name='root'><Node name='frames'>"
      << "<MechanicalObject name='frames' template='Rigid3d' position='0 0 2 0 0 0 1  4 0 2 0 0 0 1'/>"
      << "<Node name='points'>"
      << "<EdgeSetTopologyContainer name='topology' position='0 0 2  4 0 2' edges='0 1'/>"
      << "<MechanicalObject name='state' template='Vec3d' position='0 0 2  4 0 2'/>"
      << "<EdgeGeometry name='geometry' mstate='@state' topology='@topology'/>"
      << "</Node></Node></Node>";
    ASSERT_NE(load(s.str()), nullptr);
    auto* geometry = root->getChild("frames")->getChild("points")->getObject("geometry");
    ASSERT_NE(geometry, nullptr);
    EXPECT_NE(dynamic_cast<EdgeGeometry<sofa::defaulttype::Vec3dTypes>*>(geometry), nullptr);
    EXPECT_EQ(dynamic_cast<EdgeGeometry<sofa::defaulttype::Rigid3dTypes>*>(geometry), nullptr);
}
