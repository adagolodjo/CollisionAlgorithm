#include <CollisionAlgorithm/algorithm/ClosestProximityAlgorithm.h>
#include <gtest/gtest.h>
#include <sofa/core/ExecParams.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/testing/BaseSimulationTest.h>

#include <sstream>
#include <string>

using sofa::collisionalgorithm::ClosestProximityAlgorithm;
using sofa::collisionalgorithm::PairMatcher;
using sofa::collisionalgorithm::ProximityKey;
using sofa::simulation::Node;
using sofa::simulation::SceneLoaderXML;
using sofa::testing::BaseSimulationTest;

namespace {

// A polyline rod (points given as "x y z  x y z ...") above a square made of two triangles in the plane z = 0
std::string makeScene(const std::string& rod, unsigned edges) {
    std::stringstream scene;
    scene << "<Node name='root'>"
          << "<Node name='rod'>"
          << "<EdgeSetTopologyContainer name='topology' position='" << rod << "' edges='";
    for (unsigned i = 0; i < edges; i++) scene << i << " " << i + 1 << "  ";
    scene << "'/>"
          << "<MechanicalObject name='state' template='Vec3d' position='" << rod << "'/>"
          << "<EdgeGeometry name='geometry' mstate='@state' topology='@topology'/>"
          << "</Node>"
          << "<Node name='surface'>"
          << "<TriangleSetTopologyContainer name='topology' position='0 0 0  10 0 0  0 10 0  10 10 0' "
             "triangles='0 1 2  1 3 2'/>"
          << "<MechanicalObject name='state' template='Vec3d' position='0 0 0  10 0 0  0 10 0  10 10 0'/>"
          << "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/>"
          << "</Node>"
          << "<ClosestProximityAlgorithm name='algorithm' from='@rod/geometry' dest='@surface/geometry' "
             "projective='false' matchPairs='true'/>"
          << "</Node>";
    return scene.str();
}

}  // namespace

class ProximityKeyTest : public BaseSimulationTest {
public:
    Node::SPtr root;
    ClosestProximityAlgorithm* algorithm = nullptr;

    void doSetUp() override {
        this->loadPlugins(
            {"Sofa.Component.StateContainer", "Sofa.Component.Topology.Container.Dynamic", "CollisionAlgorithm"});
    }

    void doTearDown() override {
        if (root) sofa::simulation::node::unload(root);
        root.reset();
    }

    void load(const std::string& rod, unsigned edges) {
        root = SceneLoaderXML::loadFromMemory("testscene", makeScene(rod, edges).c_str());
        ASSERT_NE(root, nullptr);
        root->init(sofa::core::execparams::defaultInstance());
        algorithm = dynamic_cast<ClosestProximityAlgorithm*>(root->getObject("algorithm"));
        ASSERT_NE(algorithm, nullptr);
    }

    void moveRod(const std::string& rod) {
        auto* rodNode = root->getChild("rod");
        ASSERT_NE(rodNode, nullptr);
        auto* state = rodNode->getObject("state");
        ASSERT_NE(state, nullptr);
        auto* data = state->findData("position");
        ASSERT_NE(data, nullptr);
        ASSERT_TRUE(data->read(rod));
    }
};

TEST_F(ProximityKeyTest, FirstDetectionMatchesNothing) {
    load("2 2 1  3 2 1  4 2 1", 2);
    algorithm->doDetection();
    const auto& matcher = algorithm->pairMatcher();
    EXPECT_EQ(matcher.count(), 2u);
    EXPECT_EQ(matcher.previousCount(), 0u);
    EXPECT_EQ(matcher.exactCount(), 0u);
    EXPECT_EQ(matcher.coarseCount(), 0u);
}

TEST_F(ProximityKeyTest, SameConfigurationTwiceMatchesEveryPair) {
    load("2 2 1  3 2 1  4 2 1", 2);
    algorithm->doDetection();
    algorithm->doDetection();
    const auto& matcher = algorithm->pairMatcher();
    EXPECT_EQ(matcher.count(), 2u);
    EXPECT_EQ(matcher.exactCount(), 2u);
    EXPECT_EQ(matcher.coarseCount(), 0u);
    for (unsigned i = 0; i < matcher.count(); i++) EXPECT_EQ(matcher.exactMatch(i), static_cast<int>(i));
    EXPECT_EQ(algorithm->d_numMatchedExact.getValue(), 2);
}

TEST_F(ProximityKeyTest, SmallMoveKeepsTheKeys) {
    load("2 2 1  3 2 1  4 2 1", 2);
    algorithm->doDetection();
    moveRod("2.1 2 0.9  3.1 2 0.9  4.1 2 0.9");  // 0.1 mm along the edge and down
    algorithm->doDetection();
    EXPECT_EQ(algorithm->pairMatcher().exactCount(), 2u);
}

TEST_F(ProximityKeyTest, MovingToTheOtherTriangleKeepsOnlyTheRodElement) {
    load("2 2 1  3 2 1", 1);
    algorithm->doDetection();
    moveRod("8 8 1  9 8 1");  // x + y > 10: the second triangle
    algorithm->doDetection();
    const auto& matcher = algorithm->pairMatcher();
    ASSERT_EQ(matcher.count(), 1u);
    EXPECT_EQ(matcher.exactCount(), 0u);
    EXPECT_EQ(matcher.coarseCount(), 1u);
    EXPECT_EQ(matcher.coarseMatch(0), 0);
}

TEST_F(ProximityKeyTest, AnEdgeThatEntersTheReachIsNew) {
    load("2 2 1  3 2 1  4 2 1  5 2 50", 3);  // the third edge climbs far from the surface...
    algorithm->doDetection();
    algorithm->d_distance.setValue(5.0);  // ...and is dropped by the distance limit
    algorithm->doDetection();
    const auto& matcher = algorithm->pairMatcher();
    EXPECT_LT(matcher.count(), 3u);
    EXPECT_EQ(matcher.exactCount(), matcher.count());  // the kept pairs are still the same ones
}

TEST_F(ProximityKeyTest, NullProximityGivesAnInvalidKey) {
    EXPECT_FALSE(ProximityKey::make(nullptr).valid());
}

// ---- mergeDuplicates (step 1.2) ----
namespace {

// A polyline rod of two edges (three points) above the triangle (0 0 0)(10 0 0)(0 10 0) of the plane z = 0
std::string makeMergeScene(const std::string& rod, const std::string& options) {
    std::stringstream scene;
    scene << "<Node name='root'>"
          << "<Node name='rod'>"
          << "<EdgeSetTopologyContainer name='topology' position='" << rod << "' edges='0 1  1 2'/>"
          << "<MechanicalObject name='state' template='Vec3d' position='" << rod << "'/>"
          << "<EdgeGeometry name='geometry' mstate='@state' topology='@topology'/>"
          << "</Node>"
          << "<Node name='surface'>"
          << "<TriangleSetTopologyContainer name='topology' position='0 0 0  10 0 0  0 10 0' triangles='0 1 2'/>"
          << "<MechanicalObject name='state' template='Vec3d' position='0 0 0  10 0 0  0 10 0'/>"
          << "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/>"
          << "</Node>"
          << "<ClosestProximityAlgorithm name='algorithm' from='@rod/geometry' dest='@surface/geometry' " << options
          << "/>"
          << "</Node>";
    return scene.str();
}

}  // namespace

class MergeDuplicatesTest : public BaseSimulationTest {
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

    ClosestProximityAlgorithm* load(const std::string& rod, const std::string& options) {
        root = SceneLoaderXML::loadFromMemory("testscene", makeMergeScene(rod, options).c_str());
        if (!root) return nullptr;
        root->init(sofa::core::execparams::defaultInstance());
        return dynamic_cast<ClosestProximityAlgorithm*>(root->getObject("algorithm"));
    }
};

// A V-shaped rod whose lowest point is the node shared by its two edges: both edges retain that node
static const char* kV = "1 1 3  3 1 0.5  5 1 3";

TEST_F(MergeDuplicatesTest, NoMergeByDefault) {
    auto* algorithm = load(kV, "");
    ASSERT_NE(algorithm, nullptr);
    algorithm->doDetection();
    EXPECT_EQ(algorithm->d_output.getValue().size(), 2u);
}

TEST_F(MergeDuplicatesTest, SharedNodeGivesOnePair) {
    auto* algorithm = load(kV, "mergeDuplicates='true'");
    ASSERT_NE(algorithm, nullptr);
    algorithm->doDetection();
    const auto& output = algorithm->d_output.getValue();
    ASSERT_EQ(output.size(), 1u);
    EXPECT_EQ(algorithm->d_numMerged.getValue(), 1);
    EXPECT_NEAR(output[0].first->getPosition()[0], 3.0, 1e-3);
    EXPECT_NEAR((output[0].first->getPosition() - output[0].second->getPosition()).norm(), 0.5, 1e-6);
}

TEST_F(MergeDuplicatesTest, DistinctContactsAreKept) {
    // two edges of a flat rod, at height 1, one after the other: their middles are 1 mm apart, far above the tolerance
    auto* algorithm = load("1 1 1  2 1 1  3 1 1", "projective='false' mergeDuplicates='true'");
    ASSERT_NE(algorithm, nullptr);
    algorithm->doDetection();
    EXPECT_EQ(algorithm->d_output.getValue().size(), 2u);
    EXPECT_EQ(algorithm->d_numMerged.getValue(), 0);
}

TEST_F(MergeDuplicatesTest, ToleranceDecidesWhatIsTheSamePoint) {
    // the contacts of DistinctContactsAreKept are 1 mm apart: a tolerance of 2 mm on both sides makes them the same
    // point
    auto* algorithm = load("1 1 1  2 1 1  3 1 1",
                           "projective='false' mergeDuplicates='true' mergeToleranceFrom='2' mergeToleranceDest='2'");
    ASSERT_NE(algorithm, nullptr);
    algorithm->doDetection();
    EXPECT_EQ(algorithm->d_output.getValue().size(), 1u);
    EXPECT_EQ(algorithm->d_numMerged.getValue(), 1);
}
