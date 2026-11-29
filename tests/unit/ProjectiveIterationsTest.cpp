// Accuracy of the closest approach of an edge to a surface as a function of 'projectiveIterations'.
#include <CollisionAlgorithm/algorithm/ClosestProximityAlgorithm.h>
#include <CollisionAlgorithm/toolbox/TimeOfImpact.h>
#include <gtest/gtest.h>
#include <sofa/core/ExecParams.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/testing/BaseSimulationTest.h>

#include <sstream>

using sofa::collisionalgorithm::ClosestProximityAlgorithm;
using sofa::simulation::Node;
using sofa::simulation::SceneLoaderXML;
using sofa::testing::BaseSimulationTest;
namespace ccd = sofa::collisionalgorithm::toolbox::ccd;

namespace {
// One edge facing the corner (0,0,0) of a triangle: the closest approach is inside the edge, not at an end.
std::string makeScene(const std::string& rod, int iterations) {
    std::stringstream s;
    s << "<Node name='root'><Node name='rod'>"
      << "<EdgeSetTopologyContainer name='topology' position='" << rod << "' edges='0 1'/>"
      << "<MechanicalObject name='state' template='Vec3d' position='" << rod << "'/>"
      << "<EdgeGeometry name='geometry' mstate='@state' topology='@topology'/></Node>"
      << "<Node name='surface'><TriangleSetTopologyContainer name='topology' position='0 0 0  10 0 0  0 10 0' "
         "triangles='0 1 2'/>"
      << "<MechanicalObject name='state' template='Vec3d' position='0 0 0  10 0 0  0 10 0'/>"
      << "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/></Node>"
      << "<ClosestProximityAlgorithm name='algorithm' from='@rod/geometry' dest='@surface/geometry' projective='true' "
         "projectiveIterations='"
      << iterations << "' distance='20'/></Node>";
    return s.str();
}
}  // namespace

class ProjectiveIterationsTest : public BaseSimulationTest {
public:
    void doSetUp() override {
        loadPlugins(
            {"Sofa.Component.StateContainer", "Sofa.Component.Topology.Container.Dynamic", "CollisionAlgorithm"});
    }
};

TEST_F(ProjectiveIterationsTest, AccuracyOfTheEdgePoint) {
    const ccd::Vec3 e0(-3, -1, 1.5), e1(5, -3, 1.5);
    const ccd::Vec3 a(0, 0, 0), b(10, 0, 0), c(0, 10, 0);
    // reference: exact minimum of the distance along the edge by a dense scan then a fine one
    auto dist = [&](double t) { return ccd::pointTriangleDistance(e0 + (e1 - e0) * t, a, b, c); };
    double tBest = 0, dBest = 1e30;
    for (int i = 0; i <= 200000; i++) {
        const double t = i / 200000.0;
        if (dist(t) < dBest) {
            dBest = dist(t);
            tBest = t;
        }
    }
    std::printf("[ info ] exact optimum: t = %.6f, distance = %.9f\n", tBest, dBest);
    double previous = 1e30;
    for (int iterations : {0, 2, 4, 8, 16, 32}) {
        auto root = SceneLoaderXML::loadFromMemory("scene", makeScene("-3 -1 1.5  5 -3 1.5", iterations).c_str());
        ASSERT_NE(root, nullptr);
        root->init(sofa::core::execparams::defaultInstance());
        auto* algo = dynamic_cast<ClosestProximityAlgorithm*>(root->getObject("algorithm"));
        ASSERT_NE(algo, nullptr);
        // geometries refresh their broad phase at the start of a step
        root->getChild("surface")->getObject("geometry");
        algo->doDetection();
        const auto& out = algo->d_output.getValue();
        ASSERT_EQ(out.size(), 1u);
        const ccd::Vec3 p = out[0].first->getPosition();
        const double t = (p[0] - e0[0]) / (e1[0] - e0[0]);
        const double gap = dist(t) - dBest;
        std::printf("[ info ] projectiveIterations = %2d : t = %.6f (error %.2e), distance excess %.3e\n", iterations,
                    t, std::abs(t - tBest), gap);
        EXPECT_LE(gap, previous + 1e-12);  // refining never makes it worse
        previous = std::min(previous, gap);
        sofa::simulation::node::unload(root);
    }
}
