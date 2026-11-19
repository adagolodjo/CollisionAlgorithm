// The TimeOfImpact operation on elements of real geometries.
#include <CollisionAlgorithm/BaseGeometry.h>
#include <CollisionAlgorithm/operations/TimeOfImpact.h>
#include <gtest/gtest.h>
#include <sofa/core/ExecParams.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/testing/BaseSimulationTest.h>

using namespace sofa::collisionalgorithm;
using sofa::simulation::Node;
using sofa::simulation::SceneLoaderXML;
using sofa::testing::BaseSimulationTest;

namespace {
const char* kScene =
    "<Node name='root'>"
    "<Node name='rod'>"
    "<EdgeSetTopologyContainer name='topology' position='2 2 1  4 2 1  20 2 1' edges='0 1  1 2'/>"
    "<MechanicalObject name='state' template='Vec3d' position='2 2 1  4 2 1  20 2 1'/>"
    "<EdgeGeometry name='geometry' mstate='@state' topology='@topology'/></Node>"
    "<Node name='surface'>"
    "<TriangleSetTopologyContainer name='topology' position='0 0 0  10 0 0  0 10 0  10 10 0' triangles='0 1 2  1 3 2'/>"
    "<MechanicalObject name='state' template='Vec3d' position='0 0 0  10 0 0  0 10 0  10 10 0'/>"
    "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/></Node>"
    "</Node>";
}

class TimeOfImpactOperationTest : public BaseSimulationTest {
public:
    Node::SPtr root;
    std::vector<BaseElement::SPtr> edges, triangles;

    void doSetUp() override {
        loadPlugins({"Sofa.Component.StateContainer", "Sofa.Component.Topology.Container.Dynamic", "CollisionAlgorithm"});
        root = SceneLoaderXML::loadFromMemory("scene", kScene);
        ASSERT_NE(root, nullptr);
        root->init(sofa::core::execparams::defaultInstance());
        auto collect = [&](const char* node, std::vector<BaseElement::SPtr>& out) {
            auto* g = dynamic_cast<BaseGeometry*>(root->getChild(node)->getObject("geometry"));
            ASSERT_NE(g, nullptr);
            for (auto it = g->begin(); !it->end(); it++) out.push_back(it->element());
        };
        collect("rod", edges);
        collect("surface", triangles);
    }
    void doTearDown() override { if (root) sofa::simulation::node::unload(root); }

    Operations::TimeOfImpact::Result toi(const BaseElement::SPtr& e, std::vector<sofa::type::Vec3> de,
                                         const BaseElement::SPtr& t, std::vector<sofa::type::Vec3> dt, double minD = 0,
                                         double tol = 0.05) {
        return Operations::TimeOfImpact::Operation::get(t)(e, de, dt, minD, tol, t);
    }
};

TEST_F(TimeOfImpactOperationTest, EdgeFallingOnTheSurface) {
    ASSERT_EQ(edges.size(), 2u);
    ASSERT_EQ(triangles.size(), 2u);
    const sofa::type::Vec3 down(0, 0, -2), still(0, 0, 0);
    // edge 0 (above (2..4, 2)) crosses the plane at t = 0.5, over the first triangle
    const auto r = toi(edges[0], {down, down}, triangles[0], {still, still, still});
    EXPECT_TRUE(r.supported);
    EXPECT_TRUE(r.hit);
    EXPECT_LE(r.t, 0.5 + 1e-12);
    EXPECT_GE(r.t, 0.5 - 0.05 * 0.5 - 1e-12);
    // the second edge goes from x = 4 to x = 20, partly beyond the surface; it still hits the surface (x = 4..10)
    EXPECT_TRUE(toi(edges[1], {down, down}, triangles[1], {still, still, still}).hit ||
                toi(edges[1], {down, down}, triangles[0], {still, still, still}).hit);
}

TEST_F(TimeOfImpactOperationTest, MissingAndMovingSurface) {
    const sofa::type::Vec3 down(0, 0, -0.5), up(0, 0, 3), still(0, 0, 0);
    EXPECT_FALSE(toi(edges[0], {down, down}, triangles[0], {still, still, still}).hit);  // too short
    // the surface rises by 3 and meets the edge (at height 1) at t = 1/3 (relative speed 3.5 with the edge going down)
    const auto r = toi(edges[0], {down, down}, triangles[0], {up, up, up});
    EXPECT_TRUE(r.hit);
    EXPECT_LE(r.t, 1.0 / 3.5 + 1e-12);
}

TEST_F(TimeOfImpactOperationTest, WrongNumberOfDisplacementsIsReported) {
    const sofa::type::Vec3 still(0, 0, 0);
    EXPECT_FALSE(toi(edges[0], {still}, triangles[0], {still, still, still}).supported);
}

// Broad phase against exhaustive search on a bumpy grid surface.
#include <CollisionAlgorithm/proximity/FixedProximity.h>
#include <chrono>
#include <random>
#include <sstream>

namespace {
std::string gridScene(int n, int method) {
    std::stringstream pos, tri;
    for (int j = 0; j <= n; j++)
        for (int i = 0; i <= n; i++)
            pos << i << " " << j << " " << 0.4 * std::sin(0.7 * i) * std::cos(0.5 * j) << "  ";
    for (int j = 0; j < n; j++)
        for (int i = 0; i < n; i++) {
            const int a = j * (n + 1) + i, b = a + 1, c = a + (n + 1), d = c + 1;
            tri << a << " " << b << " " << c << "  " << b << " " << d << " " << c << "  ";
        }
    std::stringstream s;
    s << "<Node name='root'><Node name='surface'>"
      << "<TriangleSetTopologyContainer name='topology' position='" << pos.str() << "' triangles='" << tri.str() << "'/>"
      << "<MechanicalObject name='state' template='Vec3d' position='" << pos.str() << "'/>"
      << "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/>"
      << "<AABBBroadPhase name='broadPhase' geometry='@geometry' isStatic='true' method='" << method
      << "' nbox='8 8 2'/></Node></Node>";
    return s.str();
}
}  // namespace

class TimeOfImpactBroadPhaseTest : public BaseSimulationTest {
public:
    void doSetUp() override {
        loadPlugins({"Sofa.Component.StateContainer", "Sofa.Component.Topology.Container.Dynamic", "CollisionAlgorithm"});
    }
};

TEST_F(TimeOfImpactBroadPhaseTest, SweptBoxesGiveTheSameFirstImpactAsExhaustiveSearch) {
    const int n = 30;  // 1800 triangles
    for (int method : {0, 2}) {
        auto root = SceneLoaderXML::loadFromMemory("scene", gridScene(n, method).c_str());
        ASSERT_NE(root, nullptr);
        root->init(sofa::core::execparams::defaultInstance());
        auto* g = dynamic_cast<BaseGeometry*>(root->getChild("surface")->getObject("geometry"));
        ASSERT_NE(g, nullptr);
        ASSERT_NE(g->getBroadPhase(), nullptr);
        std::vector<BaseElement::SPtr> all;
        for (auto it = g->begin(); !it->end(); it++) all.push_back(it->element());

        std::mt19937 gen(7);
        auto u = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(gen); };
        int hits = 0, missed = 0, different = 0;
        double candidates = 0;
        const int N = 300;
        std::chrono::duration<double, std::milli> tBroad{0}, tAll{0};
        for (int s = 0; s < N; s++) {
            const sofa::type::Vec3 p(u(2, n - 2), u(2, n - 2), u(0.2, 1.5));
            const sofa::type::Vec3 q = p + sofa::type::Vec3(u(-1, 1), u(-1, 1), u(-0.3, 0.3));
            const sofa::type::Vec3 dp(u(-0.5, 0.5), u(-0.5, 0.5), u(-2.5, 0.2));
            const sofa::type::Vec3 dq(u(-0.5, 0.5), u(-0.5, 0.5), u(-2.5, 0.2));
            auto edge = EdgeElement::create(std::static_pointer_cast<BaseProximity>(std::make_shared<FixedProximity>(p)),
                                            std::static_pointer_cast<BaseProximity>(std::make_shared<FixedProximity>(q)));
            const std::vector<sofa::type::Vec3> d = {dp, dq};
            const double minD = (s % 2) ? 0.0 : 0.05;

            auto t0 = std::chrono::steady_clock::now();
            const auto fast = Operations::TimeOfImpact::findFirstImpact(edge, d, g, minD, 0.1);
            auto t1 = std::chrono::steady_clock::now();
            const std::vector<sofa::type::Vec3> still(3, sofa::type::Vec3(0, 0, 0));
            bool hit = false;
            double tBest = 1.0;
            for (const auto& e : all) {
                const auto r = Operations::TimeOfImpact::Operation::get(e)(edge, d, still, minD, 0.1, e);
                if (r.hit && (!hit || r.t < tBest)) { hit = true; tBest = r.t; }
            }
            auto t2 = std::chrono::steady_clock::now();
            tBroad += t1 - t0;
            tAll += t2 - t1;
            candidates += fast.candidates;
            if (hit) hits++;
            if (hit && !fast.hit) missed++;                                 // false negative of the broad phase
            else if (hit && std::abs(fast.t - tBest) > 1e-12) different++;  // other time
        }
        std::printf("[ info ] method %d: %d configurations, %d impacts, %d missed, %d with another time; %.0f candidates "
                    "of %zu elements on average; %.3f ms per query with the broad phase, %.3f ms exhaustive\n",
                    method, N, hits, missed, different, candidates / N, all.size(), tBroad.count() / N, tAll.count() / N);
        EXPECT_EQ(missed, 0);
        EXPECT_EQ(different, 0);
        EXPECT_GT(hits, 30);
        sofa::simulation::node::unload(root);
    }
}
