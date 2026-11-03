#include <CollisionAlgorithm/algorithm/ClosestProximityAlgorithm.h>
#include <CollisionAlgorithm/geometry/HermiteEdgeGeometry.h>
#include <CollisionAlgorithm/toolbox/HermiteEdgeToolBox.h>
#include <gtest/gtest.h>
#include <sofa/core/ExecParams.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/testing/BaseSimulationTest.h>

#include <cmath>
#include <random>
#include <sstream>

using namespace sofa::collisionalgorithm;
using sofa::collisionalgorithm::toolbox::HermiteEdgeToolBox;
using sofa::simulation::Node;
using sofa::simulation::SceneLoaderXML;
using sofa::testing::BaseSimulationTest;
using sofa::type::Quatd;
using sofa::type::Vec3;
using Frames = HermiteEdgeToolBox::Frames;
using RigidDeriv = sofa::defaulttype::Rigid3dTypes::Deriv;

namespace {

Frames makeFrames(const Vec3& c0, const Quatd& q0, const Vec3& c1, const Quatd& q1, double scale = 1.0) {
    Frames f;
    f.c0 = c0;
    f.c1 = c1;
    f.e0 = q0.rotate(Vec3(1, 0, 0));
    f.e1 = q1.rotate(Vec3(1, 0, 0));
    f.length = (c1 - c0).norm();
    f.u = (c1 - c0) / f.length;
    f.scale = scale;
    return f;
}

// A bent pair of frames: the second one is turned by 50 degrees about Z and lifted
// rotation by the angle |w| about the axis w, as a quaternion (the world-frame rotation of a Rigid3 Deriv)
Quatd rotation(const Vec3& w) {
    const double angle = w.norm();
    if (angle < 1e-300) return Quatd(0, 0, 0, 1);
    const Vec3 axis = w / angle;
    const double s = std::sin(0.5 * angle);
    return Quatd(axis[0] * s, axis[1] * s, axis[2] * s, std::cos(0.5 * angle));
}

Frames bentFrames() {
    return makeFrames(Vec3(0, 0, 0), Quatd::fromEuler(0, 0, 0.1), Vec3(8, 3, 1), Quatd::fromEuler(0.2, 0.3, 0.9));
}

}  // namespace

TEST(HermiteEdgeToolBoxTest, StraightFramesGiveAStraightSegment) {
    const Frames f = makeFrames(Vec3(0, 0, 0), Quatd(0, 0, 0, 1), Vec3(10, 0, 0), Quatd(0, 0, 0, 1));
    for (double t : {0.0, 0.25, 0.5, 0.8, 1.0}) {
        const Vec3 p = HermiteEdgeToolBox::position(f, t);
        EXPECT_NEAR(p[0], 10.0 * t, 1e-12);
        EXPECT_NEAR(p[1], 0.0, 1e-12);
        EXPECT_NEAR(p[2], 0.0, 1e-12);
        EXPECT_NEAR(HermiteEdgeToolBox::derivative(f, t)[0], 10.0, 1e-12);
    }
    // closest point of a point beside the segment
    EXPECT_NEAR(HermiteEdgeToolBox::closestParameter(f, Vec3(3, 2, 0)), 0.3, 1e-9);
    EXPECT_NEAR(HermiteEdgeToolBox::closestParameter(f, Vec3(-4, 2, 0)), 0.0, 1e-12);
    EXPECT_NEAR(HermiteEdgeToolBox::closestParameter(f, Vec3(14, 2, 0)), 1.0, 1e-12);
}

TEST(HermiteEdgeToolBoxTest, CurveGoesThroughTheFramesAndLeavesAlongTheirAxis) {
    const Frames f = bentFrames();
    EXPECT_NEAR((HermiteEdgeToolBox::position(f, 0.0) - f.c0).norm(), 0.0, 1e-12);
    EXPECT_NEAR((HermiteEdgeToolBox::position(f, 1.0) - f.c1).norm(), 0.0, 1e-12);
    const Vec3 d0 = HermiteEdgeToolBox::derivative(f, 0.0), d1 = HermiteEdgeToolBox::derivative(f, 1.0);
    EXPECT_NEAR((d0.normalized() - f.e0).norm(), 0.0, 1e-12);
    EXPECT_NEAR((d1.normalized() - f.e1).norm(), 0.0, 1e-12);
    EXPECT_NEAR(d0.norm(), f.length, 1e-12);
}

TEST(HermiteEdgeToolBoxTest, DerivativesAreConsistentWithFiniteDifferences) {
    const Frames f = bentFrames();
    const double h = 1e-6;
    for (double t : {0.1, 0.5, 0.9}) {
        const Vec3 d = (HermiteEdgeToolBox::position(f, t + h) - HermiteEdgeToolBox::position(f, t - h)) / (2 * h);
        EXPECT_NEAR((d - HermiteEdgeToolBox::derivative(f, t)).norm(), 0.0, 1e-6);
        const Vec3 dd = (HermiteEdgeToolBox::derivative(f, t + h) - HermiteEdgeToolBox::derivative(f, t - h)) / (2 * h);
        EXPECT_NEAR((dd - HermiteEdgeToolBox::secondDerivative(f, t)).norm(), 0.0, 1e-5);
    }
}

TEST(HermiteEdgeToolBoxTest, ClosestParameterMatchesAnExhaustiveSearch) {
    const Frames f = bentFrames();
    std::mt19937 gen(7);
    std::uniform_real_distribution<double> dist(-6.0, 14.0);
    for (int n = 0; n < 200; n++) {
        const Vec3 P(dist(gen), dist(gen) - 4.0, dist(gen) - 4.0);
        const double t = HermiteEdgeToolBox::closestParameter(f, P);
        double best = 1e30;
        for (int i = 0; i <= 20000; i++)
            best = std::min(best, (HermiteEdgeToolBox::position(f, i / 20000.0) - P).norm());
        EXPECT_LE(t, 1.0);
        EXPECT_GE(t, 0.0);
        EXPECT_NEAR((HermiteEdgeToolBox::position(f, t) - P).norm(), best, 1e-4) << "P=" << P;
    }
}

TEST(HermiteEdgeToolBoxTest, JacobianMatchesFiniteDifferences) {
    // the displacement of C(t) along n for a small motion of the frames (centres, and rotations about the world axes)
    // must be the dot product of the Jacobian rows with that motion
    const Vec3 c0(0, 0, 0), c1(8, 3, 1);
    const Quatd q0 = Quatd::fromEuler(0, 0, 0.1), q1 = Quatd::fromEuler(0.2, 0.3, 0.9);
    const Vec3 n = Vec3(0.3, -0.5, 0.8).normalized();
    const double t = 0.37, h = 1e-6;

    RigidDeriv row0, row1;
    HermiteEdgeToolBox::jacobian(makeFrames(c0, q0, c1, q1), t, n, 1.0, row0, row1);

    auto along = [&](const Vec3& dc0, const Vec3& w0, const Vec3& dc1, const Vec3& w1, double eps) {
        const Quatd r0 = rotation(w0 * eps) * q0;
        const Quatd r1 = rotation(w1 * eps) * q1;
        return dot(n, HermiteEdgeToolBox::position(makeFrames(c0 + dc0 * eps, r0, c1 + dc1 * eps, r1), t));
    };
    const Vec3 zero(0, 0, 0);
    for (int k = 0; k < 3; k++) {
        Vec3 axis(0, 0, 0);
        axis[k] = 1;
        auto central = [&](auto&& move) { return (move(h) - move(-h)) / (2 * h); };
        EXPECT_NEAR(central([&](double e) { return along(axis, zero, zero, zero, e); }), row0.getVCenter()[k], 1e-6)
            << "dc0 " << k;
        EXPECT_NEAR(central([&](double e) { return along(zero, zero, axis, zero, e); }), row1.getVCenter()[k], 1e-6)
            << "dc1 " << k;
        EXPECT_NEAR(central([&](double e) { return along(zero, axis, zero, zero, e); }), row0.getVOrientation()[k],
                    1e-6)
            << "w0 " << k;
        EXPECT_NEAR(central([&](double e) { return along(zero, zero, zero, axis, e); }), row1.getVOrientation()[k],
                    1e-6)
            << "w1 " << k;
    }
}

TEST(HermiteEdgeToolBoxTest, VelocityMatchesFiniteDifferences) {
    const Vec3 c0(0, 0, 0), c1(8, 3, 1);
    const Quatd q0 = Quatd::fromEuler(0, 0, 0.1), q1 = Quatd::fromEuler(0.2, 0.3, 0.9);
    const double t = 0.6, h = 1e-6;
    const RigidDeriv v0(Vec3(0.3, -0.2, 0.5), Vec3(0.1, 0.4, -0.3)), v1(Vec3(-0.6, 0.1, 0.2), Vec3(0.2, -0.1, 0.5));

    auto moved = [&](double eps) {
        const Quatd r0 = rotation(v0.getVOrientation() * eps) * q0;
        const Quatd r1 = rotation(v1.getVOrientation() * eps) * q1;
        return HermiteEdgeToolBox::position(makeFrames(c0 + v0.getVCenter() * eps, r0, c1 + v1.getVCenter() * eps, r1),
                                            t);
    };
    const Vec3 fd = (moved(h) - moved(-h)) / (2 * h);
    const Vec3 v = HermiteEdgeToolBox::velocity(makeFrames(c0, q0, c1, q1), t, v0, v1);
    EXPECT_NEAR((fd - v).norm(), 0.0, 1e-6);
}

namespace {

// Three Rigid3d frames along a bent line; their edges as Hermite curves, a plane z = 0 below as a triangle surface
std::string makeScene(const std::string& options) {
    std::stringstream scene;
    scene
        << "<Node name='root'><Node name='rod'>"
        << "<EdgeSetTopologyContainer name='topology' position='0 0 3  8 0 3  16 4 3' edges='0 1  1 2'/>"
        << "<MechanicalObject name='state' template='Rigid3d' position='0 0 3 0 0 0.19866933 0.98006658  "
           "8 0 3 0 0 0.19866933 0.98006658  16 4 3 0 0 0.47942554 0.87758256'/>"
        << "<HermiteEdgeGeometry name='geometry' mstate='@state' topology='@topology'/>"
        << "</Node><Node name='surface'>"
        << "<TriangleSetTopologyContainer name='topology' position='-10 -10 0  30 -10 0  -10 20 0' triangles='0 1 2'/>"
        << "<MechanicalObject name='state' template='Vec3d' position='-10 -10 0  30 -10 0  -10 20 0'/>"
        << "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/></Node>"
        << "<ClosestProximityAlgorithm name='algorithm' from='@rod/geometry' dest='@surface/geometry' " << options
        << "/>"
        << "</Node>";
    return scene.str();
}

}  // namespace

class HermiteEdgeGeometryTest : public BaseSimulationTest {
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

    ClosestProximityAlgorithm* load(const std::string& scene) {
        root = SceneLoaderXML::loadFromMemory("testscene", scene.c_str());
        if (!root) return nullptr;
        root->init(sofa::core::execparams::defaultInstance());
        return dynamic_cast<ClosestProximityAlgorithm*>(root->getObject("algorithm"));
    }
};

TEST_F(HermiteEdgeGeometryTest, OneCurvePerEdgeAndOnePairEach) {
    auto* algorithm = load(makeScene("distance='50'"));
    ASSERT_NE(algorithm, nullptr);
    auto* geometry = dynamic_cast<HermiteEdgeGeometry<sofa::defaulttype::Rigid3dTypes>*>(
        root->getChild("rod")->getObject("geometry"));
    ASSERT_NE(geometry, nullptr);
    EXPECT_EQ(geometry->hermiteElements().size(), 2u);

    algorithm->doDetection();
    const auto& output = algorithm->d_output.getValue();
    ASSERT_EQ(output.size(), 2u);

    // each pair is at the closest approach of its curve to the plane z = 0: the point of the curve with the smallest z
    for (unsigned e = 0; e < 2; e++) {
        const auto& hermite = geometry->hermiteElements()[e];
        const Frames f = hermite->frames();
        double best = 1e30;
        for (int i = 0; i <= 20000; i++) best = std::min(best, HermiteEdgeToolBox::position(f, i / 20000.0)[2]);
        EXPECT_NEAR(output[e].first->getPosition()[2], best, 1e-5) << "curve " << e;
        EXPECT_NEAR(output[e].second->getPosition()[2], 0.0, 1e-9);
    }
}

TEST_F(HermiteEdgeGeometryTest, PointElementsAreTheFrameCentres) {
    ASSERT_NE(load(makeScene("")), nullptr);
    auto* geometry = dynamic_cast<HermiteEdgeGeometry<sofa::defaulttype::Rigid3dTypes>*>(
        root->getChild("rod")->getObject("geometry"));
    ASSERT_NE(geometry, nullptr);
    ASSERT_EQ(geometry->getSize(), 3u);
    EXPECT_NEAR((geometry->getPosition(1) - Vec3(8, 0, 3)).norm(), 0.0, 1e-12);
    EXPECT_NEAR((geometry->getPosition(2) - Vec3(16, 4, 3)).norm(), 0.0, 1e-12);
}

TEST_F(HermiteEdgeGeometryTest, EdgeOutsideTheStateBuildsNothing) {
    EXPECT_MSG_EMIT(Error);  // the geometry says what is wrong
    std::string scene = makeScene("");
    const std::string bad = "edges='0 1  1 2'";
    scene.replace(scene.find(bad), bad.size(), "edges='0 1  1 7'");
    ASSERT_NE(load(scene), nullptr);
    auto* geometry = dynamic_cast<HermiteEdgeGeometry<sofa::defaulttype::Rigid3dTypes>*>(
        root->getChild("rod")->getObject("geometry"));
    ASSERT_NE(geometry, nullptr);
    EXPECT_EQ(geometry->hermiteElements().size(), 0u);
}

TEST_F(HermiteEdgeGeometryTest, CurvedCurveContactIsNotMissedByTheMidpointPrefilter) {
    // The two frames are close (chord half-length 1) but the curve leaves them along +Y with long tangents, so it
    // bulges far from the chord midpoint. A surface is placed only under the bulge: the midpoint is far from it, but
    // the curve touches it.
    std::stringstream scene;
    scene << "<Node name='root'><Node name='rod'>"
          << "<EdgeSetTopologyContainer name='topology' position='-1 0 10  1 0 10' edges='0 1'/>"
          << "<MechanicalObject name='state' template='Rigid3d' position='-1 0 10 0 0 0.70710678 0.70710678  "
             "1 0 10 0 0 0.70710678 0.70710678'/>"
          << "<HermiteEdgeGeometry name='geometry' mstate='@state' topology='@topology' tangentScale='100'/>"
          << "</Node><Node name='surface'>"
          << "<TriangleSetTopologyContainer name='topology' position='-10 10 9.5  10 10 9.5  -10 20 9.5  10 20 9.5' "
             "triangles='0 1 2  1 3 2'/>"
          << "<MechanicalObject name='state' template='Vec3d' position='-10 10 9.5  10 10 9.5  -10 20 9.5  10 20 9.5'/>"
          << "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/>"
          << "<AABBBroadPhase name='broadphase' geometry='@geometry' isStatic='true' method='2' nbox='3 3 1'/>"
          << "</Node>"
          << "<ClosestProximityAlgorithm name='algorithm' from='@rod/geometry' dest='@surface/geometry' distance='1'/>"
          << "<DistanceFilter name='filter' algo='@algorithm' distance='1'/>"
          << "</Node>";

    auto* algorithm = load(scene.str());
    ASSERT_NE(algorithm, nullptr);
    algorithm->doDetection();

    const auto& output = algorithm->d_output.getValue();
    ASSERT_EQ(output.size(), 1u);
    EXPECT_NEAR(output[0].first->getPosition()[2], 10.0, 1e-9);
    EXPECT_NEAR(output[0].second->getPosition()[2], 9.5, 1e-9);
}
