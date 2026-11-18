#include <CollisionAlgorithm/algorithm/ClosestProximityAlgorithm.h>
#include <CollisionAlgorithm/toolbox/DistanceDerivatives.h>
#include <gtest/gtest.h>
#include <sofa/core/ExecParams.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/testing/BaseSimulationTest.h>

#include <cmath>
#include <sstream>
#include <string>
#include <vector>

// Derivatives of the distance of a pair of proximities (step 1.3): Vec3 points, Rigid3d frames and Hermite curves.
// The barycentric coordinates are frozen: the proximities read the states, so the distance is a plain function of the
// degrees of freedom, and finite differences of that function are the reference.

using sofa::collisionalgorithm::BaseProximity;
using sofa::collisionalgorithm::ClosestProximityAlgorithm;
using sofa::collisionalgorithm::computeDistanceDerivatives;
using sofa::collisionalgorithm::DistanceDerivatives;
using sofa::collisionalgorithm::DofKey;
using sofa::simulation::Node;
using sofa::simulation::SceneLoaderXML;
using sofa::testing::BaseSimulationTest;
using sofa::type::Vec3;

namespace {

typedef std::vector<double> Coords;  // one point (3 values) or one frame (x y z qx qy qz qw)

std::string toString(const std::vector<Coords>& points) {
    std::stringstream s;
    s.precision(17);
    for (const auto& p : points) {
        for (double v : p) s << v << " ";
        s << " ";
    }
    return s.str();
}

// Rod of two edges above the triangle (0 0 0)(10 0 0)(0 10 0) of the plane z = 0
std::string makeScene(const std::string& rodTemplate, const std::string& geometry, const std::string& rodPosition,
                      const std::string& centres) {
    std::stringstream scene;
    scene << "<Node name='root'>"
          << "<Node name='rod'>"
          << "<EdgeSetTopologyContainer name='topology' position='" << centres << "' edges='0 1  1 2'/>"
          << "<MechanicalObject name='state' template='" << rodTemplate << "' position='" << rodPosition << "'/>"
          << "<" << geometry << " name='geometry' mstate='@state' topology='@topology'/>"
          << "</Node>"
          << "<Node name='surface'>"
          << "<TriangleSetTopologyContainer name='topology' position='0 0 0  10 0 0  0 10 0' triangles='0 1 2'/>"
          << "<MechanicalObject name='state' template='Vec3d' position='0 0 0  10 0 0  0 10 0'/>"
          << "<TriangleGeometry name='geometry' mstate='@state' topology='@topology'/>"
          << "</Node>"
          << "<ClosestProximityAlgorithm name='algorithm' from='@rod/geometry' dest='@surface/geometry'/>"
          << "</Node>";
    return scene.str();
}

enum class Kind { Points, Frames, Hermite };

}  // namespace

class DistanceDerivativesTest : public BaseSimulationTest {
public:
    Node::SPtr root;
    ClosestProximityAlgorithm* algorithm = nullptr;
    Kind kind = Kind::Points;
    std::vector<Coords> rod;
    std::vector<Coords> surface{{0, 0, 0}, {10, 0, 0}, {0, 10, 0}};
    BaseProximity::SPtr from, dest;

    void doSetUp() override {
        this->loadPlugins(
            {"Sofa.Component.StateContainer", "Sofa.Component.Topology.Container.Dynamic", "CollisionAlgorithm"});
    }

    void doTearDown() override {
        if (root) sofa::simulation::node::unload(root);
        root.reset();
    }

    void load(Kind k) {
        kind = k;
        Coords a{2, 2, 3}, b{3.2, 2.4, 1.5}, c{4.3, 3.1, 2.6};
        if (k == Kind::Hermite) {
            // level frames whose tangents point down, up, down: each curve dips between its ends, so the closest point
            // is inside the curve (a closest point at an end would not depend on the orientations)
            a = {2, 2, 3};
            b = {4, 2.4, 3};
            c = {6, 3, 3};
        }
        const std::string centres = toString({a, b, c});
        std::string scene;
        if (k == Kind::Points) {
            rod = {a, b, c};
            scene = makeScene("Vec3d", "EdgeGeometry", toString(rod), centres);
        } else {
            if (k == Kind::Frames) {
                // frames tilted by different angles about different axes (unit quaternions)
                rod = {{2, 2, 3, 0.1, 0.2, 0.05, 0.9726}, {3.2, 2.4, 1.5, -0.2, 0.1, 0.3, 0.9274},
                       {4.3, 3.1, 2.6, 0.05, -0.15, 0.2, 0.9655}};
            } else {
                // rotations of +0.8, -0.8, +0.8 rad about y
                const double s = std::sin(0.4), co = std::cos(0.4);
                rod = {{a[0], a[1], a[2], 0, s, 0, co}, {b[0], b[1], b[2], 0, -s, 0, co}, {c[0], c[1], c[2], 0, s, 0, co}};
            }
            for (auto& f : rod) {
                const double n = std::sqrt(f[3] * f[3] + f[4] * f[4] + f[5] * f[5] + f[6] * f[6]);
                for (int i = 3; i < 7; i++) f[i] /= n;
            }
            scene = makeScene("Rigid3d", k == Kind::Frames ? "EdgeGeometry" : "HermiteEdgeGeometry", toString(rod),
                              centres);
        }
        root = SceneLoaderXML::loadFromMemory("testscene", scene.c_str());
        ASSERT_NE(root, nullptr);
        root->init(sofa::core::execparams::defaultInstance());
        algorithm = dynamic_cast<ClosestProximityAlgorithm*>(root->getObject("algorithm"));
        ASSERT_NE(algorithm, nullptr);
        algorithm->doDetection();
        const auto& output = algorithm->d_output.getValue();
        ASSERT_GE(output.size(), 1u);
        from = output[0].first;
        dest = output[0].second;
    }

    sofa::core::behavior::BaseMechanicalState* state(const char* node) {
        return dynamic_cast<sofa::core::behavior::BaseMechanicalState*>(root->getChild(node)->getObject("state"));
    }

    void write(const char* node, const std::vector<Coords>& points) {
        auto* data = root->getChild(node)->getObject("state")->findData("position");
        ASSERT_NE(data, nullptr);
        ASSERT_TRUE(data->read(toString(points)));
    }

    /// Moves the degree of freedom `c` of the point/frame of `key`: 0-2 translation, 3-5 rotation of a frame
    /// (world-frame rotation vector, as in the Jacobian rows)
    void move(const DofKey& key, unsigned c, double delta) {
        if (key.state == state("rod")) {
            auto p = rod;
            Coords& f = p[key.index];
            if (c < 3) {
                f[c] += delta;
            } else {
                const double w[3] = {c == 3 ? delta : 0.0, c == 4 ? delta : 0.0, c == 5 ? delta : 0.0};
                const double qv[3] = {f[3], f[4], f[5]}, qw = f[6];
                // q' = q + 0.5 * (w, 0) * q, renormalised
                const double dv[3] = {qw * w[0] + (w[1] * qv[2] - w[2] * qv[1]), qw * w[1] + (w[2] * qv[0] - w[0] * qv[2]),
                                      qw * w[2] + (w[0] * qv[1] - w[1] * qv[0])};
                const double dw = -(w[0] * qv[0] + w[1] * qv[1] + w[2] * qv[2]);
                double nq[4] = {qv[0] + 0.5 * dv[0], qv[1] + 0.5 * dv[1], qv[2] + 0.5 * dv[2], qw + 0.5 * dw};
                const double n = std::sqrt(nq[0] * nq[0] + nq[1] * nq[1] + nq[2] * nq[2] + nq[3] * nq[3]);
                for (int i = 0; i < 4; i++) f[3 + i] = nq[i] / n;
            }
            write("rod", p);
        } else {
            auto p = surface;
            p[key.index][c] += delta;
            write("surface", p);
        }
    }

    void restore() {
        write("rod", rod);
        write("surface", surface);
    }

    double liveDistance() const {
        return (from->getPosition() - dest->getPosition()).norm();
    }

    /// Degrees of freedom whose derivative is tested: the 6 of a frame, the 3 of a point
    unsigned dofs(const DofKey& key) const {
        return (key.state == const_cast<DistanceDerivativesTest*>(this)->state("rod") && kind != Kind::Points) ? 6u : 3u;
    }

    void checkGradient(double tolerance) {
        DistanceDerivatives dd;
        ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd));
        const double h = 1e-6;
        double largest = 0.0;
        for (const auto& entry : dd.gradient) {
            for (unsigned c = 0; c < dofs(entry.first); c++) {
                move(entry.first, c, +h);
                const double dp = liveDistance();
                move(entry.first, c, -h);
                const double dm = liveDistance();
                restore();
                const double fd = (dp - dm) / (2 * h);
                largest = std::max(largest, std::fabs(entry.second[c]));
                EXPECT_NEAR(entry.second[c], fd, tolerance) << "point " << entry.first.index << " dof " << c;
            }
        }
        EXPECT_GT(largest, 1e-3);  // the test is not vacuous
    }

    /// Hessian blocks of the translations (the frozen Hessian has no second derivative of the position itself)
    /// `skipCurvedBlocks`: leave out the blocks between two frames of a Hermite rod. The position of a Hermite point is
    /// not linear in the frame centres (the tangents scale with the length of the edge), so those blocks are the
    /// Gauss-Newton part only; every block that involves a surface point is exact.
    void checkTranslationHessian(double tolerance, bool skipCurvedBlocks = false) {
        DistanceDerivatives dd;
        ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd, true));
        ASSERT_FALSE(dd.hessian.empty());
        const double h = 1e-5;
        for (const auto& kb : dd.gradient) {
            for (unsigned q = 0; q < 3; q++) {
                DistanceDerivatives plus, minus;
                move(kb.first, q, +h);
                ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, plus));
                move(kb.first, q, -h);
                ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, minus));
                restore();
                for (const auto& ka : dd.gradient) {
                    if (skipCurvedBlocks && ka.first.state == state("rod") && kb.first.state == state("rod")) continue;
                    for (unsigned p = 0; p < 3; p++) {
                        const double fd = (plus.gradient[ka.first][p] - minus.gradient[ka.first][p]) / (2 * h);
                        const double an = dd.hessian[std::make_pair(ka.first, kb.first)][p * 6 + q];
                        EXPECT_NEAR(an, fd, tolerance)
                            << "block (" << (ka.first.state == state("rod") ? "rod " : "surface ") << ka.first.index
                            << ", " << (kb.first.state == state("rod") ? "rod " : "surface ") << kb.first.index << ") "
                            << p << q;
                    }
                }
            }
        }
    }
};

// ---- Vec3 points ----

TEST_F(DistanceDerivativesTest, PointsDistanceAndNormal) {
    load(Kind::Points);
    DistanceDerivatives dd;
    ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd));
    EXPECT_NEAR(dd.distance, liveDistance(), 1e-12);
    EXPECT_NEAR(dd.normal.norm(), 1.0, 1e-12);
    EXPECT_FALSE(dd.gradient.empty());
}

TEST_F(DistanceDerivativesTest, PointsGradientMatchesFiniteDifferences) {
    load(Kind::Points);
    checkGradient(1e-8);
}

TEST_F(DistanceDerivativesTest, PointsGradientIsInvariantByTranslation) {
    load(Kind::Points);
    DistanceDerivatives dd;
    ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd));
    double sum[3] = {0, 0, 0};
    for (const auto& entry : dd.gradient)
        for (unsigned c = 0; c < 3; c++) sum[c] += entry.second[c];
    for (unsigned c = 0; c < 3; c++) EXPECT_NEAR(sum[c], 0.0, 1e-12);
}

TEST_F(DistanceDerivativesTest, PointsHessianMatchesFiniteDifferencesOfTheGradient) {
    load(Kind::Points);
    checkTranslationHessian(1e-7);
}

TEST_F(DistanceDerivativesTest, PointsHessianIsSymmetricAndPositiveSemiDefinite) {
    load(Kind::Points);
    DistanceDerivatives dd;
    ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd, true));
    std::vector<DofKey> keys;
    for (const auto& entry : dd.gradient) keys.push_back(entry.first);
    const unsigned n = 3 * static_cast<unsigned>(keys.size());
    std::vector<double> H(n * n, 0.0);
    for (unsigned a = 0; a < keys.size(); a++)
        for (unsigned b = 0; b < keys.size(); b++)
            for (unsigned p = 0; p < 3; p++)
                for (unsigned q = 0; q < 3; q++)
                    H[(3 * a + p) * n + (3 * b + q)] = dd.hessian[std::make_pair(keys[a], keys[b])][p * 6 + q];
    for (unsigned i = 0; i < n; i++)
        for (unsigned j = 0; j < n; j++) EXPECT_NEAR(H[i * n + j], H[j * n + i], 1e-12);
    unsigned seed = 12345;
    auto rnd = [&]() {
        seed = seed * 1664525u + 1013904223u;
        return (seed >> 8) / double(1 << 24) - 0.5;
    };
    for (int trial = 0; trial < 200; trial++) {
        std::vector<double> x(n);
        for (auto& v : x) v = rnd();
        double q = 0;
        for (unsigned i = 0; i < n; i++)
            for (unsigned j = 0; j < n; j++) q += x[i] * H[i * n + j] * x[j];
        EXPECT_GE(q, -1e-12);
    }
}

// the gradient is exact for the distance of the pairs that detection recomputes (the closest points move)
TEST_F(DistanceDerivativesTest, PointsGradientMatchesTheDistanceOfRedetectedPairs) {
    load(Kind::Points);
    DistanceDerivatives dd;
    ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd));
    auto redetected = [&]() {
        algorithm->doDetection();
        const auto& output = algorithm->d_output.getValue();
        return output.size() ? (output[0].first->getPosition() - output[0].second->getPosition()).norm() : -1.0;
    };
    const double h = 1e-6;
    for (const auto& entry : dd.gradient) {
        for (unsigned c = 0; c < 3; c++) {
            move(entry.first, c, +h);
            const double dp = redetected();
            move(entry.first, c, -h);
            const double dm = redetected();
            restore();
            EXPECT_NEAR(entry.second[c], (dp - dm) / (2 * h), 1e-6) << "point " << entry.first.index << " comp " << c;
        }
    }
}

TEST_F(DistanceDerivativesTest, CoincidentProximitiesAreNotDifferentiable) {
    load(Kind::Points);
    DistanceDerivatives dd;
    EXPECT_FALSE(computeDistanceDerivatives(*from, *from, dd));
    EXPECT_NEAR(dd.distance, 0.0, 1e-15);
}

// ---- Rigid3d frames (EdgeGeometry on frames: the points are the frame centres, no torque) ----

TEST_F(DistanceDerivativesTest, FramesGradientMatchesFiniteDifferences) {
    load(Kind::Frames);
    checkGradient(1e-8);
}

TEST_F(DistanceDerivativesTest, FramesHessianTranslationsMatchFiniteDifferences) {
    load(Kind::Frames);
    checkTranslationHessian(1e-7);
}

// ---- Hermite curves (position depends on the orientation of the frames: torque rows) ----

TEST_F(DistanceDerivativesTest, HermiteGradientMatchesFiniteDifferencesIncludingTorques) {
    load(Kind::Hermite);
    DistanceDerivatives dd;
    ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd));
    double torque = 0.0;
    for (const auto& entry : dd.gradient)
        for (unsigned c = 3; c < 6; c++) torque = std::max(torque, std::fabs(entry.second[c]));
    EXPECT_GT(torque, 1e-6) << "the curve must depend on the orientations for this test to mean anything";
    checkGradient(1e-7);
}

// Blocks that involve a surface point are exact; the blocks between two frames miss the curvature of the Hermite
// position (Gauss-Newton part only), see checkTranslationHessian.
TEST_F(DistanceDerivativesTest, HermiteHessianBlocksWithTheSurfaceMatchFiniteDifferences) {
    load(Kind::Hermite);
    checkTranslationHessian(1e-6, true);
}
