#include <CollisionAlgorithm/BaseGeometry.h>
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

    void load(Kind k, const std::vector<Coords>& custom = {}) {
        kind = k;
        Coords a{2, 2, 3}, b{3.2, 2.4, 1.5}, c{4.3, 3.1, 2.6};
        if (custom.size() == 3) {
            a = custom[0];
            b = custom[1];
            c = custom[2];
        }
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
                rod = {{a[0], a[1], a[2], 0.1, 0.2, 0.05, 0.9726},
                       {b[0], b[1], b[2], -0.2, 0.1, 0.3, 0.9274},
                       {c[0], c[1], c[2], 0.05, -0.15, 0.2, 0.9655}};
            } else {
                // rotations of +0.8, -0.8, +0.8 rad about y
                const double s = std::sin(0.4), co = std::cos(0.4);
                rod = {
                    {a[0], a[1], a[2], 0, s, 0, co}, {b[0], b[1], b[2], 0, -s, 0, co}, {c[0], c[1], c[2], 0, s, 0, co}};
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
        // the geometries refresh their element data (triangle planes, broad phase) at the start of a step
        auto* geometry =
            dynamic_cast<sofa::collisionalgorithm::BaseGeometry*>(root->getChild(node)->getObject("geometry"));
        ASSERT_NE(geometry, nullptr);
        geometry->prepareDetection();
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
                const double dv[3] = {qw * w[0] + (w[1] * qv[2] - w[2] * qv[1]),
                                      qw * w[1] + (w[2] * qv[0] - w[0] * qv[2]),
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
        return (key.state == const_cast<DistanceDerivativesTest*>(this)->state("rod") && kind != Kind::Points) ? 6u
                                                                                                               : 3u;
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

    void checkGradientOfRedetectedPairs() {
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
                EXPECT_NEAR(entry.second[c], (dp - dm) / (2 * h), 1e-6)
                    << (entry.first.state == state("rod") ? "rod " : "surface ") << entry.first.index << " comp " << c;
            }
        }
    }

    /// Hessian with the projection term against finite differences of the gradient of the RE-DETECTED pair
    /// (the closest points follow the motion), translations only
    void checkFullHessian(double tolerance, bool expectDifferentFromFrozen = true) {
        DistanceDerivatives dd, frozen;
        ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd, true, true));
        ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, frozen, true, false));
        ASSERT_TRUE(dd.projectionTermApplied);
        ASSERT_FALSE(frozen.projectionTermApplied);

        auto redetectedGradient = [&](DistanceDerivatives& g) {
            algorithm->doDetection();
            const auto& output = algorithm->d_output.getValue();
            ASSERT_GE(output.size(), 1u);
            ASSERT_TRUE(computeDistanceDerivatives(*output[0].first, *output[0].second, g));
        };

        const double h = 1e-5;
        double largestDifference = 0.0, largestEntry = 0.0;
        for (const auto& kb : dd.gradient) {
            for (unsigned q = 0; q < 3; q++) {
                DistanceDerivatives plus, minus;
                move(kb.first, q, +h);
                redetectedGradient(plus);
                move(kb.first, q, -h);
                redetectedGradient(minus);
                restore();
                for (const auto& ka : dd.gradient) {
                    for (unsigned p = 0; p < 3; p++) {
                        const double fd = (plus.gradient[ka.first][p] - minus.gradient[ka.first][p]) / (2 * h);
                        const auto key = std::make_pair(ka.first, kb.first);
                        const double an = dd.hessian[key][p * 6 + q];
                        EXPECT_NEAR(an, fd, tolerance)
                            << "block (" << (ka.first.state == state("rod") ? "rod " : "surface ") << ka.first.index
                            << ", " << (kb.first.state == state("rod") ? "rod " : "surface ") << kb.first.index << ") "
                            << p << q;
                        largestDifference = std::max(largestDifference, std::fabs(an - frozen.hessian[key][p * 6 + q]));
                        largestEntry = std::max(largestEntry, std::fabs(an));
                    }
                }
            }
        }
        EXPECT_GT(largestEntry, 1e-4);  // the test is not vacuous
        if (expectDifferentFromFrozen) EXPECT_GT(largestDifference, 1e-3) << "the projection term should matter here";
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
    checkGradientOfRedetectedPairs();
}

// same when the rod point is inside an edge (a corner of the triangle is the closest point of the surface)
TEST_F(DistanceDerivativesTest, GradientMatchesRedetectedPairsWithAPointInsideAnEdge) {
    load(Kind::Points, {{12, -1, 2}, {12.5, -1.5, 1}, {13, -1, 2.2}});
    checkGradientOfRedetectedPairs();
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

// ---- Hessian with the projection term (closest points follow the motion) ----

// the rod vertex above the interior of the triangle: the distance is the distance to the plane
TEST_F(DistanceDerivativesTest, FullHessianInsideTheTriangle) {
    load(Kind::Points);
    checkFullHessian(1e-6);
}

// beyond the hypotenuse: the closest point of the triangle is on an edge (one free parameter)
TEST_F(DistanceDerivativesTest, FullHessianOnATriangleEdge) {
    load(Kind::Points, {{6, 6, 2}, {7.5, 6.5, 1.2}, {8.5, 7.5, 2.5}});
    checkFullHessian(1e-6);
}

// beyond a corner, the rod vertex nearest to it: both proximities sit on vertices (no free parameter), so the
// frozen Hessian is the exact one
TEST_F(DistanceDerivativesTest, FullHessianBetweenTwoVertices) {
    load(Kind::Points, {{12, -1, 3}, {11, -0.5, 1}, {11.5, -1, 3}});
    checkFullHessian(1e-6, false);
}

// A rod point INSIDE an edge facing a corner of the triangle: the point of the edge is a free parameter (the pair that
// detection returns is only close to the optimum, so the pair is built here at the exact optimum, and the reference is
// the gradient of the distance with the optimum recomputed, written out for this configuration)
TEST_F(DistanceDerivativesTest, FullHessianWithAFreePointInsideAnEdge) {
    using sofa::collisionalgorithm::EdgeProximity;
    using sofa::collisionalgorithm::TriangleProximity;
    load(Kind::Points, {{12, -1, 2}, {12.5, -1.5, 1}, {13, -1, 2.2}});
    auto& detectedEdge = static_cast<EdgeProximity&>(*from);
    auto& detectedTriangle = static_cast<TriangleProximity&>(*dest);

    auto dotp = [](const Vec3& u, const Vec3& v) { return u[0] * v[0] + u[1] * v[1] + u[2] * v[2]; };
    auto optimum = [&](const Vec3& p, const Vec3& q, const Vec3& c) {
        return std::max(0.0, std::min(1.0, dotp(c - p, q - p) / dotp(q - p, q - p)));
    };
    const Vec3 a0(rod[0][0], rod[0][1], rod[0][2]), b0(rod[1][0], rod[1][1], rod[1][2]);
    const Vec3 c0(surface[1][0], surface[1][1], surface[1][2]);
    const double s = optimum(a0, b0, c0);
    ASSERT_GT(s, 0.05);
    ASSERT_LT(s, 0.95);  // inside the edge
    auto exactFrom = EdgeProximity::create(detectedEdge.element(), 1 - s, s);
    auto exactDest = TriangleProximity::create(detectedTriangle.element(), 0, 1, 0);
    ASSERT_NEAR(exactDest->getPosition()[0], c0[0], 1e-12);  // the destination is the corner

    DistanceDerivatives dd;
    ASSERT_TRUE(computeDistanceDerivatives(*exactFrom, *exactDest, dd, true, true));
    ASSERT_TRUE(dd.projectionTermApplied);

    // reference: gradient of the distance with the point of the edge re-optimised, with respect to (a, b, corner)
    auto G = [&](const std::array<double, 9>& x) {
        const Vec3 a(x[0], x[1], x[2]), b(x[3], x[4], x[5]), c(x[6], x[7], x[8]);
        const double t = optimum(a, b, c);
        const Vec3 r = a + (b - a) * t - c;
        const Vec3 n = r / r.norm();
        std::array<double, 9> g;
        for (int i = 0; i < 3; i++) {
            g[i] = (1 - t) * n[i];
            g[3 + i] = t * n[i];
            g[6 + i] = -n[i];
        }
        return g;
    };
    const std::array<double, 9> x0 = {a0[0], a0[1], a0[2], b0[0], b0[1], b0[2], c0[0], c0[1], c0[2]};
    const DofKey keys[3] = {DofKey{state("rod"), 0}, DofKey{state("rod"), 1}, DofKey{state("surface"), 1}};
    const double h = 1e-5;
    double largestEntry = 0.0, largestFrozenGap = 0.0;
    DistanceDerivatives frozen;
    ASSERT_TRUE(computeDistanceDerivatives(*exactFrom, *exactDest, frozen, true, false));
    for (int j = 0; j < 9; j++) {
        auto xp = x0, xm = x0;
        xp[j] += h;
        xm[j] -= h;
        const auto gp = G(xp), gm = G(xm);
        for (int i = 0; i < 9; i++) {
            const double reference = (gp[i] - gm[i]) / (2 * h);
            const auto key = std::make_pair(keys[i / 3], keys[j / 3]);
            const double an = dd.hessian[key][(i % 3) * 6 + (j % 3)];
            EXPECT_NEAR(an, reference, 1e-6) << "entry " << i << "," << j;
            largestEntry = std::max(largestEntry, std::fabs(an));
            largestFrozenGap = std::max(largestFrozenGap, std::fabs(an - frozen.hessian[key][(i % 3) * 6 + (j % 3)]));
        }
    }
    EXPECT_GT(largestEntry, 1e-3);
    EXPECT_GT(largestFrozenGap, 1e-3) << "the projection term should matter here";
}

TEST_F(DistanceDerivativesTest, FullHessianOnRigidFrames) {
    load(Kind::Frames);
    checkFullHessian(1e-6);
}

// Hermite curves have free parameters this code does not know: the frozen Hessian is kept and the result says so
TEST_F(DistanceDerivativesTest, FullHessianIsNotAppliedToHermiteCurves) {
    load(Kind::Hermite);
    DistanceDerivatives dd, frozen;
    ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd, true, true));
    ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, frozen, true, false));
    EXPECT_FALSE(dd.projectionTermApplied);
    for (const auto& entry : frozen.hessian)
        for (unsigned i = 0; i < 36; i++) EXPECT_EQ(dd.hessian[entry.first][i], entry.second[i]);
}

// the full Hessian is the Hessian of a distance function: still symmetric
TEST_F(DistanceDerivativesTest, FullHessianIsSymmetric) {
    load(Kind::Points);
    DistanceDerivatives dd;
    ASSERT_TRUE(computeDistanceDerivatives(*from, *dest, dd, true, true));
    for (const auto& entry : dd.hessian) {
        const auto& transposed = dd.hessian[std::make_pair(entry.first.second, entry.first.first)];
        for (unsigned p = 0; p < 6; p++)
            for (unsigned q = 0; q < 6; q++) EXPECT_NEAR(entry.second[p * 6 + q], transposed[q * 6 + p], 1e-12);
    }
}
