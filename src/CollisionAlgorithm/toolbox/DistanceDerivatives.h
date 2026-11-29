#pragma once

#include <CollisionAlgorithm/BaseProximity.h>
#include <CollisionAlgorithm/config.h>
#include <CollisionAlgorithm/proximity/EdgeProximity.h>
#include <CollisionAlgorithm/proximity/TriangleProximity.h>
#include <CollisionAlgorithm/toolbox/JacobianSink.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <utility>
#include <vector>

namespace sofa::collisionalgorithm {

/*!
 * First and second derivatives of the distance of a pair of proximities with respect to the degrees of freedom
 * (step 1.3 of the contact-methods plan).
 *
 * Every proximity already knows how to write its Jacobian rows (buildJacobianConstraint): edges, triangles, tetrahedra,
 * Hermite edges and multi-proximities all end in MechanicalProximity. Instead of writing a second derivative code for
 * each of them, a JacobianSink redirects what MechanicalProximity would write in the constraint matrix to a sparse
 * container; the derivatives of the distance are then composed from those rows.
 *
 * The barycentric coordinates of the proximities are FROZEN:
 *  - the gradient is exact, even when the closest points move on the elements (envelope theorem: the closest point
 *    minimises the distance, so its motion does not change the first derivative), as long as the closest points stay on
 *    the same part of their elements (interior, edge, vertex);
 *  - the Hessian is the Hessian of |p_from(x) - p_dest(x)| with frozen barycentric coordinates. It misses the coupling
 *    that comes from the motion of the closest points; it is exact when the proximities are fixed to their elements.
 */

typedef std::map<DofKey, DofBlock> SparseGradient;
typedef std::array<double, 36> DofBlock66;  ///< row-major 6x6 (only the 3x3 upper-left block is used for a point)
typedef std::map<std::pair<DofKey, DofKey>, DofBlock66> SparseHessian;

struct DistanceDerivatives {
    double distance = 0.0;
    sofa::type::Vec3 normal;             ///< unit vector from the destination proximity to the origin proximity
    SparseGradient gradient;             ///< d(distance)/dx
    SparseHessian hessian;               ///< d2(distance)/dx2 (only if requested), see the header comment
    bool projectionTermApplied = false;  ///< true when `hessian` includes the motion of the closest points
};

namespace detail {

/// The vertices of an Edge or Triangle proximity and its barycentric weights; empty for any other proximity
struct SideParameters {
    std::vector<BaseProximity::SPtr> vertices;
    std::vector<double> weights;
    bool supported = false;  ///< false: the proximity may have free parameters that this code does not know
};

inline SideParameters describeSide(const BaseProximity& proximity) {
    SideParameters side;
    // the accessors below only read, but are not const in the proximity classes
    BaseProximity& p = const_cast<BaseProximity&>(proximity);
    switch (proximity.getProximityType()) {
        case ProximityType::Mechanical:
        case ProximityType::Point:
        case ProximityType::Fixed:
            side.supported = true;  // attached to one point: no free parameter
            break;
        case ProximityType::Edge: {
            auto& e = static_cast<EdgeProximity&>(p);
            side.vertices = {e.element()->getP0(), e.element()->getP1()};
            side.weights = {e.f0(), e.f1()};
            side.supported = true;
            break;
        }
        case ProximityType::Triangle: {
            auto& tri = static_cast<TriangleProximity&>(p);
            side.vertices = {tri.element()->getP0(), tri.element()->getP1(), tri.element()->getP2()};
            side.weights = {tri.f0(), tri.f1(), tri.f2()};
            side.supported = true;
            break;
        }
        default:
            break;  // Hermite, tetrahedron, multi: parameters not handled
    }
    return side;
}

/// Directions (changes of the weights, summing to 0) that keep a proximity on the part of its element where it lies:
/// a weight at 0 is on the boundary and stays there
inline std::vector<std::vector<double> > freeDirections(const std::vector<double>& weights, double eps = 1e-9) {
    std::vector<unsigned> free;
    for (unsigned i = 0; i < weights.size(); i++)
        if (weights[i] > eps) free.push_back(i);
    std::vector<std::vector<double> > dirs;
    for (unsigned m = 1; m < free.size(); m++) {
        std::vector<double> d(weights.size(), 0.0);
        d[free[m]] = 1.0;
        d[free[0]] = -1.0;
        dirs.push_back(d);
    }
    return dirs;
}

/// Inverse of a small symmetric positive matrix (size <= 3) by Gauss-Jordan; false if (nearly) singular
inline bool invertSmall(std::vector<std::vector<double> > a, std::vector<std::vector<double> >& inv) {
    const unsigned n = static_cast<unsigned>(a.size());
    inv.assign(n, std::vector<double>(n, 0.0));
    double scale = 0.0;
    for (unsigned i = 0; i < n; i++) {
        inv[i][i] = 1.0;
        for (unsigned j = 0; j < n; j++) scale = std::max(scale, std::fabs(a[i][j]));
    }
    if (scale <= 0.0) return false;
    for (unsigned c = 0; c < n; c++) {
        unsigned pivot = c;
        for (unsigned r = c + 1; r < n; r++)
            if (std::fabs(a[r][c]) > std::fabs(a[pivot][c])) pivot = r;
        if (std::fabs(a[pivot][c]) < 1e-9 * scale) return false;
        std::swap(a[c], a[pivot]);
        std::swap(inv[c], inv[pivot]);
        const double d = a[c][c];
        for (unsigned j = 0; j < n; j++) {
            a[c][j] /= d;
            inv[c][j] /= d;
        }
        for (unsigned r = 0; r < n; r++) {
            if (r == c) continue;
            const double f = a[r][c];
            for (unsigned j = 0; j < n; j++) {
                a[r][j] -= f * a[c][j];
                inv[r][j] -= f * inv[c][j];
            }
        }
    }
    return true;
}

}  // namespace detail

/*!
 * Distance of the pair (from, dest), its gradient and, if requested, its Hessian.
 * Returns false (and leaves `out` partly filled) when the two proximities coincide: the distance is not differentiable.
 */
inline bool computeDistanceDerivatives(const BaseProximity& from, const BaseProximity& dest, DistanceDerivatives& out,
                                       bool withHessian = false, bool withProjectionTerm = false,
                                       double minDistance = 1e-12) {
    out = DistanceDerivatives();

    const sofa::type::Vec3 r = from.getPosition() - dest.getPosition();
    const double d = r.norm();
    out.distance = d;
    if (!(d > minDistance)) return false;
    const sofa::type::Vec3 n = r / d;
    out.normal = n;

    // Rows of the Jacobian of the relative position p_from - p_dest (x, y, z)
    const sofa::type::vector<sofa::type::Vec3> axes = {sofa::type::Vec3(1, 0, 0), sofa::type::Vec3(0, 1, 0),
                                                       sofa::type::Vec3(0, 0, 1)};
    JacobianSink sink;
    {
        JacobianSink::Scope scope(sink);
        from.buildJacobianConstraint(core::MultiMatrixDerivId(), axes, 1.0, 0);
        dest.buildJacobianConstraint(core::MultiMatrixDerivId(), axes, -1.0, 0);
    }
    sink.rows.resize(3);

    std::vector<DofKey> keys;
    for (const auto& row : sink.rows)
        for (const auto& entry : row) keys.push_back(entry.first);
    std::sort(keys.begin(), keys.end());
    keys.erase(std::unique(keys.begin(), keys.end()), keys.end());

    auto rowBlock = [&](unsigned i, const DofKey& k) -> const DofBlock* {
        auto it = sink.rows[i].find(k);
        return it == sink.rows[i].end() ? nullptr : &it->second;
    };

    // gradient: sum_i n_i * row_i
    for (const DofKey& k : keys) {
        DofBlock g{};
        for (unsigned i = 0; i < 3; i++)
            if (const DofBlock* b = rowBlock(i, k))
                for (unsigned c = 0; c < g.size(); c++) g[c] += n[i] * (*b)[c];
        out.gradient[k] = g;
    }

    if (withHessian) {
        // Hessian of |r| with respect to r: (I - n n^T) / d ; chain rule with the (frozen) Jacobian rows
        double A[3][3];
        for (unsigned i = 0; i < 3; i++)
            for (unsigned j = 0; j < 3; j++) A[i][j] = ((i == j ? 1.0 : 0.0) - n[i] * n[j]) / d;

        for (const DofKey& ka : keys) {
            for (const DofKey& kb : keys) {
                DofBlock66 H{};
                for (unsigned i = 0; i < 3; i++) {
                    const DofBlock* bi = rowBlock(i, ka);
                    if (!bi) continue;
                    for (unsigned j = 0; j < 3; j++) {
                        const DofBlock* bj = rowBlock(j, kb);
                        if (!bj) continue;
                        for (unsigned p = 0; p < 6; p++)
                            for (unsigned q = 0; q < 6; q++) H[p * 6 + q] += A[i][j] * (*bi)[p] * (*bj)[q];
                    }
                }
                out.hessian[std::make_pair(ka, kb)] = H;
            }
        }

        if (withProjectionTerm) {
            const detail::SideParameters sideFrom = detail::describeSide(from);
            const detail::SideParameters sideDest = detail::describeSide(dest);
            if (sideFrom.supported && sideDest.supported) {
                struct Direction {
                    const detail::SideParameters* side;
                    double sign;  // r = p_from - p_dest
                    std::vector<double> weights;
                };
                std::vector<Direction> params;
                for (const auto& w : detail::freeDirections(sideFrom.weights)) params.push_back({&sideFrom, +1.0, w});
                for (const auto& w : detail::freeDirections(sideDest.weights)) params.push_back({&sideDest, -1.0, w});
                const unsigned m = static_cast<unsigned>(params.size());

                if (m == 0) {
                    out.projectionTermApplied = true;  // nothing moves: the frozen Hessian is the exact one
                } else {
                    // r_s (3 values) and r_xs (3 rows over the DOF) of each free direction
                    std::vector<sofa::type::Vec3> rs(m);
                    std::vector<std::vector<std::map<DofKey, DofBlock> > > rxs(m);
                    for (unsigned k = 0; k < m; k++) {
                        const Direction& dir = params[k];
                        JacobianSink dirSink;
                        {
                            JacobianSink::Scope scope(dirSink);
                            for (unsigned v = 0; v < dir.weights.size(); v++) {
                                if (dir.weights[v] == 0.0) continue;
                                rs[k] += dir.side->vertices[v]->getPosition() * (dir.sign * dir.weights[v]);
                                dir.side->vertices[v]->buildJacobianConstraint(core::MultiMatrixDerivId(), axes,
                                                                               dir.sign * dir.weights[v], 0);
                            }
                        }
                        dirSink.rows.resize(3);
                        for (const auto& row : dirSink.rows)
                            for (const auto& entry : row) keys.push_back(entry.first);
                        rxs[k] = dirSink.rows;
                    }
                    std::sort(keys.begin(), keys.end());
                    keys.erase(std::unique(keys.begin(), keys.end()), keys.end());

                    auto applyA = [&](const sofa::type::Vec3& v) {
                        sofa::type::Vec3 r;
                        for (unsigned i = 0; i < 3; i++)
                            for (unsigned j = 0; j < 3; j++) r[i] += A[i][j] * v[j];
                        return r;
                    };
                    auto dirBlock = [&](unsigned k, unsigned i, const DofKey& key) -> const DofBlock* {
                        auto it = rxs[k][i].find(key);
                        return it == rxs[k][i].end() ? nullptr : &it->second;
                    };

                    std::vector<std::vector<double> > Fss(m, std::vector<double>(m, 0.0)), Binv;
                    std::vector<sofa::type::Vec3> Ars(m);
                    for (unsigned k = 0; k < m; k++) Ars[k] = applyA(rs[k]);
                    for (unsigned k = 0; k < m; k++)
                        for (unsigned l = 0; l < m; l++)
                            for (unsigned i = 0; i < 3; i++) Fss[k][l] += rs[k][i] * Ars[l][i];

                    if (detail::invertSmall(Fss, Binv)) {
                        // F_xs,k over the DOF: J^T A r_s,k + n . d(J)/ds_k
                        std::vector<std::map<DofKey, DofBlock> > u(m);
                        for (unsigned k = 0; k < m; k++) {
                            for (const DofKey& key : keys) {
                                DofBlock b{};
                                for (unsigned i = 0; i < 3; i++) {
                                    if (const DofBlock* ji = rowBlock(i, key))
                                        for (unsigned c = 0; c < 6; c++) b[c] += (*ji)[c] * Ars[k][i];
                                    if (const DofBlock* di = dirBlock(k, i, key))
                                        for (unsigned c = 0; c < 6; c++) b[c] += n[i] * (*di)[c];
                                }
                                u[k][key] = b;
                            }
                        }
                        for (const DofKey& ka : keys) {
                            for (const DofKey& kb : keys) {
                                DofBlock66& H = out.hessian[std::make_pair(ka, kb)];
                                for (unsigned k = 0; k < m; k++)
                                    for (unsigned l = 0; l < m; l++)
                                        for (unsigned p = 0; p < 6; p++)
                                            for (unsigned q = 0; q < 6; q++)
                                                H[p * 6 + q] -= Binv[k][l] * u[k][ka][p] * u[l][kb][q];
                            }
                        }
                        out.projectionTermApplied = true;
                    }
                }
            }
        }
    }
    return true;
}

}  // namespace sofa::collisionalgorithm
