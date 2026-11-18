#pragma once

#include <CollisionAlgorithm/BaseProximity.h>
#include <CollisionAlgorithm/config.h>
#include <sofa/core/behavior/BaseMechanicalState.h>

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

/// Identifies one point (or frame) of a mechanical state
struct DofKey {
    const sofa::core::behavior::BaseMechanicalState* state = nullptr;
    unsigned index = 0;

    bool operator<(const DofKey& o) const {
        return (state != o.state) ? (std::less<const void*>()(state, o.state)) : (index < o.index);
    }
    bool operator==(const DofKey& o) const {
        return state == o.state && index == o.index;
    }
};

/// Derivative with respect to one point: 3 values (x, y, z), or 6 for a frame (force, then torque)
typedef std::array<double, 6> DofBlock;

/// Collects the rows that proximities would write in the constraint matrix
class SOFA_COLLISIONALGORITHM_API JacobianSink {
public:
    /// The sink of the current thread, nullptr when proximities write in the constraint matrix as usual
    static JacobianSink* current();

    /// Installs a sink for the lifetime of the object
    class Scope {
    public:
        explicit Scope(JacobianSink& sink);
        ~Scope();
        Scope(const Scope&) = delete;
        Scope& operator=(const Scope&) = delete;

    private:
        JacobianSink* m_previous;
    };

    /// Adds `n` values to the block (state, index) of a row
    void add(unsigned row, const sofa::core::behavior::BaseMechanicalState* state, unsigned index, const double* values,
             unsigned n) {
        if (row >= rows.size()) rows.resize(row + 1);
        DofBlock& block = rows[row][DofKey{state, index}];
        for (unsigned i = 0; i < n && i < block.size(); i++) block[i] += values[i];
    }

    std::vector<std::map<DofKey, DofBlock> > rows;
};

typedef std::map<DofKey, DofBlock> SparseGradient;
typedef std::array<double, 36> DofBlock66;  ///< row-major 6x6 (only the 3x3 upper-left block is used for a point)
typedef std::map<std::pair<DofKey, DofKey>, DofBlock66> SparseHessian;

struct DistanceDerivatives {
    double distance = 0.0;
    sofa::type::Vec3 normal;  ///< unit vector from the destination proximity to the origin proximity
    SparseGradient gradient;  ///< d(distance)/dx
    SparseHessian hessian;    ///< d2(distance)/dx2 with frozen barycentric coordinates (only if requested)
};

/*!
 * Distance of the pair (from, dest), its gradient and, if requested, its Hessian.
 * Returns false (and leaves `out` partly filled) when the two proximities coincide: the distance is not differentiable.
 */
inline bool computeDistanceDerivatives(const BaseProximity& from, const BaseProximity& dest, DistanceDerivatives& out,
                                       bool withHessian = false, double minDistance = 1e-12) {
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
    }
    return true;
}

}  // namespace sofa::collisionalgorithm
