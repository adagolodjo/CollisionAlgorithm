#include <CollisionAlgorithm/operations/TimeOfImpact.h>
#include <CollisionAlgorithm/toolbox/TimeOfImpact.h>

#include <algorithm>
#include <set>

namespace sofa::collisionalgorithm::Operations::TimeOfImpact {

namespace {

using toolbox_vec = toolbox::ccd::Vec3;

Result convert(const toolbox::ccd::TimeOfImpactResult& r) {
    Result res;
    res.hit = r.hit;
    res.t = r.t;
    return res;
}

// A point or an edge (given by its element and the displacements of its vertices) against a triangle.
Result movingAgainstTriangle(const BaseElement::SPtr& moving, const std::vector<type::Vec3>& dMoving,
                             const std::vector<type::Vec3>& dSurface, double minDistance, double relativeTolerance,
                             const TriangleElement::SPtr& surface) {
    Result unsupported;
    unsupported.supported = false;
    if (surface == nullptr || dSurface.size() != 3) return unsupported;

    const std::array<toolbox_vec, 3> tri = {surface->getP0()->getPosition(), surface->getP1()->getPosition(),
                                            surface->getP2()->getPosition()};
    const std::array<toolbox_vec, 3> dtri = {dSurface[0], dSurface[1], dSurface[2]};

    if (auto edge = std::dynamic_pointer_cast<EdgeElement>(moving)) {
        if (dMoving.size() != 2) return unsupported;
        const std::array<toolbox_vec, 2> e = {edge->getP0()->getPosition(), edge->getP1()->getPosition()};
        const std::array<toolbox_vec, 2> de = {dMoving[0], dMoving[1]};
        return convert(toolbox::ccd::edgeTriangle(e, de, tri, dtri, minDistance, relativeTolerance));
    }
    if (auto point = std::dynamic_pointer_cast<PointElement>(moving)) {
        if (dMoving.size() != 1) return unsupported;
        return convert(toolbox::ccd::pointTriangle(point->getP0()->getPosition(), dMoving[0], tri, dtri, minDistance,
                                                   relativeTolerance));
    }
    return unsupported;
}

}  // namespace

FirstImpact findFirstImpact(const BaseElement::SPtr& moving, const std::vector<type::Vec3>& displacementMoving,
                            BaseGeometry* surface, double minDistance, double relativeTolerance) {
    FirstImpact best;
    if (moving == nullptr || surface == nullptr) {
        best.supported = false;
        return best;
    }
    // vertices of the moving element
    std::vector<type::Vec3> start;
    if (auto edge = std::dynamic_pointer_cast<EdgeElement>(moving)) {
        start = {edge->getP0()->getPosition(), edge->getP1()->getPosition()};
    } else if (auto point = std::dynamic_pointer_cast<PointElement>(moving)) {
        start = {point->getP0()->getPosition()};
    }
    if (start.empty() || start.size() != displacementMoving.size()) {
        best.supported = false;
        return best;
    }

    // box swept over the step, inflated by the separation
    type::Vec3 lo = start[0], hi = start[0];
    for (unsigned i = 0; i < start.size(); i++)
        for (const type::Vec3& p : {start[i], type::Vec3(start[i] + displacementMoving[i])})
            for (int a = 0; a < 3; a++) {
                lo[a] = std::min(lo[a], p[a]);
                hi[a] = std::max(hi[a], p[a]);
            }
    for (int a = 0; a < 3; a++) {
        lo[a] -= minDistance;
        hi[a] += minDistance;
    }

    std::set<BaseElement::SPtr> candidates;
    if (BaseGeometry::BroadPhase* bp = surface->getBroadPhase()) {
        const type::Vec3i nbox = bp->getNbox();
        type::Vec3i c0 = bp->getBoxCoord(lo), c1 = bp->getBoxCoord(hi);
        for (int a = 0; a < 3; a++) {
            c0[a] = std::max(0, std::min(nbox[a] - 1, c0[a]));
            c1[a] = std::max(0, std::min(nbox[a] - 1, c1[a]));
        }
        for (int i = c0[0]; i <= c1[0]; i++)
            for (int j = c0[1]; j <= c1[1]; j++)
                for (int k = c0[2]; k <= c1[2]; k++) {
                    const auto& cell = bp->getElementSet(i, j, k);
                    candidates.insert(cell.begin(), cell.end());
                }
    } else {
        for (auto it = surface->begin(); !it->end(); it++) candidates.insert(it->element());
    }
    best.candidates = static_cast<unsigned>(candidates.size());

    const std::vector<type::Vec3> still(3, type::Vec3(0, 0, 0));
    for (const BaseElement::SPtr& e : candidates) {
        if (e == nullptr) continue;
        auto op = Operation::get(e);
        const Result r = op(moving, displacementMoving, still, minDistance, relativeTolerance, e);
        if (!r.supported) continue;
        if (r.hit && (!best.hit || r.t < best.t)) {
            best.hit = true;
            best.t = r.t;
            best.surface = e;
        }
    }
    return best;
}

FirstImpact findFirstImpactPolyline(const std::vector<type::Vec3>& points, const std::vector<type::Vec3>& displacements,
                                    BaseGeometry* surface, double minDistance, double relativeTolerance) {
    FirstImpact best;
    if (surface == nullptr || points.empty() || points.size() != displacements.size()) {
        best.supported = false;
        return best;
    }
    type::Vec3 lo = points[0], hi = points[0];
    for (unsigned i = 0; i < points.size(); i++)
        for (const type::Vec3& p : {points[i], type::Vec3(points[i] + displacements[i])})
            for (int a = 0; a < 3; a++) {
                lo[a] = std::min(lo[a], p[a]);
                hi[a] = std::max(hi[a], p[a]);
            }
    for (int a = 0; a < 3; a++) {
        lo[a] -= minDistance;
        hi[a] += minDistance;
    }
    std::set<BaseElement::SPtr> candidates;
    if (BaseGeometry::BroadPhase* bp = surface->getBroadPhase()) {
        const type::Vec3i nbox = bp->getNbox();
        type::Vec3i c0 = bp->getBoxCoord(lo), c1 = bp->getBoxCoord(hi);
        for (int a = 0; a < 3; a++) {
            c0[a] = std::max(0, std::min(nbox[a] - 1, c0[a]));
            c1[a] = std::max(0, std::min(nbox[a] - 1, c1[a]));
        }
        for (int i = c0[0]; i <= c1[0]; i++)
            for (int j = c0[1]; j <= c1[1]; j++)
                for (int k = c0[2]; k <= c1[2]; k++) {
                    const auto& cell = bp->getElementSet(i, j, k);
                    candidates.insert(cell.begin(), cell.end());
                }
    } else {
        for (auto it = surface->begin(); !it->end(); it++) candidates.insert(it->element());
    }
    best.candidates = static_cast<unsigned>(candidates.size());

    std::vector<toolbox_vec> pts(points.begin(), points.end()), dps(displacements.begin(), displacements.end());
    const std::array<toolbox_vec, 3> still = {toolbox_vec(0, 0, 0), toolbox_vec(0, 0, 0), toolbox_vec(0, 0, 0)};
    for (const BaseElement::SPtr& e : candidates) {
        auto tri = std::dynamic_pointer_cast<TriangleElement>(e);
        if (tri == nullptr) continue;
        const std::array<toolbox_vec, 3> v = {tri->getP0()->getPosition(), tri->getP1()->getPosition(),
                                              tri->getP2()->getPosition()};
        const auto r = toolbox::ccd::polylineTriangle(pts, dps, v, still, minDistance, relativeTolerance);
        if (r.hit && (!best.hit || r.t < best.t)) {
            best.hit = true;
            best.t = r.t;
            best.surface = e;
        }
    }
    return best;
}

int register_TimeOfImpact_Triangle = Operation::register_func<TriangleElement>(&movingAgainstTriangle);

}  // namespace sofa::collisionalgorithm::Operations::TimeOfImpact
