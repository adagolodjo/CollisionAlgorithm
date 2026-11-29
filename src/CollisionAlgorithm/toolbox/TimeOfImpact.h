#pragma once

/**
 * Continuous collision detection (step 1.4 of the contact-methods plan).
 *
 * Time of impact of a point or an edge against a triangle, each vertex moving on a straight line over the step
 * (positions p(t) = p0 + t * dp, t in [0, 1]). The method is the additive conservative advancement of the C-IPC
 * paper (Li et al., 2021): the time is advanced by the largest step that cannot close the remaining gap, given an
 * upper bound of the relative speed. The bound makes the result conservative: the returned time is never later than
 * the first time at which the distance reaches the minimum separation (no false negative); it can be earlier, by a
 * gap of at most `relativeTolerance` times the initial gap.
 *
 * The functions only use positions, so that the same code serves points, edge ends and triangle vertices read from
 * any state. They are header-only and independent of SOFA.
 */

#include <sofa/type/Vec.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace sofa::collisionalgorithm::toolbox::ccd {

using Vec3 = sofa::type::Vec3d;

/// Closest point of the triangle (a, b, c) to p (Ericson, Real-Time Collision Detection, 5.1.5).
inline Vec3 closestPointOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 ab = b - a, ac = c - a, ap = p - a;
    const double d1 = ab * ap, d2 = ac * ap;
    if (d1 <= 0 && d2 <= 0) return a;
    const Vec3 bp = p - b;
    const double d3 = ab * bp, d4 = ac * bp;
    if (d3 >= 0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
    const Vec3 cp = p - c;
    const double d5 = ab * cp, d6 = ac * cp;
    if (d6 >= 0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    const double denom = 1.0 / (va + vb + vc);
    return a + ab * (vb * denom) + ac * (vc * denom);
}

inline double pointTriangleDistance(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    return (p - closestPointOnTriangle(p, a, b, c)).norm();
}

/// Distance between a segment and another primitive, with the parameter of the closest point on the segment
/// (0: its first end, 1: its second end).
struct SegmentClosest {
    double distance = 0;
    double s = 0;
};

/// Closest approach of the segments [p1, q1] and [p2, q2] (Ericson, 5.1.9).
inline SegmentClosest segmentSegmentClosest(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2) {
    const Vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    const double a = d1 * d1, e = d2 * d2, f = d2 * r;
    const double eps = 1e-18;
    double s, t;
    if (a <= eps && e <= eps) {
        s = t = 0;
    } else if (a <= eps) {
        s = 0;
        t = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = d1 * r;
        if (e <= eps) {
            t = 0;
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = d1 * d2, denom = a * e - b * b;
            s = denom > eps * a * e ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
            t = (b * s + f) / e;
            if (t < 0) {
                t = 0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1) {
                t = 1;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    return {((p1 + d1 * s) - (p2 + d2 * t)).norm(), s};
}

inline double segmentSegmentDistance(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2) {
    return segmentSegmentClosest(p1, q1, p2, q2).distance;
}

/// Closest approach of the segment [p, q] and the triangle (a, b, c): distance 0 when they cross. When several
/// points of the segment are equally close (a segment parallel to the triangle), the first end is preferred.
inline SegmentClosest segmentTriangleClosest(const Vec3& p, const Vec3& q, const Vec3& a, const Vec3& b,
                                             const Vec3& c) {
    // crossing: the ends are on both sides of the plane and the crossing point is inside the triangle
    const Vec3 n = (b - a).cross(c - a);
    const double dp = n * (p - a), dq = n * (q - a);
    if ((dp <= 0 && dq >= 0) || (dp >= 0 && dq <= 0)) {
        const double den = dp - dq;
        if (std::abs(den) > 0) {
            const Vec3 x = p + (q - p) * (dp / den);
            if ((x - closestPointOnTriangle(x, a, b, c)).norm() <= 1e-14 * (1.0 + x.norm())) return {0.0, dp / den};
        }
    }
    SegmentClosest best{pointTriangleDistance(p, a, b, c), 0.0};
    auto keepIfCloser = [&best](const SegmentClosest& other) {
        if (other.distance < best.distance) best = other;
    };
    keepIfCloser({pointTriangleDistance(q, a, b, c), 1.0});
    keepIfCloser(segmentSegmentClosest(p, q, a, b));
    keepIfCloser(segmentSegmentClosest(p, q, b, c));
    keepIfCloser(segmentSegmentClosest(p, q, c, a));
    return best;
}

inline double segmentTriangleDistance(const Vec3& p, const Vec3& q, const Vec3& a, const Vec3& b, const Vec3& c) {
    return segmentTriangleClosest(p, q, a, b, c).distance;
}

struct TimeOfImpactResult {
    bool hit = false;  ///< the distance reaches minDistance during the step
    double t = 1.0;    ///< time of impact in [0, 1] (conservative); 1 when there is no hit
    int iterations = 0;
    double distanceAtT = 0;  ///< distance at the returned time
};

/**
 * Generic additive conservative advancement. `distance(t)` returns the distance of the primitives at time t and
 * `speedBound` is an upper bound of the rate of approach: the distance never decreases faster than speedBound per
 * unit of time.
 */
template <class DistanceFunc>
TimeOfImpactResult advance(DistanceFunc&& distance, double speedBound, double minDistance, double relativeTolerance,
                           int maxIterations) {
    TimeOfImpactResult res;
    double d = distance(0.0);
    res.distanceAtT = d;
    if (d <= minDistance) {  // already closer than the separation: impact at the start
        res.hit = true;
        res.t = 0.0;
        return res;
    }
    if (speedBound <= 0) return res;
    const double gap0 = d - minDistance;
    const double stopGap = relativeTolerance * gap0;  // accept an impact when the remaining gap is below this
    double t = 0.0;
    for (int it = 0; it < maxIterations; it++) {
        res.iterations = it + 1;
        const double gap = d - minDistance;
        if (gap <= stopGap) {
            res.hit = true;
            res.t = t;
            res.distanceAtT = d;
            return res;
        }
        // the largest step that cannot reach minDistance; the tolerance keeps a small gap so that the loop stops
        t += (gap - stopGap * 0.5) / speedBound;
        if (t > 1.0) {
            res.distanceAtT = distance(1.0);
            return res;  // no hit
        }
        d = distance(t);
        res.distanceAtT = d;
    }
    // not converged: be conservative and report an impact at the last safe time
    res.hit = true;
    res.t = t;
    return res;
}

/// Time of impact of a point and a triangle. dx are the displacements over the step.
inline TimeOfImpactResult pointTriangle(const Vec3& p, const Vec3& dp, const std::array<Vec3, 3>& tri,
                                        const std::array<Vec3, 3>& dtri, double minDistance = 0.0,
                                        double relativeTolerance = 0.1, int maxIterations = 1000) {
    // additive bound: the point and the fastest vertex move toward each other at most at the sum of their speeds
    double vt = 0;
    for (const auto& d : dtri) vt = std::max(vt, d.norm());
    const double bound = dp.norm() + vt;
    auto dist = [&](double t) {
        return pointTriangleDistance(p + dp * t, tri[0] + dtri[0] * t, tri[1] + dtri[1] * t, tri[2] + dtri[2] * t);
    };
    return advance(dist, bound, minDistance, relativeTolerance, maxIterations);
}

/// Time of impact of an edge and a triangle (an edge that crosses the triangle at the start is an impact at t = 0).
inline TimeOfImpactResult edgeTriangle(const std::array<Vec3, 2>& edge, const std::array<Vec3, 2>& dedge,
                                       const std::array<Vec3, 3>& tri, const std::array<Vec3, 3>& dtri,
                                       double minDistance = 0.0, double relativeTolerance = 0.1,
                                       int maxIterations = 1000) {
    // each point of the segment moves at most at max(|dedge|); each point of the triangle at most at max(|dtri|)
    double ve = 0, vt = 0;
    for (const auto& d : dedge) ve = std::max(ve, d.norm());
    for (const auto& d : dtri) vt = std::max(vt, d.norm());
    auto dist = [&](double t) {
        return segmentTriangleDistance(edge[0] + dedge[0] * t, edge[1] + dedge[1] * t, tri[0] + dtri[0] * t,
                                       tri[1] + dtri[1] * t, tri[2] + dtri[2] * t);
    };
    return advance(dist, ve + vt, minDistance, relativeTolerance, maxIterations);
}

/// Time of impact of two edges (both may move: deformable tissue, edge against edge).
inline TimeOfImpactResult edgeEdge(const std::array<Vec3, 2>& e1, const std::array<Vec3, 2>& d1,
                                   const std::array<Vec3, 2>& e2, const std::array<Vec3, 2>& d2,
                                   double minDistance = 0.0, double relativeTolerance = 0.1, int maxIterations = 1000) {
    double v1 = 0, v2 = 0;
    for (const auto& d : d1) v1 = std::max(v1, d.norm());
    for (const auto& d : d2) v2 = std::max(v2, d.norm());
    auto dist = [&](double t) {
        return segmentSegmentDistance(e1[0] + d1[0] * t, e1[1] + d1[1] * t, e2[0] + d2[0] * t, e2[1] + d2[1] * t);
    };
    return advance(dist, v1 + v2, minDistance, relativeTolerance, maxIterations);
}

/// Closest approach of a polyline and a triangle: the closest segment and the parameter on it.
struct PolylineClosest {
    double distance = std::numeric_limits<double>::max();
    size_t segment = 0;  ///< index of the first point of the closest segment
    double s = 0;        ///< parameter on that segment (0 for a polyline of a single point)
};

/// Closest approach of the polyline and the triangle at time `t` of their motions (see polylineTriangle).
inline PolylineClosest polylineTriangleClosest(const std::vector<Vec3>& points, const std::vector<Vec3>& displacements,
                                               const std::array<Vec3, 3>& tri, const std::array<Vec3, 3>& dtri,
                                               double t) {
    const Vec3 a = tri[0] + dtri[0] * t, b = tri[1] + dtri[1] * t, c = tri[2] + dtri[2] * t;
    PolylineClosest best;
    if (points.size() == 1) {
        best.distance = pointTriangleDistance(points[0] + displacements[0] * t, a, b, c);
        return best;
    }
    for (size_t i = 0; i + 1 < points.size(); i++) {
        const SegmentClosest r =
            segmentTriangleClosest(points[i] + displacements[i] * t, points[i + 1] + displacements[i + 1] * t, a, b, c);
        if (r.distance < best.distance) best = {r.distance, i, r.s};
    }
    return best;
}

/**
 * Time of impact of a polyline (points joined by segments, each point on a straight line) and a triangle. A single
 * point and a single segment are the polylines of one and two points. A Hermite curve is handled by sampling: the
 * samples at the start and at the end of the step give the points and their displacements. It is then conservative for
 * the polyline only: the bulge of the curve between two samples, and the curved path of a sample, are not covered.
 */
inline TimeOfImpactResult polylineTriangle(const std::vector<Vec3>& points, const std::vector<Vec3>& displacements,
                                           const std::array<Vec3, 3>& tri, const std::array<Vec3, 3>& dtri,
                                           double minDistance = 0.0, double relativeTolerance = 0.1,
                                           int maxIterations = 1000) {
    TimeOfImpactResult none;
    if (points.size() != displacements.size() || points.empty()) return none;
    double vp = 0, vt = 0;
    for (const auto& d : displacements) vp = std::max(vp, d.norm());
    for (const auto& d : dtri) vt = std::max(vt, d.norm());
    auto dist = [&](double t) { return polylineTriangleClosest(points, displacements, tri, dtri, t).distance; };
    return advance(dist, vp + vt, minDistance, relativeTolerance, maxIterations);
}

}  // namespace sofa::collisionalgorithm::toolbox::ccd
