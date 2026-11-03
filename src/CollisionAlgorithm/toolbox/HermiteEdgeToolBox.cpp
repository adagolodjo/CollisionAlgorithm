#include <CollisionAlgorithm/proximity/HermiteEdgeProximity.h>
#include <CollisionAlgorithm/toolbox/HermiteEdgeToolBox.h>

#include <algorithm>
#include <cmath>

namespace sofa::collisionalgorithm::toolbox {

namespace {

struct Basis {
    double h00, h10, h01, h11;
};

Basis basis(double t) {
    const double t2 = t * t, t3 = t2 * t;
    return {2 * t3 - 3 * t2 + 1, t3 - 2 * t2 + t, -2 * t3 + 3 * t2, t3 - t2};
}

Basis basisDerivative(double t) {
    const double t2 = t * t;
    return {6 * t2 - 6 * t, 3 * t2 - 4 * t + 1, -6 * t2 + 6 * t, 3 * t2 - 2 * t};
}

Basis basisSecondDerivative(double t) {
    return {12 * t - 6, 6 * t - 4, -12 * t + 6, 6 * t - 2};
}

type::Vec3 combine(const HermiteEdgeToolBox::Frames& f, const Basis& h) {
    const double k = f.scale * f.length;
    return f.c0 * h.h00 + f.e0 * (k * h.h10) + f.c1 * h.h01 + f.e1 * (k * h.h11);
}

}  // namespace

type::Vec3 HermiteEdgeToolBox::position(const Frames& f, double t) {
    return combine(f, basis(t));
}

type::Vec3 HermiteEdgeToolBox::derivative(const Frames& f, double t) {
    return combine(f, basisDerivative(t));
}

type::Vec3 HermiteEdgeToolBox::secondDerivative(const Frames& f, double t) {
    return combine(f, basisSecondDerivative(t));
}

double HermiteEdgeToolBox::closestParameter(const Frames& f, const type::Vec3& P, int iterations, double tolerance) {
    auto distance2 = [&](double t) { return (position(f, t) - P).norm2(); };

    // start from the best of a few samples: the curve can come back close to P at several places
    const int samples = 8;
    double best = 0.0, bestD = distance2(0.0);
    for (int i = 1; i <= samples; i++) {
        const double t = double(i) / samples, d = distance2(t);
        if (d < bestD) best = t, bestD = d;
    }

    // bracket of the sample: the minimum is between its two neighbours
    double lo = std::max(0.0, best - 1.0 / samples), hi = std::min(1.0, best + 1.0 / samples);
    double t = best;
    for (int i = 0; i < iterations; i++) {
        const type::Vec3 diff = position(f, t) - P;
        const type::Vec3 d1 = derivative(f, t);
        const double phi = dot(diff, d1);  // half the derivative of the squared distance
        const double dphi = dot(d1, d1) + dot(diff, secondDerivative(f, t));

        // keep the bracket around the root of phi
        if (phi > 0.0)
            hi = std::min(hi, t);
        else
            lo = std::max(lo, t);

        double next =
            (dphi > 1e-14) ? t - phi / dphi : 0.5 * (lo + hi);  // Newton, or bisection when phi' is not positive
        if (next < lo || next > hi) next = 0.5 * (lo + hi);     // a step out of the bracket: bisection
        if (std::abs(next - t) < tolerance) {
            t = next;
            break;
        }
        t = next;
    }

    // the clamped ends are candidates too (the minimum can be on the boundary of [0, 1])
    t = std::max(0.0, std::min(1.0, t));
    double result = t, resultD = distance2(t);
    for (const double end : {0.0, 1.0}) {
        const double d = distance2(end);
        if (d < resultD) result = end, resultD = d;
    }
    return result;
}

void HermiteEdgeToolBox::jacobian(const Frames& f, double t, const type::Vec3& n, double fact,
                                  defaulttype::Rigid3dTypes::Deriv& onFrame0,
                                  defaulttype::Rigid3dTypes::Deriv& onFrame1) {
    const Basis h = basis(t);
    const double k = f.scale * f.length;
    const type::Vec3 g = (f.e0 * h.h10 + f.e1 * h.h11) * f.scale;  // d(tangent part)/d(length)
    const double gn = dot(g, n);

    // dC = (h00 I - g u^T) dc0 + (h01 I + g u^T) dc1 + k h10 (w0 x e0) + k h11 (w1 x e1)
    onFrame0.getVCenter() = (n * h.h00 - f.u * gn) * fact;
    onFrame1.getVCenter() = (n * h.h01 + f.u * gn) * fact;
    onFrame0.getVOrientation() = cross(f.e0, n) * (k * h.h10 * fact);
    onFrame1.getVOrientation() = cross(f.e1, n) * (k * h.h11 * fact);
}

type::Vec3 HermiteEdgeToolBox::velocity(const Frames& f, double t, const defaulttype::Rigid3dTypes::Deriv& v0,
                                        const defaulttype::Rigid3dTypes::Deriv& v1) {
    const Basis h = basis(t);
    const double k = f.scale * f.length;
    const type::Vec3 g = (f.e0 * h.h10 + f.e1 * h.h11) * f.scale;
    return v0.getVCenter() * h.h00 + v1.getVCenter() * h.h01 + g * dot(f.u, v1.getVCenter() - v0.getVCenter()) +
           cross(v0.getVOrientation(), f.e0) * (k * h.h10) + cross(v1.getVOrientation(), f.e1) * (k * h.h11);
}

Operations::CreateCenterProximity::Result HermiteEdgeToolBox::createCenterProximity(
    const HermiteEdgeElement::SPtr& edge) {
    return HermiteEdgeProximity::create(edge, 0.5);
}

Operations::Project::Result HermiteEdgeToolBox::project(const type::Vec3& P, const HermiteEdgeElement::SPtr& edge) {
    const Frames f = edge->frames();
    const double t = closestParameter(f, P);

    auto prox = HermiteEdgeProximity::create(edge, t);
    return Operations::Project::Result((P - position(f, t)).norm(), prox);
}

}  // namespace sofa::collisionalgorithm::toolbox
