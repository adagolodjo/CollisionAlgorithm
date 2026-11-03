#pragma once

#include <CollisionAlgorithm/BaseProximity.h>
#include <CollisionAlgorithm/config.h>
#include <CollisionAlgorithm/elements/HermiteEdgeElement.h>
#include <CollisionAlgorithm/operations/CreateCenterProximity.h>
#include <CollisionAlgorithm/operations/Project.h>

namespace sofa::collisionalgorithm::toolbox {

/// Cubic Hermite curve between two frames: C(t) = h00 c0 + h10 s0 + h01 c1 + h11 s1, with the tangents s_i = scale *
/// |c1 - c0| * e_i.
class SOFA_COLLISIONALGORITHM_API HermiteEdgeToolBox {
public:
    typedef HermiteEdgeElement::Frames Frames;

    static Operations::CreateCenterProximity::Result createCenterProximity(const HermiteEdgeElement::SPtr& edge);

    /// Closest point of the curve to P (sampled start, then safeguarded Newton on (C(t) - P).C'(t) = 0, t clamped to
    /// [0, 1])
    static Operations::Project::Result project(const type::Vec3& P, const HermiteEdgeElement::SPtr& edge);

    static type::Vec3 position(const Frames& f, double t);
    static type::Vec3 derivative(const Frames& f, double t);
    static type::Vec3 secondDerivative(const Frames& f, double t);

    /// Parameter of the closest point of the curve to P in [0, 1]; `iterations` Newton steps at most
    static double closestParameter(const Frames& f, const type::Vec3& P, int iterations = 30, double tolerance = 1e-12);

    /// The rows of the Jacobian of C(t) (frame centres and frame rotations, world frame) for a direction n: force and
    /// torque to apply on each frame so that the work along n is that of a force n at C(t).  `fact` multiplies them.
    static void jacobian(const Frames& f, double t, const type::Vec3& n, double fact,
                         defaulttype::Rigid3dTypes::Deriv& onFrame0, defaulttype::Rigid3dTypes::Deriv& onFrame1);

    /// Velocity of the point C(t) for the velocities of the two frames
    static type::Vec3 velocity(const Frames& f, double t, const defaulttype::Rigid3dTypes::Deriv& v0,
                               const defaulttype::Rigid3dTypes::Deriv& v1);
};

}  // namespace sofa::collisionalgorithm::toolbox
