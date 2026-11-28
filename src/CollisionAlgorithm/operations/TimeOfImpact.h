#pragma once

#include <CollisionAlgorithm/BaseOperation.h>
#include <CollisionAlgorithm/config.h>
#include <CollisionAlgorithm/elements/EdgeElement.h>
#include <CollisionAlgorithm/elements/PointElement.h>
#include <CollisionAlgorithm/elements/TriangleElement.h>

#include <vector>

namespace sofa::collisionalgorithm::Operations::TimeOfImpact {

struct Result {
    bool hit = false;       ///< the distance reaches minDistance during the step
    double t = 1.0;         ///< conservative time of impact in [0, 1] (1 when there is no hit)
    bool supported = true;  ///< false when the type of the moving element is not handled
};

/**
 * Time of impact of a moving element (point or edge) against a surface element, each vertex moving on a straight
 * line over the step. The operation is looked up with the type of the SURFACE element (triangle for now), which must
 * be the LAST parameter: the registry only checks the type of the last parameter.
 * Parameters: moving element, its vertex displacements, the surface vertex displacements, minDistance,
 * relativeTolerance, surface element.
 *
 * displacementMoving / displacementSurface give the displacement of each vertex over the step, in the order of the
 * vertices of the element (P0, P1, ...). The element positions are the positions at the start of the step.
 * See toolbox/TimeOfImpact.h for the guarantee (never later than the first contact).
 */
class SOFA_COLLISIONALGORITHM_API Operation
    : public GenericOperation<Operation, Result, const BaseElement::SPtr&, const std::vector<type::Vec3>&,
                              const std::vector<type::Vec3>&, double, double, const BaseElement::SPtr&> {
public:
    Result defaultFunc(const BaseElement::SPtr&, const std::vector<type::Vec3>&, const std::vector<type::Vec3>&, double,
                       double, const BaseElement::SPtr&) const override {
        Result r;
        r.supported = false;
        return r;
    }

    void notFound(const std::type_info& id) const override {
        std::cerr << "ERROR the operation TimeOfImpact is not registered for type = "
                  << sofa::helper::NameDecoder::decodeFullName(id) << std::endl;
    }
};

typedef Operation::FUNC FUNC;

struct FirstImpact {
    bool hit = false;
    double t = 1.0;                ///< earliest conservative time of impact over the candidates
    BaseElement::SPtr surface;     ///< the surface element of that impact
    unsigned candidates = 0;       ///< number of surface elements given by the broad phase (cost indicator)
    bool supported = true;
};

/**
 * Earliest impact of a moving element (point or edge, vertex displacements given) against a STATIC surface geometry.
 * Candidates come from the broad phase of the surface (cells that overlap the box swept by the element over the step,
 * inflated by minDistance); without a broad phase all the elements are candidates. For a deforming surface, call
 * the operation directly with the displacements of its vertices.
 */
SOFA_COLLISIONALGORITHM_API FirstImpact findFirstImpact(const BaseElement::SPtr& moving,
                                                        const std::vector<type::Vec3>& displacementMoving,
                                                        BaseGeometry* surface, double minDistance = 0.0,
                                                        double relativeTolerance = 0.1);

}  // namespace sofa::collisionalgorithm::Operations::TimeOfImpact

namespace sofa::collisionalgorithm::Operations::TimeOfImpact {

/**
 * Same as findFirstImpact for a polyline given by explicit points (a Hermite curve sampled at the start of the step,
 * each sample with its displacement) against the TRIANGLES of a static surface. See toolbox::ccd::polylineTriangle for
 * what the sampling does and does not cover.
 */
SOFA_COLLISIONALGORITHM_API FirstImpact findFirstImpactPolyline(const std::vector<type::Vec3>& points,
                                                                const std::vector<type::Vec3>& displacements,
                                                                BaseGeometry* surface, double minDistance = 0.0,
                                                                double relativeTolerance = 0.1);

}  // namespace sofa::collisionalgorithm::Operations::TimeOfImpact
