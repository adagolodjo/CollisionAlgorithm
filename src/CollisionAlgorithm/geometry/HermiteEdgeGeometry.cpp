#include <CollisionAlgorithm/config.h>
#include <CollisionAlgorithm/geometry/HermiteEdgeGeometry.h>
#include <sofa/core/ObjectFactory.h>

namespace sofa::collisionalgorithm {

template class SOFA_COLLISIONALGORITHM_API HermiteEdgeGeometry<sofa::defaulttype::Rigid3dTypes>;

void registerHermiteEdgeGeometry(sofa::core::ObjectFactory* factory) {
    factory->registerObjects(sofa::core::ObjectRegistrationData(
                                 "The edges of a topology as cubic Hermite curves between rigid frames (tangent along "
                                 "the X axis of each frame)")
                                 .add<HermiteEdgeGeometry<sofa::defaulttype::Rigid3dTypes> >());
}
}  // namespace sofa::collisionalgorithm
