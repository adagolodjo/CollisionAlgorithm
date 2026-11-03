#include <CollisionAlgorithm/config.h>
#include <CollisionAlgorithm/geometry/PointGeometry.h>
#include <sofa/core/ObjectFactory.h>

namespace sofa::collisionalgorithm {

template class SOFA_COLLISIONALGORITHM_API PointGeometry<sofa::defaulttype::Vec3dTypes>;
template class SOFA_COLLISIONALGORITHM_API PointGeometry<sofa::defaulttype::Rigid3dTypes>;

void registerPointGeometry(sofa::core::ObjectFactory* factory) {
    factory->registerObjects(
        sofa::core::ObjectRegistrationData(
            "A class bridging point topological information with the proximity detection algorithm")
            .add<PointGeometry<sofa::defaulttype::Vec3dTypes> >()
            .add<PointGeometry<sofa::defaulttype::Rigid3dTypes> >());
}
}  // namespace sofa::collisionalgorithm
