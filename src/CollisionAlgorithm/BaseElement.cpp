#include <CollisionAlgorithm/BaseElement.h>
#include <CollisionAlgorithm/elements/PointElement.h>
#include <CollisionAlgorithm/toolbox/DistanceDerivatives.h>

namespace sofa::collisionalgorithm {

type::BoundingBox BaseElement::getBoundingBox() const {
    type::BoundingBox bbox;

    const ElementContainer<PointElement>& points = pointElements();
    for (auto it = points.cbegin(); it != points.cend(); ++it) {
        const BaseProximity::SPtr& prox = (*it)->getP0();
        if (prox != nullptr) bbox.include(prox->getPosition());
    }

    return bbox;
}

namespace {
thread_local JacobianSink* s_currentSink = nullptr;
}

JacobianSink* JacobianSink::current() {
    return s_currentSink;
}

JacobianSink::Scope::Scope(JacobianSink& sink) : m_previous(s_currentSink) {
    s_currentSink = &sink;
}

JacobianSink::Scope::~Scope() {
    s_currentSink = m_previous;
}

}  // namespace sofa::collisionalgorithm
