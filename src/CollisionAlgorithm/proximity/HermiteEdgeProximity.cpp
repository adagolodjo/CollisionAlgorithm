#include <CollisionAlgorithm/proximity/HermiteEdgeProximity.h>

namespace sofa::collisionalgorithm {

void HermiteEdgeProximity::buildJacobianConstraint(core::MultiMatrixDerivId cId,
                                                   const sofa::type::vector<sofa::type::Vec3>& dir, double fact,
                                                   Index constraintId) const {
    const auto f = m_elmt->frames();

    sofa::type::vector<RigidTypes::Deriv> rows0, rows1;
    for (const auto& n : dir) {
        RigidTypes::Deriv r0, r1;
        toolbox::HermiteEdgeToolBox::jacobian(f, m_t, n, fact, r0, r1);
        rows0.push_back(r0);
        rows1.push_back(r1);
    }

    // the factor `fact` is already in the rows
    m_elmt->getP0()->buildDerivJacobianConstraint(cId, rows0, 1.0, constraintId);
    m_elmt->getP1()->buildDerivJacobianConstraint(cId, rows1, 1.0, constraintId);
}

}  // namespace sofa::collisionalgorithm
