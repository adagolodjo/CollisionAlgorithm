#pragma once

#include <CollisionAlgorithm/BaseProximity.h>
#include <CollisionAlgorithm/config.h>
#include <CollisionAlgorithm/elements/HermiteEdgeElement.h>
#include <CollisionAlgorithm/toolbox/HermiteEdgeToolBox.h>

namespace sofa::collisionalgorithm {

/*!
 * \brief A point of a Hermite curve between two rigid frames, at the parameter t (0: first frame, 1: second one).
 * Its Jacobian has the force on the centre and the torque on the orientation of both frames (the curve depends on the
 * orientations through its tangents), computed exactly (checked against finite differences in the unit tests).
 */
class SOFA_COLLISIONALGORITHM_API HermiteEdgeProximity : public BaseProximity {
public:
    typedef std::shared_ptr<HermiteEdgeProximity> SPtr;
    typedef sofa::defaulttype::Rigid3dTypes RigidTypes;

    HermiteEdgeProximity(const HermiteEdgeElement::SPtr& elmt, double t) : m_elmt(elmt), m_t(t) {
    }

    void buildJacobianConstraint(core::MultiMatrixDerivId cId, const sofa::type::vector<sofa::type::Vec3>& dir,
                                 double fact, Index constraintId) const override;

    /// return proximity position in a Vec3
    sofa::type::Vec3 getPosition(core::VecCoordId v = core::vec_id::write_access::position) const override {
        return toolbox::HermiteEdgeToolBox::position(m_elmt->frames(v), m_t);
    }

    sofa::type::Vec3 getVelocity(core::VecDerivId v = core::vec_id::write_access::velocity) const override {
        return toolbox::HermiteEdgeToolBox::velocity(m_elmt->frames(), m_t, m_elmt->getP0()->getRigidVelocity(v),
                                                     m_elmt->getP1()->getRigidVelocity(v));
    }

    /// unit tangent of the curve at this point (0 if the curve is degenerate)
    sofa::type::Vec3 getTangent(core::VecCoordId v = core::vec_id::write_access::position) const {
        const type::Vec3 d = toolbox::HermiteEdgeToolBox::derivative(m_elmt->frames(v), m_t);
        return (d.norm() > 1e-12) ? type::Vec3(d.normalized()) : type::Vec3(0, 0, 0);
    }

    void storeLambda(const core::ConstraintParams* cParams, core::MultiVecDerivId res, Index cid_global,
                     Index cid_local, const sofa::linearalgebra::BaseVector* lambda) const override {
        m_elmt->getP0()->storeLambda(cParams, res, cid_global, cid_local, lambda);
        m_elmt->getP1()->storeLambda(cParams, res, cid_global, cid_local, lambda);
    }

    HermiteEdgeElement::SPtr element() const {
        return m_elmt;
    }

    double t() const {
        return m_t;
    }

    static HermiteEdgeProximity::SPtr create(const HermiteEdgeElement::SPtr& elmt, double t) {
        return HermiteEdgeProximity::SPtr(new HermiteEdgeProximity(elmt, t));
    }

    BaseProximity::SPtr copy() override {
        return HermiteEdgeProximity::create(m_elmt, m_t);
    }

    const std::type_info& getTypeInfo() const override {
        return typeid(HermiteEdgeProximity);
    }

    ProximityType getProximityType() const override {
        return ProximityType::HermiteEdge;
    }

    bool isNormalized() const override {
        return m_t >= 0 && m_t <= 1;
    }

    void normalize() override {
        m_t = std::max(0.0, std::min(1.0, m_t));
    }

    double* getBaryCoord() override {
        m_baryCoord[0] = 1.0 - m_t;
        m_baryCoord[1] = m_t;
        return m_baryCoord;
    }

protected:
    HermiteEdgeElement::SPtr m_elmt;
    double m_t;
    double m_baryCoord[2];
};

}  // namespace sofa::collisionalgorithm
