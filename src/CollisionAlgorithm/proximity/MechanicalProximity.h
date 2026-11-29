#pragma once

#include <CollisionAlgorithm/BaseGeometry.h>
#include <CollisionAlgorithm/BaseProximity.h>
#include <CollisionAlgorithm/config.h>
#include <CollisionAlgorithm/toolbox/JacobianSink.h>

#include <cstddef>

namespace sofa::collisionalgorithm {

template <class DataTypes>
class MechanicalProximity : public BaseProximity {
public:
    typedef std::shared_ptr<MechanicalProximity<DataTypes> > SPtr;

    typedef sofa::core::behavior::MechanicalState<DataTypes> State;
    typedef typename DataTypes::VecCoord VecCoord;
    typedef typename DataTypes::Coord Coord;
    typedef typename DataTypes::Real Real;
    typedef typename DataTypes::VecDeriv VecDeriv;
    typedef typename DataTypes::MatrixDeriv MatrixDeriv;
    typedef typename DataTypes::Deriv Deriv1;
    typedef typename MatrixDeriv::RowIterator MatrixDerivRowIterator;
    typedef core::objectmodel::Data<VecCoord> DataVecCoord;
    typedef core::objectmodel::Data<VecDeriv> DataVecDeriv;
    typedef core::objectmodel::Data<MatrixDeriv> DataMatrixDeriv;

    MechanicalProximity(TBaseGeometry<DataTypes>* geo, unsigned pid) : m_geometry(geo), m_pid(pid) {
    }

    BaseGeometry* getGeometry() const {
        return m_geometry;
    }

    TBaseGeometry<DataTypes>* getTGeometry() const {
        return m_geometry;
    }

    void addContributions(MatrixDerivRowIterator& c_it, const sofa::type::Vec3& N, double fact) const {
        c_it.addCol(m_pid, forceToDeriv(N * fact));
    }

    /// Full contribution (force and, for a rigid state, torque) of a direction given as a Deriv of the state
    void addDerivContributions(MatrixDerivRowIterator& c_it, const Deriv1& N, double fact) const {
        c_it.addCol(m_pid, N * fact);
    }

    /// Linear and angular velocity of the frame (the velocity of the point for a Vec3 state)
    Deriv1 getRigidVelocity(core::VecDerivId v = core::vec_id::write_access::velocity) const {
        return m_geometry->getDeriv(m_pid, v);
    }

    /// Centre and orientation of the frame (rigid states only; the position of the point for a Vec3 state)
    Coord getRigidPosition(core::VecCoordId v = core::vec_id::write_access::position) const {
        return m_geometry->getCoord(m_pid, v);
    }

    /// return proximiy position in a Vec3
    sofa::type::Vec3 getPosition(core::VecCoordId v = core::vec_id::write_access::position) const override {
        return m_geometry->getPosition(m_pid, v);
    }

    sofa::type::Vec3 getVelocity(core::VecDerivId v = core::vec_id::write_access::velocity) const override {
        return m_geometry->getVelocity(m_pid, v);
    }

    unsigned getPId() const {
        return m_pid;
    }

    const std::type_info& getTypeInfo() const override {
        return typeid(MechanicalProximity<DataTypes>);
    }

    ProximityType getProximityType() const override {
        return ProximityType::Mechanical;
    }

    void buildJacobianConstraint(core::MultiMatrixDerivId cId, const sofa::type::vector<sofa::type::Vec3>& dir,
                                 double fact, Index constraintId) const override {
        // Derivatives of a distance (toolbox/DistanceDerivatives.h): the rows go to the sink, not to the constraint
        // matrix
        if (JacobianSink* sink = JacobianSink::current()) {
            for (Index j = 0; j < static_cast<Index>(dir.size()); j++) {
                const Deriv1 row = forceToDeriv(dir[j] * fact);
                sinkRow(*sink, static_cast<unsigned>(constraintId + j), row);
            }
            return;
        }

        DataMatrixDeriv& c1_d = *cId[m_geometry->getState()].write();
        MatrixDeriv& c1 = *c1_d.beginEdit();

        for (Index j = 0; j < static_cast<Index>(dir.size()); j++) {
            MatrixDerivRowIterator c_it = c1.writeLine(constraintId + j);
            addContributions(c_it, dir[j], fact);
        }

        c1_d.endEdit();
    }

    /// Same with directions given as Derivs of the state (force and torque on a rigid frame)
    void buildDerivJacobianConstraint(core::MultiMatrixDerivId cId, const sofa::type::vector<Deriv1>& dir, double fact,
                                      Index constraintId) const {
        if (JacobianSink* sink = JacobianSink::current()) {
            for (Index j = 0; j < static_cast<Index>(dir.size()); j++) {
                const Deriv1 row = dir[j] * fact;
                sinkRow(*sink, static_cast<unsigned>(constraintId + j), row);
            }
            return;
        }

        DataMatrixDeriv& c1_d = *cId[m_geometry->getState()].write();
        MatrixDeriv& c1 = *c1_d.beginEdit();

        for (Index j = 0; j < static_cast<Index>(dir.size()); j++) {
            MatrixDerivRowIterator c_it = c1.writeLine(constraintId + j);
            addDerivContributions(c_it, dir[j], fact);
        }

        c1_d.endEdit();
    }

    void storeLambda(const core::ConstraintParams* cParams, core::MultiVecDerivId resId, Index cid_global,
                     Index cid_local, const sofa::linearalgebra::BaseVector* lambda) const override {
        auto res = sofa::helper::getWriteAccessor(*resId[m_geometry->getState()].write());
        const typename DataTypes::MatrixDeriv& j = cParams->readJ(m_geometry->getState())->getValue();
        auto rowIt = j.readLine(cid_global + cid_local);
        const double f = lambda->element(cid_global + cid_local);
        for (auto colIt = rowIt.begin(), colItEnd = rowIt.end(); colIt != colItEnd; ++colIt) {
            if (static_cast<std::size_t>(colIt.index()) == static_cast<std::size_t>(m_pid))
                res[m_pid] += colIt.val() * f;
        }
    }

    virtual BaseProximity::SPtr copy() override {
        return SPtr(new MechanicalProximity(m_geometry, m_pid));
    }

    bool isNormalized() const override {
        return true;
    }

    void normalize() override {
    }

    double* getBaryCoord() override {
        return nullptr;
    }

protected:
    void sinkRow(JacobianSink& sink, unsigned row, const Deriv1& value) const {
        double values[6] = {0, 0, 0, 0, 0, 0};
        for (unsigned i = 0; i < static_cast<unsigned>(Deriv1::total_size) && i < 6; i++) values[i] = value[i];
        sink.add(row, m_geometry->getState(), m_pid, values, static_cast<unsigned>(Deriv1::total_size));
    }

    /// A force on the point as a Deriv of the state (no torque: the point is the centre of the frame)
    static Deriv1 forceToDeriv(const sofa::type::Vec3& f) {
        return forceToDerivImpl(f, static_cast<Deriv1*>(nullptr));
    }
    template <class D>
    static D forceToDerivImpl(const sofa::type::Vec3& f, D*) {
        return D(f);
    }
    template <class Real>
    static defaulttype::RigidDeriv<3, Real> forceToDerivImpl(const sofa::type::Vec3& f,
                                                             defaulttype::RigidDeriv<3, Real>*) {
        return defaulttype::RigidDeriv<3, Real>(f, sofa::type::Vec3(0, 0, 0));
    }

    TBaseGeometry<DataTypes>* m_geometry;
    unsigned m_pid;
};

}  // namespace sofa::collisionalgorithm
