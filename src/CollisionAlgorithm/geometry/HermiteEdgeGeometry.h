#pragma once

#include <CollisionAlgorithm/elements/HermiteEdgeElement.h>
#include <CollisionAlgorithm/geometry/PointGeometry.h>
#include <CollisionAlgorithm/proximity/HermiteEdgeProximity.h>
#include <CollisionAlgorithm/toolbox/HermiteEdgeToolBox.h>

namespace sofa::collisionalgorithm {

/*!
 * \brief The edges of a topology as Hermite curves between rigid frames (a Cosserat rod seen as a smooth curve).
 * The state must be rigid (Rigid3d); its points are also available as point elements (the centres of the frames).
 */
template <class DataTypes>
class HermiteEdgeGeometry : public PointGeometry<DataTypes> {
public:
    typedef DataTypes TDataTypes;
    typedef HermiteEdgeElement ELEMENT;
    typedef HermiteEdgeGeometry<DataTypes> GEOMETRY;
    typedef PointGeometry<DataTypes> Inherit;

    SOFA_CLASS(GEOMETRY, Inherit);

    core::objectmodel::SingleLink<GEOMETRY, core::topology::BaseMeshTopology,
                                  BaseLink::FLAG_STRONGLINK | BaseLink::FLAG_STOREPATH>
        l_topology;
    Data<double> d_tangentScale;

    HermiteEdgeGeometry()
        : l_topology(initLink("topology", "link to topology")),
          d_tangentScale(initData(
              &d_tangentScale, 1.0, "tangentScale",
              "the tangent of the curve at a frame is tangentScale * |c1 - c0| along the X axis of the frame")) {
        l_topology.setPath("@.");
    }

    void buildEdgeElements() override {
        m_hermiteElements.clear();
        if (!l_topology) return;

        for (unsigned i = 0; i < l_topology->getNbEdges(); i++) {
            const auto edge = l_topology->getEdge(i);
            if (edge[0] >= this->pointElements().size() || edge[1] >= this->pointElements().size()) {
                msg_error(this) << "Edge " << i << " refers to a frame outside the mechanical state ("
                                << this->pointElements().size() << " frames): no curve is built.";
                m_hermiteElements.clear();
                return;
            }
        }

        typedef typename HermiteEdgeElement::FrameProximity FrameProximity;
        for (unsigned i = 0; i < l_topology->getNbEdges(); i++) {
            const auto edge = l_topology->getEdge(i);
            // the proximity of a point element of this geometry is a MechanicalProximity of the frame
            auto frame0 = std::static_pointer_cast<FrameProximity>(this->pointElements()[edge[0]]->getP0());
            auto frame1 = std::static_pointer_cast<FrameProximity>(this->pointElements()[edge[1]]->getP0());
            m_hermiteElements.insert(HermiteEdgeElement::create(frame0, frame1, d_tangentScale.getValue()));
        }
    }

    inline ElementIterator::SPtr begin(unsigned id = 0) const override {
        return ElementIterator::SPtr(new TDefaultElementIterator_ref(m_hermiteElements, id));
    }

    const ElementContainer<HermiteEdgeElement>& hermiteElements() const {
        return m_hermiteElements;
    }

private:
    ElementContainer<HermiteEdgeElement> m_hermiteElements;
};

}  // namespace sofa::collisionalgorithm
