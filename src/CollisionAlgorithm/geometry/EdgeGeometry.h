#pragma once

#include <CollisionAlgorithm/geometry/PointGeometry.h>
#include <CollisionAlgorithm/proximity/EdgeProximity.h>
#include <CollisionAlgorithm/toolbox/EdgeToolBox.h>

namespace sofa::collisionalgorithm {

template <class DataTypes>
class EdgeGeometry : public PointGeometry<DataTypes> {
public:
    typedef DataTypes TDataTypes;
    typedef EdgeElement ELEMENT;
    typedef EdgeGeometry<DataTypes> GEOMETRY;
    typedef TBaseGeometry<DataTypes> Inherit;
    typedef typename DataTypes::VecCoord VecCoord;
    typedef core::objectmodel::Data<VecCoord> DataVecCoord;
    typedef std::function<BaseProximity::SPtr(const EdgeElement* elmt, double f0, double f1)> ProximityCreatorFunc;

    SOFA_CLASS(GEOMETRY, Inherit);

    core::objectmodel::SingleLink<GEOMETRY, core::topology::BaseMeshTopology,
                                  BaseLink::FLAG_STRONGLINK | BaseLink::FLAG_STOREPATH>
        l_topology;

    EdgeGeometry() : l_topology(initLink("topology", "link to topology")) {
        l_topology.setPath("@.");
    }

    virtual void buildEdgeElements() override {
        if (!this->l_topology) return;

        // an edge that refers to a point missing from the mechanical state would read out of the container: build
        // nothing
        for (unsigned i = 0; i < this->l_topology->getNbEdges(); i++) {
            const auto edge = this->l_topology->getEdge(i);
            if (edge[0] >= this->pointElements().size() || edge[1] >= this->pointElements().size()) {
                msg_error(this) << "Edge " << i << " refers to a point outside the mechanical state ("
                                << this->pointElements().size() << " positions): no edge element is built.";
                return;
            }
        }

        for (unsigned i = 0; i < this->l_topology->getNbEdges(); i++) {
            auto edge = this->l_topology->getEdge(i);

            PointElement::SPtr point0 = this->pointElements()[edge[0]];
            PointElement::SPtr point1 = this->pointElements()[edge[1]];

            this->edgeElements().insert(EdgeElement::create(point0, point1));
        }
    }

    inline ElementIterator::SPtr begin(unsigned id = 0) const override {
        return this->edgeBegin(id);
    }
};

}  // namespace sofa::collisionalgorithm
