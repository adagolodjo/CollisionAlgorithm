#pragma once

#include <CollisionAlgorithm/BaseElement.h>
#include <CollisionAlgorithm/config.h>
#include <CollisionAlgorithm/elements/PointElement.h>
#include <CollisionAlgorithm/proximity/MechanicalProximity.h>

namespace sofa::collisionalgorithm {

/*!
 * \brief A cubic Hermite curve between two rigid frames.
 *
 * The curve goes through the centres of the two frames and leaves them along their local X axis (the axis of a Cosserat
 * frame): with tangents of length `scale * |c1 - c0|` it is a straight segment for two aligned frames and a smooth arc
 * for frames that turn, instead of the polyline of an EdgeElement.  The parameter t is 0 at the first frame and 1 at
 * the second one.
 */
class SOFA_COLLISIONALGORITHM_API HermiteEdgeElement : public BaseElement {
public:
    typedef std::shared_ptr<HermiteEdgeElement> SPtr;
    typedef sofa::defaulttype::Rigid3dTypes RigidTypes;
    typedef MechanicalProximity<RigidTypes> FrameProximity;

    /// The two frames of the curve (centre, orientation) in the position vector `v`, and what the curve needs from
    /// them.
    struct Frames {
        type::Vec3 c0, c1;  // centres
        type::Vec3 e0, e1;  // local X axis of each frame, in the world
        type::Vec3 u;       // unit chord c1 - c0 (0 if the frames coincide)
        double length;      // |c1 - c0|
        double scale;       // tangent = scale * length * e
    };

    const std::type_info& getTypeInfo() const override {
        return typeid(HermiteEdgeElement);
    }

    std::string name() const override {
        return "HermiteEdgeElement";
    }

    void update() override {
    }

    inline const std::shared_ptr<FrameProximity>& getP0() const {
        return m_frame0;
    }

    inline const std::shared_ptr<FrameProximity>& getP1() const {
        return m_frame1;
    }

    double tangentScale() const {
        return m_scale;
    }

    Frames frames(core::VecCoordId v = core::vec_id::write_access::position) const;

    /// Control points of the equivalent Bezier curve (the curve lies in their convex hull)
    void bezierPoints(type::Vec3 (&b)[4], core::VecCoordId v = core::vec_id::write_access::position) const;

    type::BoundingBox getBoundingBox() const override;

    void draw(const core::visual::VisualParams* vparams) override;

    static SPtr create(const std::shared_ptr<FrameProximity>& frame0, const std::shared_ptr<FrameProximity>& frame1,
                       double scale = 1.0);

    const ElementContainer<PointElement>& pointElements() const override {
        return m_pointElements;
    }

    const ElementContainer<EdgeElement>& edgeElements() const override;

    const ElementContainer<TriangleElement>& triangleElements() const override;

    const ElementContainer<TetrahedronElement>& tetrahedronElements() const override;

private:
    HermiteEdgeElement() = default;

    std::shared_ptr<FrameProximity> m_frame0, m_frame1;
    ElementContainer<PointElement> m_pointElements;
    double m_scale = 1.0;
};

}  // namespace sofa::collisionalgorithm
