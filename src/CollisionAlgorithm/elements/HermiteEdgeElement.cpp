#include <CollisionAlgorithm/elements/EdgeElement.h>
#include <CollisionAlgorithm/elements/HermiteEdgeElement.h>
#include <CollisionAlgorithm/elements/TetrahedronElement.h>
#include <CollisionAlgorithm/elements/TriangleElement.h>
#include <CollisionAlgorithm/toolbox/HermiteEdgeToolBox.h>

namespace sofa::collisionalgorithm {

template class SOFA_COLLISIONALGORITHM_API ElementContainer<HermiteEdgeElement>;

HermiteEdgeElement::SPtr HermiteEdgeElement::create(const std::shared_ptr<FrameProximity>& frame0,
                                                    const std::shared_ptr<FrameProximity>& frame1, double scale) {
    SPtr res(new HermiteEdgeElement());
    res->m_frame0 = frame0;
    res->m_frame1 = frame1;
    res->m_scale = scale;
    res->m_pointElements.insert(PointElement::create(frame0));
    res->m_pointElements.insert(PointElement::create(frame1));
    return res;
}

HermiteEdgeElement::Frames HermiteEdgeElement::frames(core::VecCoordId v) const {
    const RigidTypes::Coord f0 = m_frame0->getRigidPosition(v);
    const RigidTypes::Coord f1 = m_frame1->getRigidPosition(v);

    Frames r;
    r.c0 = f0.getCenter();
    r.c1 = f1.getCenter();
    r.e0 = f0.getOrientation().rotate(type::Vec3(1, 0, 0));
    r.e1 = f1.getOrientation().rotate(type::Vec3(1, 0, 0));
    const type::Vec3 chord = r.c1 - r.c0;
    r.length = chord.norm();
    r.u = (r.length > 1e-12) ? chord / r.length : type::Vec3(0, 0, 0);
    r.scale = m_scale;
    return r;
}

void HermiteEdgeElement::bezierPoints(type::Vec3 (&b)[4], core::VecCoordId v) const {
    const Frames f = frames(v);
    b[0] = f.c0;
    b[1] = f.c0 + f.e0 * (f.scale * f.length / 3.0);
    b[2] = f.c1 - f.e1 * (f.scale * f.length / 3.0);
    b[3] = f.c1;
}

type::BoundingBox HermiteEdgeElement::getBoundingBox() const {
    type::Vec3 b[4];
    bezierPoints(b);
    type::BoundingBox box;
    for (const auto& p : b) box.include(p);
    return box;
}

void HermiteEdgeElement::draw(const core::visual::VisualParams* /*vparams*/) {
    const int n = 8;
    glBegin(GL_LINE_STRIP);
    for (int i = 0; i <= n; i++) {
        const type::Vec3 p = toolbox::HermiteEdgeToolBox::position(frames(), double(i) / n);
        glVertex3dv(p.data());
    }
    glEnd();
}

const ElementContainer<EdgeElement>& HermiteEdgeElement::edgeElements() const {
    return ElementContainer<EdgeElement>::empty();
}

const ElementContainer<TriangleElement>& HermiteEdgeElement::triangleElements() const {
    return ElementContainer<TriangleElement>::empty();
}

const ElementContainer<TetrahedronElement>& HermiteEdgeElement::tetrahedronElements() const {
    return ElementContainer<TetrahedronElement>::empty();
}

}  // namespace sofa::collisionalgorithm
