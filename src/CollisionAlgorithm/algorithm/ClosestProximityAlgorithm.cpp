#include <CollisionAlgorithm/algorithm/ClosestProximityAlgorithm.h>
#include <CollisionAlgorithm/filters/DistanceFilter.h>
#include <CollisionAlgorithm/operations/CreateCenterProximity.h>
#include <CollisionAlgorithm/operations/FindClosestProximity.h>
#include <CollisionAlgorithm/operations/Project.h>
#include <CollisionAlgorithm/operations/TimeOfImpact.h>
#include <CollisionAlgorithm/proximity/EdgeProximity.h>
#include <CollisionAlgorithm/proximity/HermiteEdgeProximity.h>
#include <sofa/core/ObjectFactory.h>

#include <algorithm>
#include <limits>

namespace sofa::collisionalgorithm {

void registerClosestProximityAlgorithm(sofa::core::ObjectFactory* factory) {
    factory->registerObjects(
        sofa::core::ObjectRegistrationData("Closest proximity on a surface for samples of the elements of a geometry "
                                           "(contact of a rod with a surface)")
            .add<ClosestProximityAlgorithm>());
}

ClosestProximityAlgorithm::ClosestProximityAlgorithm()
    : l_from(initLink("from", "Link to the geometry whose elements are sampled (rod, shaft...).")),
      l_dest(initLink("dest", "Link to the geometry on which the closest proximities are searched (surface).")),
      d_output(initData(&d_output, "collisionOutput", "Pairs (sample, closest proximity) closer than 'distance'.")),
      d_samples(initData(&d_samples, 1, "samples", "Samples per edge of 'from' (at the middle of equal parts).")),
      d_projective(initData(&d_projective, true, "projective",
                            "One pair per edge, at the point of the edge closest to the surface (ignores 'samples').")),
      d_projectiveIterations(initData(
          &d_projectiveIterations, 8, "projectiveIterations",
          "Golden-section refinements of the position of the closest approach along the edge (with 'projective').")),
      d_distance(initData(&d_distance, std::numeric_limits<SReal>::max(), "distance",
                          "Farthest distance between the two proximities of a pair.")),
      d_drawCollision(initData(&d_drawCollision, false, "drawcollision", "Draw the pairs.")),
      d_ccd(initData(&d_ccd, false, "ccd",
                     "Swept test of the edges/points of 'from' against 'dest' over the last step (report only).")),
      d_ccdMinDistance(initData(&d_ccdMinDistance, 0.0, "ccdMinDistance", "Separation that counts as a touch (with ccd).")),
      d_ccdTolerance(initData(&d_ccdTolerance, 0.1, "ccdTolerance", "Relative tolerance of the swept test (with ccd).")),
      d_numSweptImpacts(initData(&d_numSweptImpacts, 0, "numSweptImpacts", "Elements that touched 'dest' during the last step (with ccd).")),
      d_sweptImpactTime(initData(&d_sweptImpactTime, -1.0, "sweptImpactTime", "Latest contact time in the last step, -1 if none (with ccd).")),
      d_numSweptCandidates(initData(&d_numSweptCandidates, 0, "numSweptCandidates", "Surface elements tested by the swept tests (with ccd).")),
      d_mergeDuplicates(initData(&d_mergeDuplicates, false, "mergeDuplicates",
                                 "Keep only the closest of the pairs that have the same point on both geometries (see the tolerances).")),
      d_mergeToleranceFrom(initData(&d_mergeToleranceFrom, 0.1, "mergeToleranceFrom",
                                    "Distance under which two points of 'from' are the same point (with mergeDuplicates).")),
      d_mergeToleranceDest(initData(&d_mergeToleranceDest, 0.5, "mergeToleranceDest",
                                    "Distance under which two points of 'dest' are the same point (with mergeDuplicates).")),
      d_numMerged(initData(&d_numMerged, 0, "numMerged", "Pairs removed by mergeDuplicates in the last detection.")),
      d_matchPairs(initData(&d_matchPairs, false, "matchPairs",
                            "Match the pairs with those of the previous step and publish the counts below.")),
      d_numPairs(initData(&d_numPairs, 0, "numPairs", "Pairs of the last detection (with matchPairs).")),
      d_numMatchedExact(initData(&d_numMatchedExact, 0, "numMatchedExact",
                                 "Pairs found again on the same rod element and the same surface element (with matchPairs).")),
      d_numMatchedCoarse(initData(&d_numMatchedCoarse, 0, "numMatchedCoarse",
                                  "Pairs found again on the same rod element but another surface element (with matchPairs).")) {
    d_numSweptImpacts.setReadOnly(true);
    d_sweptImpactTime.setReadOnly(true);
    d_numSweptCandidates.setReadOnly(true);
    d_numMerged.setReadOnly(true);
    d_numPairs.setReadOnly(true);
    d_numMatchedExact.setReadOnly(true);
    d_numMatchedCoarse.setReadOnly(true);
}

double ClosestProximityAlgorithm::getMaxDistance() const {
    double maxDistance = d_distance.getValue();
    for (const auto& filter : m_filters) {
        if (const auto* distanceFilter = dynamic_cast<const DistanceFilter*>(filter.get()))
            maxDistance = std::min(maxDistance, distanceFilter->d_distance.getValue());
    }
    return maxDistance;
}

void ClosestProximityAlgorithm::detectSweptImpacts() {
    d_numSweptImpacts.setValue(0);
    d_sweptImpactTime.setValue(-1.0);
    d_numSweptCandidates.setValue(0);
    if (!d_ccd.getValue() || l_from == nullptr || l_dest == nullptr) {
        m_previousPositions.clear();
        return;
    }
    int impacts = 0;
    unsigned candidates = 0;
    double latest = -1.0;
    std::map<const BaseElement*, std::vector<type::Vec3>> now;
    for (auto it = l_from->begin(); !it->end(); it++) {
        const BaseElement::SPtr element = it->element();
        if (element == nullptr) continue;
        std::vector<type::Vec3> pos;
        const auto hermite = std::dynamic_pointer_cast<HermiteEdgeElement>(element);
        if (hermite) {
            for (int k = 0; k <= kHermiteSamples; k++)
                pos.push_back(HermiteEdgeProximity::create(hermite, double(k) / kHermiteSamples)->getPosition());
        } else if (auto edge = std::dynamic_pointer_cast<EdgeElement>(element)) {
            pos = {edge->getP0()->getPosition(), edge->getP1()->getPosition()};
        } else if (auto point = std::dynamic_pointer_cast<PointElement>(element)) {
            pos = {point->getP0()->getPosition()};
        }
        if (pos.empty()) continue;
        now[element.get()] = pos;
        const auto previous = m_previousPositions.find(element.get());
        if (previous == m_previousPositions.end() || previous->second.size() != pos.size()) continue;  // no history yet
        std::vector<type::Vec3> back(pos.size());
        double moved = 0;
        for (unsigned k = 0; k < pos.size(); k++) {
            back[k] = previous->second[k] - pos[k];
            moved = std::max(moved, back[k].norm());
        }
        if (moved == 0.0) continue;
        const auto r = hermite ? Operations::TimeOfImpact::findFirstImpactPolyline(pos, back, l_dest.get(),
                                                                                   d_ccdMinDistance.getValue(), d_ccdTolerance.getValue())
                               : Operations::TimeOfImpact::findFirstImpact(element, back, l_dest.get(),
                                                                           d_ccdMinDistance.getValue(), d_ccdTolerance.getValue());
        candidates += r.candidates;
        if (!r.hit) continue;
        impacts++;
        latest = std::max(latest, 1.0 - r.t);  // reversed time: the earliest in reverse is the latest in forward time
    }
    m_previousPositions = std::move(now);
    d_numSweptImpacts.setValue(impacts);
    d_sweptImpactTime.setValue(latest);
    d_numSweptCandidates.setValue(static_cast<int>(candidates));
}

void ClosestProximityAlgorithm::doDetection() {
    detectSweptImpacts();
    detect();
    if (d_mergeDuplicates.getValue()) mergeDuplicatePairs();
    if (!d_matchPairs.getValue()) return;
    m_matcher.update(d_output.getValue());
    d_numPairs.setValue(static_cast<int>(m_matcher.count()));
    d_numMatchedExact.setValue(static_cast<int>(m_matcher.exactCount()));
    d_numMatchedCoarse.setValue(static_cast<int>(m_matcher.coarseCount()));
}

void ClosestProximityAlgorithm::mergeDuplicatePairs() {
    auto& output = *d_output.beginEdit();
    const unsigned n = output.size();
    const double tolFrom = d_mergeToleranceFrom.getValue(), tolDest = d_mergeToleranceDest.getValue();
    std::vector<type::Vec3> from(n), dest(n);
    std::vector<double> distance(n);
    for (unsigned i = 0; i < n; i++) {
        from[i] = output[i].first->getPosition();
        dest[i] = output[i].second->getPosition();
        distance[i] = (from[i] - dest[i]).norm();
    }
    // a pair is dropped if an earlier-kept pair is the same on both sides and at most as far; if the new one is closer it replaces it
    std::vector<int> kept;
    kept.reserve(n);
    for (unsigned i = 0; i < n; i++) {
        int duplicateOf = -1;
        for (unsigned k = 0; k < kept.size(); k++) {
            const int j = kept[k];
            if ((from[i] - from[j]).norm() <= tolFrom && (dest[i] - dest[j]).norm() <= tolDest) {
                duplicateOf = static_cast<int>(k);
                break;
            }
        }
        if (duplicateOf < 0) kept.push_back(static_cast<int>(i));
        else if (distance[i] < distance[kept[duplicateOf]]) kept[duplicateOf] = static_cast<int>(i);
    }
    d_numMerged.setValue(static_cast<int>(n - kept.size()));
    if (kept.size() == n) {
        d_output.endEdit();
        return;
    }
    std::sort(kept.begin(), kept.end());  // keep the order of detection
    std::vector<std::pair<BaseProximity::SPtr, BaseProximity::SPtr>> pairs;
    pairs.reserve(kept.size());
    for (int j : kept) pairs.emplace_back(output[j].first, output[j].second);
    output.clear();
    for (auto& p : pairs) output.add(p.first, p.second);
    d_output.endEdit();
}

void ClosestProximityAlgorithm::detect() {
    auto& output = *d_output.beginEdit();
    output.clear();

    if (l_from == nullptr || l_dest == nullptr) {
        d_output.endEdit();
        return;
    }

    ElementIterator::SPtr itFrom = l_from->begin();
    if (itFrom->end()) {
        d_output.endEdit();
        return;
    }

    auto createCenterProximity = Operations::CreateCenterProximity::Operation::get(itFrom->getTypeInfo());
    auto findClosest = Operations::FindClosestProximity::Operation::get(l_dest);
    auto projectOnDest = Operations::Project::Operation::get(l_dest);
    const FilterFUNC filter = getFilterFunc();
    const FilterFUNC acceptAll = BaseAlgorithm::getDefaultFilterFunc();
    const double maxDistance = getMaxDistance();
    const int samples = std::max(1, d_samples.getValue());
    const bool projective = d_projective.getValue();
    // elements with a parameter along them: straight edges and Hermite curves
    const bool hermite = itFrom->getTypeInfo() == typeid(HermiteEdgeElement);
    const bool edges = hermite || itFrom->getTypeInfo() == typeid(EdgeElement);
    auto sampleAt = [hermite](const BaseElement::SPtr& element, double t) -> BaseProximity::SPtr {
        if (hermite) return HermiteEdgeProximity::create(std::static_pointer_cast<HermiteEdgeElement>(element), t);
        return EdgeProximity::create(std::static_pointer_cast<EdgeElement>(element), 1.0 - t, t);
    };

    // closest proximity of `dest` to a sample, and the distance to it (infinity if none within reach)
    auto query = [&](const BaseProximity::SPtr& sample, double reach, BaseProximity::SPtr& closest,
                     const FilterFUNC& accept) {
        closest = findClosest(sample, l_dest.get(), projectOnDest, accept, reach);
        if (closest == nullptr) return std::numeric_limits<double>::max();
        closest->normalize();
        return (sample->getPosition() - closest->getPosition()).norm();
    };

    for (; !itFrom->end(); itFrom++) {
        const BaseElement::SPtr element = itFrom->element();
        if (element == nullptr) continue;

        if (edges && projective) {
            // One pair per edge, at the closest approach of the edge to the surface: the distance to the surface along
            // the edge is evaluated at both ends and in the middle, then refined by a golden-section search in the best
            // bracket.
            // The element lies in its bounding box: the farthest corner of the box from the midpoint bounds its
            // distance from the midpoint (for a straight edge this is the half-length, for a Hermite curve it accounts
            // for the bulge of the curve outside the chord).
            const type::BoundingBox box = element->getBoundingBox();
            const type::Vec3 midPosition = sampleAt(element, 0.5)->getPosition();
            double reachFromMid = 0.0;
            if (box.isValid()) {
                const type::Vec3& min = box.minBBox();
                const type::Vec3& max = box.maxBBox();
                for (unsigned c = 0; c < 8; c++) {
                    const type::Vec3 corner((c & 1) ? max[0] : min[0], (c & 2) ? max[1] : min[1],
                                            (c & 4) ? max[2] : min[2]);
                    reachFromMid = std::max(reachFromMid, (corner - midPosition).norm());
                }
            }

            struct Eval {
                double t, d;
                BaseProximity::SPtr sample, closest;
            };
            auto evaluate = [&](double t, double reach, const FilterFUNC& accept) {
                Eval e{t, 0.0, sampleAt(element, t), nullptr};
                e.d = query(e.sample, reach, e.closest, accept);
                return e;
            };
            auto evaluateFiltered = [&](double t, double reach) { return evaluate(t, reach, filter); };

            // The prefilter must be purely geometric: a filter may reject the midpoint simply because the surface is
            // farther from it than the accepted distance, while the edge can still touch it near an end or in between.
            Eval midGeometry = evaluate(0.5, maxDistance + reachFromMid, acceptAll);
            if (midGeometry.closest == nullptr) continue;
            Eval mid = evaluateFiltered(0.5, maxDistance + reachFromMid);
            Eval best = mid;
            Eval left = evaluateFiltered(0.0, maxDistance), right = evaluateFiltered(1.0, maxDistance);
            for (const Eval* e : {&left, &right})
                if (e->d < best.d) best = *e;

            // bracket [lo, hi] around the best of the three evaluations
            double lo = (best.t == 0.0) ? 0.0 : (best.t == 0.5 ? 0.0 : 0.5);
            double hi = (best.t == 1.0) ? 1.0 : (best.t == 0.5 ? 1.0 : 0.5);
            const double inv = 0.6180339887498949;
            double x1 = hi - inv * (hi - lo), x2 = lo + inv * (hi - lo);
            Eval e1 = evaluateFiltered(x1, maxDistance), e2 = evaluateFiltered(x2, maxDistance);
            for (int i = 0; i < d_projectiveIterations.getValue(); i++) {
                if (e1.d < best.d) best = e1;
                if (e2.d < best.d) best = e2;
                if (e1.d <= e2.d) {
                    hi = x2;
                    x2 = x1;
                    e2 = e1;
                    x1 = hi - inv * (hi - lo);
                    e1 = evaluateFiltered(x1, maxDistance);
                } else {
                    lo = x1;
                    x1 = x2;
                    e1 = e2;
                    x2 = lo + inv * (hi - lo);
                    e2 = evaluateFiltered(x2, maxDistance);
                }
            }
            if (e1.d < best.d) best = e1;
            if (e2.d < best.d) best = e2;

            if (best.closest == nullptr || best.d >= maxDistance || !filter(best.sample, best.closest)) continue;
            output.add(best.sample, best.closest);
            continue;
        }

        const int count = edges ? samples : 1;
        for (int s = 0; s < count; s++) {
            BaseProximity::SPtr sample;
            if (edges && count > 1) {
                const double t = (s + 0.5) / count;
                sample = sampleAt(element, t);
            } else {
                sample = createCenterProximity(element);
            }
            if (sample == nullptr) continue;

            BaseProximity::SPtr closest;
            const double d = query(sample, maxDistance, closest, filter);
            if (closest == nullptr || d >= maxDistance) continue;
            output.add(sample, closest);
        }
    }

    d_output.endEdit();
}

void ClosestProximityAlgorithm::draw(const core::visual::VisualParams* vparams) {
    if (!vparams->displayFlags().getShowCollisionModels() && !d_drawCollision.getValue()) return;
    vparams->drawTool()->disableLighting();
    for (const auto& pair : d_output.getValue())
        vparams->drawTool()->drawLine(pair.first->getPosition(), pair.second->getPosition(),
                                      type::RGBAColor(0, 1, 0, 1));
}

}  // namespace sofa::collisionalgorithm
