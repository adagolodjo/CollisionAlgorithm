#pragma once

#include <CollisionAlgorithm/DataDetectionOutput.h>
#include <CollisionAlgorithm/proximity/EdgeProximity.h>
#include <CollisionAlgorithm/proximity/HermiteEdgeProximity.h>
#include <CollisionAlgorithm/proximity/MechanicalProximity.h>
#include <CollisionAlgorithm/proximity/PointProximity.h>
#include <CollisionAlgorithm/proximity/TriangleProximity.h>
#include <sofa/defaulttype/RigidTypes.h>

#include <cstdint>
#include <unordered_map>
#include <vector>

namespace sofa::collisionalgorithm {

/*!
 * \brief Identity of a proximity that survives from one step to the next: the kind of proximity and the vertices
 * (geometry, index of the point in its state) of the element it lies on.  The barycentric coordinates are NOT part of
 * the key: a contact that slides along an edge keeps its key.
 *
 * A key is `valid()` only if every vertex of the element is a MechanicalProximity on a Vec3d or Rigid3d state; any
 * other proximity (fixed, multi, tetrahedron...) gives an invalid key, which never matches anything.
 */
struct ProximityKey {
    static constexpr unsigned MaxVertices = 3;

    ProximityType type = ProximityType::Unknown;
    unsigned count = 0;
    const void* geometry[MaxVertices] = {nullptr, nullptr, nullptr};
    unsigned index[MaxVertices] = {0, 0, 0};
    bool ok = false;

    bool valid() const {
        return ok;
    }

    bool operator==(const ProximityKey& o) const {
        if (!ok || !o.ok || type != o.type || count != o.count) return false;
        for (unsigned i = 0; i < count; i++)
            if (geometry[i] != o.geometry[i] || index[i] != o.index[i]) return false;
        return true;
    }

    std::size_t hash() const {
        std::size_t h = static_cast<std::size_t>(type) * 1000003u + count;
        for (unsigned i = 0; i < count; i++) {
            h = h * 1000003u + reinterpret_cast<std::uintptr_t>(geometry[i]);
            h = h * 1000003u + index[i];
        }
        return h;
    }

    /// Key of a proximity (invalid key for a null pointer or an unsupported kind of proximity).
    static ProximityKey make(const BaseProximity::SPtr& p) {
        ProximityKey key;
        if (p == nullptr) return key;
        key.type = p->getProximityType();
        switch (key.type) {
            case ProximityType::Point: {
                auto* prox = static_cast<PointProximity*>(p.get());
                key.ok = key.addVertex(prox->element()->getP0());
                break;
            }
            case ProximityType::Edge: {
                auto* prox = static_cast<EdgeProximity*>(p.get());
                auto elmt = prox->element();
                key.ok = key.addVertex(elmt->getP0()) && key.addVertex(elmt->getP1());
                break;
            }
            case ProximityType::HermiteEdge: {
                auto* prox = static_cast<HermiteEdgeProximity*>(p.get());
                auto elmt = prox->element();
                key.ok = key.addVertex(elmt->getP0()) && key.addVertex(elmt->getP1());
                break;
            }
            case ProximityType::Triangle: {
                auto* prox = static_cast<TriangleProximity*>(p.get());
                auto elmt = prox->element();
                key.ok = key.addVertex(elmt->getP0()) && key.addVertex(elmt->getP1()) && key.addVertex(elmt->getP2());
                break;
            }
            case ProximityType::Mechanical: {
                key.ok = key.addVertex(p);
                break;
            }
            default:
                break;
        }
        return key;
    }

private:
    bool addVertex(const BaseProximity::SPtr& vertex) {
        if (count >= MaxVertices || vertex == nullptr) return false;
        if (auto* m = dynamic_cast<MechanicalProximity<sofa::defaulttype::Vec3Types>*>(vertex.get())) {
            geometry[count] = m->getGeometry();
            index[count++] = m->getPId();
            return true;
        }
        if (auto* m = dynamic_cast<MechanicalProximity<sofa::defaulttype::Rigid3Types>*>(vertex.get())) {
            geometry[count] = m->getGeometry();
            index[count++] = m->getPId();
            return true;
        }
        return false;
    }
};

/*!
 * \brief Matches the pairs of a DetectionOutput with those of the previous call: the base of every method that keeps
 * something per contact between two steps (warm start of the forces, AVBD multipliers and stiffnesses, lagged
 * friction).
 *
 * Two levels of matching:
 *  - exact: same key for both proximities (same rod element AND same element of the surface);
 *  - coarse: same key for the first proximity only (same rod element; the contact moved to a neighbour triangle).
 * Pairs that share a key (several samples per element) are matched in order of appearance.
 * A pair whose key is invalid is never matched.
 */
class PairMatcher {
public:
    static constexpr int NoMatch = -1;

    /// Compare `output` with the output given to the previous call, then remember it.
    template <class OUTPUT>
    void update(const OUTPUT& output) {
        const unsigned n = output.size();
        std::vector<Entry> current(n);
        for (unsigned i = 0; i < n; i++) {
            current[i].from = ProximityKey::make(output[i].first);
            current[i].to = ProximityKey::make(output[i].second);
        }
        std::unordered_map<Pair, std::vector<int>, PairHash> exactIndex;
        std::unordered_map<ProximityKey, std::vector<int>, KeyHash> coarseIndex;
        for (unsigned j = 0; j < m_previous.size(); j++) {
            if (m_previous[j].from.valid() && m_previous[j].to.valid())
                exactIndex[Pair{m_previous[j].from, m_previous[j].to}].push_back(static_cast<int>(j));
            if (m_previous[j].from.valid()) coarseIndex[m_previous[j].from].push_back(static_cast<int>(j));
        }
        std::vector<bool> taken(m_previous.size(), false);
        m_exact.assign(n, NoMatch);
        m_coarse.assign(n, NoMatch);
        m_exactCount = m_coarseCount = 0;
        for (unsigned i = 0; i < n; i++) {
            if (!current[i].from.valid() || !current[i].to.valid()) continue;
            auto it = exactIndex.find(Pair{current[i].from, current[i].to});
            if (it == exactIndex.end()) continue;
            for (int j : it->second) {
                if (taken[j]) continue;
                taken[j] = true;
                m_exact[i] = j;
                m_exactCount++;
                break;
            }
        }
        for (unsigned i = 0; i < n; i++) {
            if (m_exact[i] != NoMatch || !current[i].from.valid()) continue;
            auto it = coarseIndex.find(current[i].from);
            if (it == coarseIndex.end()) continue;
            for (int j : it->second) {
                if (taken[j]) continue;
                taken[j] = true;
                m_coarse[i] = j;
                m_coarseCount++;
                break;
            }
        }
        m_count = n;
        m_previousCount = static_cast<unsigned>(m_previous.size());
        m_previous = std::move(current);
    }

    void clear() {
        m_previous.clear();
        m_exact.clear();
        m_coarse.clear();
        m_count = m_previousCount = m_exactCount = m_coarseCount = 0;
    }

    /// Number of pairs of the last output / of the one before.
    unsigned count() const {
        return m_count;
    }
    unsigned previousCount() const {
        return m_previousCount;
    }
    /// Pairs matched exactly / only by their first proximity.
    unsigned exactCount() const {
        return m_exactCount;
    }
    unsigned coarseCount() const {
        return m_coarseCount;
    }
    /// For pair i of the last output: its index in the previous output (exact match), or NoMatch.
    int exactMatch(unsigned i) const {
        return i < m_exact.size() ? m_exact[i] : NoMatch;
    }
    /// For pair i: index in the previous output of a pair on the same first element (only if there is no exact match).
    int coarseMatch(unsigned i) const {
        return i < m_coarse.size() ? m_coarse[i] : NoMatch;
    }

private:
    struct Entry {
        ProximityKey from, to;
    };
    struct Pair {
        ProximityKey from, to;
        bool operator==(const Pair& o) const {
            return from == o.from && to == o.to;
        }
    };
    struct PairHash {
        std::size_t operator()(const Pair& p) const {
            return p.from.hash() * 31u + p.to.hash();
        }
    };
    struct KeyHash {
        std::size_t operator()(const ProximityKey& k) const {
            return k.hash();
        }
    };

    std::vector<Entry> m_previous;
    std::vector<int> m_exact, m_coarse;
    unsigned m_count = 0, m_previousCount = 0, m_exactCount = 0, m_coarseCount = 0;
};

}  // namespace sofa::collisionalgorithm
