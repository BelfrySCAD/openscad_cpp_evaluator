#include "openscad_cpp_evaluator/mesh_check.hpp"

#include "openscad_cpp_evaluator/always.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <cmath>
#include <map>
#include <set>
#include <unordered_map>
#include <vector>

namespace oscadeval {
namespace {

using Vert = uint32_t;
using Edge = std::pair<Vert, Vert>;

Edge undirected(Vert a, Vert b) { return {std::min(a, b), std::max(a, b)}; }

// An undirected edge as one integer, so a set of them can be a sorted vector
// searched by binary search rather than a node-per-edge tree.
uint64_t edgeKey(Edge e) { return (static_cast<uint64_t>(e.first) << 32) | e.second; }

template <typename M>
size_t triCount(const M& m) { return m.triVerts.size() / 3; }

template <typename M>
void triVerts(const M& m, size_t t, Vert out[3]) {
    out[0] = m.triVerts[t * 3];
    out[1] = m.triVerts[t * 3 + 1];
    out[2] = m.triVerts[t * 3 + 2];
}

// Values per vertex: a position at least, whatever an unfinished mesh says.
template <typename M>
size_t strideOf(const M& m) { return std::max<size_t>(m.numProp, 3); }

template <typename M>
size_t vertCount(const M& m) { return m.vertProperties.size() / strideOf(m); }

// Position of vertex v, whatever the stride happens to be.
template <typename M>
void pos(const M& m, Vert v, double out[3]) {
    for (int i = 0; i < 3; ++i) out[i] = m.vertProperties[v * strideOf(m) + i];
}

// A face naming a vertex past the last. It has no position, so it can take
// part in nothing.
template <typename M>
bool missesAVertex(const M& m, size_t t) {
    const size_t n = vertCount(m);
    return m.triVerts[t * 3] >= n || m.triVerts[t * 3 + 1] >= n || m.triVerts[t * 3 + 2] >= n;
}

// A face naming the same vertex twice. Its "edges" include a self-edge, so
// it cannot take part in the topology at all.
template <typename M>
bool repeatsAVertex(const M& m, size_t t) {
    Vert v[3];
    triVerts(m, t, v);
    return v[0] == v[1] || v[1] == v[2] || v[0] == v[2];
}

template <typename M>
bool degenerate(const M& m, size_t t) {
    Vert v[3];
    triVerts(m, t, v);
    if (v[0] == v[1] || v[1] == v[2] || v[0] == v[2]) return true;
    double a[3], b[3], c[3];
    pos(m, v[0], a); pos(m, v[1], b); pos(m, v[2], c);
    const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const double wx = c[0] - a[0], wy = c[1] - a[1], wz = c[2] - a[2];
    const double cx = uy * wz - uz * wy, cy = uz * wx - ux * wz, cz = ux * wy - uy * wx;
    // Twice the area. Squared, to avoid a sqrt on every face of a big mesh.
    return (cx * cx + cy * cy + cz * cz) < 1e-24;
}

// Vertices that share a position but not an index. Keyed on rounded
// coordinates, matching the welding polyhedron() already does.
template <typename M>
size_t countUnwelded(const M& m) {
    const size_t n = vertCount(m);
    const std::vector<size_t> rep = weldPoints(m.vertProperties.data(), n, strideOf(m), 1e-6);
    size_t extra = 0;
    for (size_t v = 0; v < n; ++v) extra += rep[v] != v;
    return extra;
}

// The mesh with each vertex once. Where the values beyond a position differ
// across an edge, as normals do at a corner, Manifold writes a copy of the
// vertex for each and says in mergeFromVert which vertex it is a copy of.
template <typename M>
M joinCopies(const M& m) {
    const size_t n = vertCount(m);
    std::vector<size_t> copyOf(n);
    for (size_t v = 0; v < n; ++v) copyOf[v] = v;
    for (size_t k = 0; k < std::min(m.mergeFromVert.size(), m.mergeToVert.size()); ++k)
        if (m.mergeFromVert[k] < n) copyOf[m.mergeFromVert[k]] = m.mergeToVert[k];
    M out;
    out.numProp = 3;
    std::vector<size_t> index(n, n);   // n: no such vertex
    for (size_t v = 0; v < n; ++v) {
        if (copyOf[v] != v) continue;
        index[v] = vertCount(out);
        for (int i = 0; i < 3; ++i) out.vertProperties.push_back(m.vertProperties[v * strideOf(m) + i]);
    }
    for (const auto v : m.triVerts) out.triVerts.push_back(v < n && copyOf[v] < n ? index[copyOf[v]] : n);
    return out;
}

// The faces around `v`, as (prev, next) pairs on the opposite edge. The link
// is one cycle when following those pairs from any starting corner visits
// all of them; more than one walk means the surface pinches at v.
//
// `vertTris` is CSR: the triangles around vertex v are
// vertTriList[vertTriStart[v] .. vertTriStart[v+1]).
//
// Every buffer here is hoisted out of the loop and cleared per vertex. The
// straightforward spelling -- an unordered_map of vectors for the link and a
// std::set for the walk, both built fresh per vertex -- allocated on the
// order of a dozen blocks for each of a mesh's vertices, millions of them on
// a 200K-triangle model, to answer a question about roughly six neighbours.
// Same reason the edge and face counts below collect flat and sort; see
// their comment.
template <typename M>
size_t countPinched(const M& m,
                    const std::vector<size_t>& vertTriStart,
                    const std::vector<size_t>& vertTriList) {
    size_t pinched = 0;
    const size_t nVerts = vertTriStart.size() - 1;

    std::vector<size_t> parent;     // union-find over the distinct neighbours of v
    std::vector<std::pair<uint32_t, uint32_t>> edges;

    // Which neighbour of v each vertex is, and the v that was said for. Not a
    // scan of the neighbours: the tip of a finely divided cone has as many as
    // the cone has faces, and that took seconds.
    std::vector<uint32_t> indexAt(nVerts), saidFor(nVerts, UINT32_MAX);
    const auto indexOf = [&](Vert w, Vert v) -> uint32_t {
        if (saidFor[w] != v) {
            saidFor[w] = v;
            indexAt[w] = static_cast<uint32_t>(parent.size());
            parent.push_back(parent.size());
        }
        return indexAt[w];
    };
    const auto find = [&](size_t i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];   // path halving
            i = parent[i];
        }
        return i;
    };

    for (Vert v = 0; v < nVerts; ++v) {
        const size_t begin = vertTriStart[v], end = vertTriStart[v + 1];
        if (end - begin < 2) continue;
        parent.clear();
        edges.clear();
        for (size_t k = begin; k < end; ++k) {
            Vert w[3];
            triVerts(m, vertTriList[k], w);
            Vert a = 0, b = 0;
            int found = 0;
            for (int i = 0; i < 3; ++i) {
                if (w[i] == v) continue;
                (found++ == 0 ? a : b) = w[i];
            }
            edges.emplace_back(indexOf(a, v), indexOf(b, v));
        }
        // Undirected, so a reversed neighbour still links up -- winding is
        // checked separately and should not show up as a pinch too.
        for (const auto& e : edges) {
            const size_t ra = find(e.first), rb = find(e.second);
            if (ra != rb) parent[ra] = rb;
        }
        size_t components = 0;
        for (size_t i = 0; i < parent.size(); ++i) {
            if (find(i) == i) ++components;
        }
        if (components > 1) ++pinched;
    }
    return pinched;
}

}  // namespace

std::string MeshDiagnosis::summary() const {
    std::vector<std::string> parts;
    auto add = [&](size_t n, const char* one, const char* many) {
        if (n) parts.push_back(std::to_string(n) + " " + (n == 1 ? one : many));
    };
    add(boundaryEdges, "boundary edge", "boundary edges");
    add(nonManifoldEdges, "non-manifold edge", "non-manifold edges");
    add(pinchedVertices, "pinched vertex", "pinched vertices");
    add(inconsistentEdges, "inconsistently wound edge", "inconsistently wound edges");
    add(degenerateFaces, "degenerate face", "degenerate faces");
    add(duplicateFaces, "duplicate face", "duplicate faces");
    add(unweldedVertices, "unwelded vertex", "unwelded vertices");
    add(missingVertexFaces, "face naming a missing vertex", "faces naming a missing vertex");
    std::string out;
    for (size_t i = 0; i < parts.size(); ++i) {
        if (i) out += ", ";
        out += parts[i];
    }
    return out;
}

template <typename M>
MeshDiagnosis checkMesh(const M& mesh) {
    if (!mesh.mergeFromVert.empty()) return checkMesh(joinCopies(mesh));
    MeshDiagnosis d;
    const size_t tris = triCount(mesh);
    const size_t nVerts = vertCount(mesh);

    // Directed uses per undirected edge. Directions are what distinguish a
    // consistently wound pair (a->b and b->a) from two faces wound the same
    // way (a->b twice), which an undirected count cannot see.
    // Collected flat and sorted afterwards rather than inserted into a
    // std::map/std::set, which allocated a tree node per EDGE and per FACE --
    // on a 295K-triangle model that is ~885,000 plus ~295,000 allocations to
    // compute a handful of counters. Same reason as stripSlivers' own edge
    // index below; see its comment for the measurement.
    std::vector<std::pair<uint64_t, bool>> uses;   // {undirected edge, traversed a->b}
    uses.reserve(tris * 3);
    std::vector<std::array<Vert, 3>> seenFaces;    // sorted-corner triples, deduplicated below
    seenFaces.reserve(tris);

    // The triangles around each vertex, CSR rather than a vector per vertex:
    // one inner vector per vertex is an allocation per vertex, and they are
    // only ever read back as a flat run. Counted here, filled after the scan.
    std::vector<size_t> vertTriStart(nVerts + 1, 0);
    std::vector<size_t> vertTriList;
    vertTriList.reserve(tris * 3);

    for (size_t t = 0; t < tris; ++t) {
        if (missesAVertex(mesh, t)) {
            ++d.missingVertexFaces;
            continue;
        }
        if (degenerate(mesh, t)) ++d.degenerateFaces;
        // Counted, but NOT removed from the topology. A zero-area triangle
        // is still a face with three edges, and dropping it leaves those
        // edges with one face each -- which then reads as a hole that is
        // not there. A level-4 Menger sponge is manifold with every face
        // present and reported 722 boundary edges without them.
        //
        // A face naming the same vertex twice is different: its self-edge
        // cannot be matched by anything, so it genuinely has to go.
        if (repeatsAVertex(mesh, t)) continue;
        Vert v[3];
        triVerts(mesh, t, v);

        std::array<Vert, 3> sorted{v[0], v[1], v[2]};
        std::sort(sorted.begin(), sorted.end());
        seenFaces.push_back(sorted);

        for (int i = 0; i < 3; ++i) {
            ++vertTriStart[v[i] + 1];
            const Vert a = v[i], b = v[(i + 1) % 3];
            uses.emplace_back(edgeKey(undirected(a, b)), a < b);
        }
    }

    for (size_t i = 0; i < nVerts; ++i) vertTriStart[i + 1] += vertTriStart[i];
    vertTriList.resize(vertTriStart[nVerts]);
    {
        std::vector<size_t> fill(vertTriStart.begin(), vertTriStart.end() - 1);
        for (size_t t = 0; t < tris; ++t) {
            if (missesAVertex(mesh, t) || repeatsAVertex(mesh, t)) continue;   // skipped above too
            Vert v[3];
            triVerts(mesh, t, v);
            for (int i = 0; i < 3; ++i) {
                vertTriList[fill[v[i]]++] = t;
            }
        }
    }

    // A face seen N times is N-1 duplicates, which is what insert().second
    // counted one at a time.
    std::sort(seenFaces.begin(), seenFaces.end());
    for (size_t i = 1; i < seenFaces.size(); ++i) {
        if (seenFaces[i] == seenFaces[i - 1]) ++d.duplicateFaces;
    }

    std::sort(uses.begin(), uses.end());
    for (size_t i = 0; i < uses.size();) {
        size_t j = i;
        int forward = 0, backward = 0;
        while (j < uses.size() && uses[j].first == uses[i].first) {
            (uses[j].second ? forward : backward)++;
            ++j;
        }
        const int total = forward + backward;
        if (total == 1) {
            ++d.boundaryEdges;
        } else if (total > 2) {
            ++d.nonManifoldEdges;
        } else if (forward != 1) {
            // Two faces, but both traverse the edge the same way round.
            ++d.inconsistentEdges;
        }
        i = j;
    }

    d.pinchedVertices = countPinched(mesh, vertTriStart, vertTriList);
    d.unweldedVertices = countUnwelded(mesh);
    return d;
}

std::string MeshRepairReport::summary() const {
    std::vector<std::string> parts;
    auto add = [&](size_t n, const std::string& text) {
        if (n) parts.push_back(std::to_string(n) + " " + text);
    };
    add(weldedVertices, weldedVertices == 1 ? "vertex welded" : "vertices welded");
    add(droppedDegenerate, droppedDegenerate == 1 ? "degenerate face dropped"
                                                  : "degenerate faces dropped");
    add(droppedDuplicate, droppedDuplicate == 1 ? "duplicate face dropped"
                                                : "duplicate faces dropped");
    add(reversedFaces, reversedFaces == 1 ? "face re-wound" : "faces re-wound");
    add(splitVertices, splitVertices == 1 ? "pinched vertex split"
                                          : "pinched vertices split");
    if (filledHoles) {
        parts.push_back(std::to_string(filledHoles)
                        + (filledHoles == 1 ? " hole filled (" : " holes filled (")
                        + std::to_string(filledTriangles) + " triangles)");
    }
    add(strippedSlivers, strippedSlivers == 1 ? "zero-area face stripped"
                                              : "zero-area faces stripped");
    add(unfilledHoles, unfilledHoles == 1 ? "hole left open" : "holes left open");
    std::string out;
    for (size_t i = 0; i < parts.size(); ++i) {
        if (i) out += ", ";
        out += parts[i];
    }
    return out;
}

namespace {

// Merge vertices that share a position. Everything downstream depends on
// this: unwelded duplicates split one shared edge into two boundary edges,
// so a mesh that is really closed reads as full of holes until it is done.
template <typename M>
std::vector<Vert> weldMap(const M& m, size_t& welded, double tolerance) {
    const size_t n = vertCount(m);
    const std::vector<size_t> rep = weldPoints(m.vertProperties.data(), n, strideOf(m), tolerance);
    std::vector<Vert> remap(n);
    welded = 0;
    for (size_t v = 0; v < n; ++v) {
        remap[v] = static_cast<Vert>(rep[v]);
        welded += rep[v] != v;
    }
    return remap;
}

// Boundary loops, as ordered vertex rings. Each boundary edge belongs to
// exactly one, so following them from any start returns to it -- except
// where three faces share an edge, or the surface cannot be wound one way.
// A walk that ends there is counted in `open`: closing it off fills some of
// the hole, with three corners or more, but never all of it.
std::vector<std::vector<Vert>> boundaryLoops(const std::vector<std::array<Vert, 3>>& tris, size_t& open) {
    // Every edge, sorted, so "used exactly once" is a run of length one --
    // the same answer the std::map<Edge,int> gave, without a tree node per
    // edge. `next` stays a multimap: boundary edges are a handful even on a
    // badly broken mesh, and it is erased from while being traversed.
    std::vector<uint64_t> edges;
    edges.reserve(tris.size() * 3);
    for (const auto& t : tris) {
        for (int i = 0; i < 3; ++i) edges.push_back(edgeKey(undirected(t[i], t[(i + 1) % 3])));
    }
    std::sort(edges.begin(), edges.end());
    const auto usedOnce = [&edges](uint64_t key) {   // key is one of them
        const auto lo = std::lower_bound(edges.begin(), edges.end(), key);
        return lo + 1 == edges.end() || *(lo + 1) != key;
    };

    std::multimap<Vert, Vert> next;      // directed, along the boundary
    for (const auto& t : tris) {
        for (int i = 0; i < 3; ++i) {
            const Vert a = t[i], b = t[(i + 1) % 3];
            // A boundary edge is walked backwards to close the hole: the
            // filling faces must wind against the face that owns the edge.
            if (usedOnce(edgeKey(undirected(a, b)))) next.emplace(b, a);
        }
    }
    std::vector<std::vector<Vert>> loops;
    while (!next.empty()) {
        std::vector<Vert> loop;
        Vert start = next.begin()->first;
        Vert cur = start;
        do {
            auto it = next.find(cur);
            if (it == next.end()) break;      // dangling: not a closed ring
            Vert nxt = it->second;
            next.erase(it);
            loop.push_back(cur);
            cur = nxt;
        } while (cur != start);
        if (cur != start) ++open;
        if (loop.size() >= 3) loops.push_back(std::move(loop));
    }
    return loops;
}

}  // namespace

template <typename M>
M repairMesh(const M& mesh, MeshRepairReport& report, double tolerance) {
    report = MeshRepairReport{};
    M out = mesh;

    // 1. Weld. Must come first -- it decides which edges are shared, and
    //    every later step reads the edge map.
    size_t welded = 0;
    const std::vector<Vert> remap = weldMap(mesh, welded, tolerance);
    report.weldedVertices = welded;

    // Remap every face, then find the duplicates by sorting rather than by
    // inserting each into a std::set -- one tree node per face otherwise.
    // "First occurrence wins" survives because the sort carries the face
    // index and every later member of a run is what gets marked.
    const size_t nTris = triCount(mesh);
    std::vector<std::array<Vert, 3>> remapped(nTris);
    std::vector<char> isDegenerate(nTris, 0), isDuplicate(nTris, 0);
    std::vector<std::pair<std::array<Vert, 3>, size_t>> byShape;
    byShape.reserve(nTris);
    for (size_t t = 0; t < nTris; ++t) {
        if (missesAVertex(mesh, t)) {
            isDegenerate[t] = 1;
            continue;
        }
        Vert v[3];
        triVerts(mesh, t, v);
        std::array<Vert, 3> f{remap[v[0]], remap[v[1]], remap[v[2]]};
        remapped[t] = f;
        // 2. Degenerate faces, now that welding has collapsed slivers into
        //    repeated indices.
        if (f[0] == f[1] || f[1] == f[2] || f[0] == f[2]) {
            isDegenerate[t] = 1;
            continue;
        }
        std::array<Vert, 3> sorted = f;
        std::sort(sorted.begin(), sorted.end());
        byShape.emplace_back(sorted, t);
    }
    std::sort(byShape.begin(), byShape.end());
    for (size_t i = 1; i < byShape.size(); ++i) {
        if (byShape[i].first == byShape[i - 1].first) isDuplicate[byShape[i].second] = 1;
    }

    std::vector<std::array<Vert, 3>> tris;
    tris.reserve(nTris);
    for (size_t t = 0; t < nTris; ++t) {
        if (isDegenerate[t]) {
            ++report.droppedDegenerate;
        } else if (isDuplicate[t]) {
            ++report.droppedDuplicate;
        } else {
            tris.push_back(remapped[t]);
        }
    }

    std::vector<size_t> component;
    size_t nComponents = 0;
    std::vector<std::pair<uint64_t, size_t>> edgeTris;  // each edge with a face on it, sorted

    // 3. Orientation. Flood-fill from one face per connected component,
    //    reversing any neighbour that shares an edge in the same direction.
    //    Before filling, so the new faces are wound against a settled
    //    surface rather than a mixed one.
    {
        // Every edge really is needed here (the flood fill walks all of
        // them), so unlike stripSlivers' index this cannot be narrowed --
        // but it can stop allocating a tree node per edge. Sorted flat, then
        // searched by equal_range. Faces still come back in ascending index
        // order within an edge, which the fill's traversal order depends on.
        edgeTris.reserve(tris.size() * 3);
        for (size_t i = 0; i < tris.size(); ++i) {
            for (int e = 0; e < 3; ++e) {
                edgeTris.emplace_back(edgeKey(undirected(tris[i][e], tris[i][(e + 1) % 3])), i);
            }
        }
        std::sort(edgeTris.begin(), edgeTris.end());
        component.assign(tris.size(), SIZE_MAX);
        std::vector<char> done(tris.size(), 0);
        for (size_t seed = 0; seed < tris.size(); ++seed) {
            if (done[seed]) continue;
            const size_t comp = nComponents++;
            std::vector<size_t> stack{seed};
            done[seed] = 1;
            component[seed] = comp;
            while (!stack.empty()) {
                const size_t i = stack.back();
                stack.pop_back();
                for (int e = 0; e < 3; ++e) {
                    const Vert a = tris[i][e], b = tris[i][(e + 1) % 3];
                    const uint64_t key = edgeKey(undirected(a, b));
                    const auto lo = std::lower_bound(edgeTris.begin(), edgeTris.end(),
                                                      std::make_pair(key, size_t{0}));
                    for (auto it = lo; it != edgeTris.end() && it->first == key; ++it) {
                        const size_t j = it->second;
                        if (j == i || done[j]) continue;
                        bool sameDir = false;
                        for (int f = 0; f < 3; ++f) {
                            if (tris[j][f] == a && tris[j][(f + 1) % 3] == b) sameDir = true;
                        }
                        if (sameDir) {          // agrees with us == wound wrong
                            std::swap(tris[j][1], tris[j][2]);
                        }
                        done[j] = 1;
                        component[j] = component[i];
                        stack.push_back(j);
                    }
                }
            }
        }
    }

    // 4. Fill holes. Ear clipping would respect concavity better, but a fan
    //    from the first vertex closes the ring, which is what watertightness
    //    needs; a hole in a printable part is nearly always small.
    for (const auto& loop : boundaryLoops(tris, report.unfilledHoles)) {
        // The new faces belong with the one that borders the hole.
        const auto border = std::lower_bound(edgeTris.begin(), edgeTris.end(),
                                             std::make_pair(edgeKey(undirected(loop[0], loop[1])), size_t{0}));
        component.resize(component.size() + loop.size() - 2, component[border->second]);
        for (size_t i = 1; i + 1 < loop.size(); ++i) {
            tris.push_back({loop[0], loop[i], loop[i + 1]});
            ++report.filledTriangles;
        }
        ++report.filledHoles;
    }

    // 5. Outward. Making the winding *consistent* says nothing about which
    //    side is outside -- seeding the fill on a face that was itself
    //    reversed turns the whole component inside out. Signed volume says
    //    which way it went, and is only meaningful now that the holes are
    //    closed, so this has to come after step 4.
    if (nComponents) {
        std::vector<double> volume(nComponents, 0.0);
        for (size_t i = 0; i < tris.size(); ++i) {
            const size_t c = component[i];
            double a[3], b[3], cpt[3];
            pos(mesh, tris[i][0], a); pos(mesh, tris[i][1], b); pos(mesh, tris[i][2], cpt);
            volume[c] += (a[0] * (b[1] * cpt[2] - b[2] * cpt[1])
                          - a[1] * (b[0] * cpt[2] - b[2] * cpt[0])
                          + a[2] * (b[0] * cpt[1] - b[1] * cpt[0])) / 6.0;
        }
        for (size_t i = 0; i < tris.size(); ++i) {
            const size_t c = component[i];
            if (volume[c] < 0) std::swap(tris[i][1], tris[i][2]);
        }
    }

    // Count what actually changed rather than every intermediate flip: a
    // component that was turned inside out and then back reports nothing,
    // which is what the user sees.
    {
        auto rotated = [](std::array<Vert, 3> f) {
            // Winding is defined up to rotation, so compare canonically.
            if (f[1] < f[0] && f[1] <= f[2]) return std::array<Vert, 3>{f[1], f[2], f[0]};
            if (f[2] < f[0]) return std::array<Vert, 3>{f[2], f[0], f[1]};
            return f;
        };
        // Was two std::sets over every face -- the incoming windings and
        // their canonical rotations. One sorted, deduplicated vector answers
        // the same membership questions with no node allocations. Built from
        // `remapped`, which is every ORIGINAL face including the degenerate
        // ones the set also held.
        std::vector<std::array<Vert, 3>> canon;
        canon.reserve(remapped.size());
        for (const auto& f : remapped) canon.push_back(rotated(f));
        std::sort(canon.begin(), canon.end());
        canon.erase(std::unique(canon.begin(), canon.end()), canon.end());
        const auto known = [&canon](const std::array<Vert, 3>& f) {
            return std::binary_search(canon.begin(), canon.end(), f);
        };
        for (const auto& f : tris) {
            if (!known(rotated(f)) && known(rotated({f[0], f[2], f[1]}))) {
                ++report.reversedFaces;
            }
        }
    }

    out.triVerts.clear();
    out.triVerts.reserve(tris.size() * 3);
    for (const auto& t : tris) {
        out.triVerts.push_back(t[0]);
        out.triVerts.push_back(t[1]);
        out.triVerts.push_back(t[2]);
    }
    // runIndex/faceID describe the old triangle list; a stale one is worse
    // than none, and Manifold rebuilds what it needs.
    out.runIndex.clear();
    out.runOriginalID.clear();
    out.faceID.clear();
    out.runTransform.clear();
    out.mergeFromVert.clear();
    out.mergeToVert.clear();

    // Zero-area faces last. Welding already disposes of needles -- it
    // collapses the coincident pair, leaving a face that names a vertex
    // twice, which step 2 drops -- but a sliver whose three corners are
    // distinct and collinear survives all of the above untouched, and an
    // imported STL is exactly where those turn up.
    SliverStripReport strip;
    out = stripSlivers(out, strip);
    report.strippedSlivers = strip.removed;
    return out;
}


namespace {

// Which two corners of a zero-area face sit at the same position, if any.
// Such a face is a needle rather than a T-joint: its two long edges run
// between the same two points, so once it is gone the faces on either side
// already meet along one edge and nothing needs splitting. The coincident
// pair is merged so that is true by index as well as by position.
template <typename M>
bool coincidentPair(const M& m, const std::array<Vert, 3>& f,
                    Vert& keep, Vert& drop) {
    for (int i = 0; i < 3; ++i) {
        const Vert a = f[i], b = f[(i + 1) % 3];
        double p[3], q[3];
        pos(m, a, p); pos(m, b, q);
        if (llround(p[0] * 1e6) == llround(q[0] * 1e6)
            && llround(p[1] * 1e6) == llround(q[1] * 1e6)
            && llround(p[2] * 1e6) == llround(q[2] * 1e6)) {
            keep = std::min(a, b);
            drop = std::max(a, b);
            return true;
        }
    }
    return false;
}

// Index of the vertex opposite the longest edge -- for three collinear
// points that is the one in the middle.
template <typename M>
int middleOfCollinear(const M& m, const std::array<Vert, 3>& f) {
    double p[3][3];
    for (int i = 0; i < 3; ++i) pos(m, f[i], p[i]);
    auto d2 = [&](int a, int b) {
        double s = 0;
        for (int k = 0; k < 3; ++k) { const double d = p[a][k] - p[b][k]; s += d * d; }
        return s;
    };
    const double opp[3] = {d2(1, 2), d2(0, 2), d2(0, 1)};
    int best = 0;
    for (int i = 1; i < 3; ++i) if (opp[i] > opp[best]) best = i;
    return best;
}

}  // namespace

template <typename M>
M stripSlivers(const M& mesh, SliverStripReport& report) {
    report = SliverStripReport{};
    std::vector<std::array<Vert, 3>> tris;
    tris.reserve(triCount(mesh));
    for (size_t t = 0; t < triCount(mesh); ++t) {
        Vert v[3];
        triVerts(mesh, t, v);
        tris.push_back({v[0], v[1], v[2]});
    }

    const size_t nVerts = vertCount(mesh);

    // Removing a sliver can leave its neighbour split into pieces that are
    // themselves slivers, so this repeats. Bounded because each pass must
    // remove at least one face to continue.
    const int kMaxPasses = 12;
    for (int pass = 0; pass < kMaxPasses; ++pass) {
        std::vector<size_t> slivers;
        for (size_t i = 0; i < tris.size(); ++i) {
            const auto& f = tris[i];
            if (f[0] == f[1] || f[1] == f[2] || f[0] == f[2]) continue;  // handled elsewhere
            if (std::max({f[0], f[1], f[2]}) >= nVerts) continue;        // no such vertex: nothing to measure
            double a[3], b[3], c[3];
            pos(mesh, f[0], a); pos(mesh, f[1], b); pos(mesh, f[2], c);
            const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
            const double wx = c[0] - a[0], wy = c[1] - a[1], wz = c[2] - a[2];
            const double cx = uy * wz - uz * wy, cy = uz * wx - ux * wz, cz = ux * wy - uy * wx;
            if ((cx * cx + cy * cy + cz * cz) < 1e-24) slivers.push_back(i);
        }
        if (slivers.empty()) break;
        ++report.passes;

        // Classify every sliver up front, which also says which edges the
        // neighbour search below will actually ask about: a needle asks about
        // none, and every other sliver asks about exactly its own long edge.
        std::vector<char> isNeedle(slivers.size(), 0);
        std::vector<Vert> keepOf(slivers.size(), 0), dropOf(slivers.size(), 0);
        std::vector<int> midOf(slivers.size(), -1);
        std::vector<uint64_t> wanted;
        wanted.reserve(slivers.size());
        for (size_t k = 0; k < slivers.size(); ++k) {
            const auto& f = tris[slivers[k]];
            Vert keep = 0, drop = 0;
            if (coincidentPair(mesh, f, keep, drop)) {
                isNeedle[k] = 1;
                keepOf[k] = keep;
                dropOf[k] = drop;
                continue;
            }
            const int mid = middleOfCollinear(mesh, f);
            midOf[k] = mid;
            wanted.push_back(edgeKey(undirected(f[(mid + 1) % 3], f[(mid + 2) % 3])));
        }
        std::sort(wanted.begin(), wanted.end());
        wanted.erase(std::unique(wanted.begin(), wanted.end()), wanted.end());

        // Which face owns each edge, so a sliver's long-edge neighbour can be
        // found. Rebuilt per pass: splitting changes it.
        //
        // Only the edges collected above, NOT all of them. This used to be a
        // std::map over every edge of every triangle -- three node
        // allocations per face, ~885,000 of them per pass on a 295K-triangle
        // model -- to answer a few thousand lookups. It was 23% of the entire
        // run of a real assembly (snappy-reprap's full_assembly.scad), the
        // single largest cost in the process, evaluator and CSG included.
        // A sorted vector of the wanted edges plus one linear scan does the
        // same job with no per-edge allocation at all. Owners still arrive in
        // ascending triangle order, which the neighbour choice below depends
        // on for its result to be reproducible.
        std::vector<std::vector<size_t>> ownersOf(wanted.size());
        if (!wanted.empty()) {
            for (size_t i = 0; i < tris.size(); ++i) {
                for (int e = 0; e < 3; ++e) {
                    const uint64_t key = edgeKey(undirected(tris[i][e], tris[i][(e + 1) % 3]));
                    const auto it = std::lower_bound(wanted.begin(), wanted.end(), key);
                    if (it != wanted.end() && *it == key) {
                        ownersOf[static_cast<size_t>(it - wanted.begin())].push_back(i);
                    }
                }
            }
        }

        std::vector<char> isSliver(tris.size(), 0);
        for (size_t i : slivers) isSliver[i] = 1;

        std::vector<char> dead(tris.size(), 0);
        std::vector<std::array<Vert, 3>> added;
        // Needle corners to fold together, each onto a lower one: a
        // union-find, since any number of corners can sit at one point.
        std::map<Vert, Vert> merge;
        const auto resolve = [&merge](Vert v) {
            while (true) {
                const auto to = merge.find(v);
                if (to == merge.end()) return v;
                const auto next = merge.find(to->second);
                if (next != merge.end()) to->second = next->second;  // path halving
                v = to->second;
            }
        };
        for (size_t k = 0; k < slivers.size(); ++k) {
            const size_t si = slivers[k];
            if (dead[si]) continue;
            const auto f = tris[si];

            // A needle: two corners at one point. Nothing to restitch --
            // the faces on either side already share an edge positionally,
            // and merging the pair makes them share it by index too.
            if (isNeedle[k]) {
                const Vert p = resolve(keepOf[k]), q = resolve(dropOf[k]);
                dead[si] = 1;
                if (p != q) merge[std::max(p, q)] = std::min(p, q);
                ++report.removed;
                ++report.needles;
                continue;
            }

            const int mid = midOf[k];
            const Vert m = f[mid], a = f[(mid + 1) % 3], b = f[(mid + 2) % 3];

            // The neighbour across the long edge a-b, which is the one the
            // middle vertex now sits inside.
            // Prefer a neighbour that is not itself a sliver. Two slivers
            // sharing their long edge are each other's only candidate, and
            // splitting one into the other just moves the problem around --
            // a level-4 Menger sponge has exactly one such pair, and it was
            // what stopped the last two from ever clearing.
            size_t nb = SIZE_MAX, fallback = SIZE_MAX;
            const uint64_t longEdge = edgeKey(undirected(a, b));
            const auto wIt = std::lower_bound(wanted.begin(), wanted.end(), longEdge);
            if (OSCAD_NEVER(wIt == wanted.end() || *wIt != longEdge)) {  // collected above, from the same corners
                ++report.leftBehind;
                continue;
            }
            for (size_t cand : ownersOf[static_cast<size_t>(wIt - wanted.begin())]) {
                if (cand == si || dead[cand]) continue;
                if (isSliver[cand]) {
                    if (fallback == SIZE_MAX) fallback = cand;
                    continue;
                }
                nb = cand;
                break;
            }
            // A non-sliver neighbour is preferred but not required. Two
            // slivers sharing their long edge are each other's only
            // candidate -- a level-4 Menger sponge has one such pair, and
            // refusing to split into a sliver leaves them forever. Splitting
            // into one still makes progress, because the halves are smaller
            // and the next pass reconsiders them.
            if (nb == SIZE_MAX) nb = fallback;
            if (nb == SIZE_MAX) { ++report.leftBehind; continue; }

            // Split the neighbour at m, keeping its winding: the edge a-b
            // appears in it in some direction, and the two pieces must
            // traverse it the same way round.
            const auto& n = tris[nb];
            int e = 0;
            while (OSCAD_ALWAYS(e < 3) && edgeKey(undirected(n[e], n[(e + 1) % 3])) != longEdge) ++e;
            if (OSCAD_NEVER(e == 3)) {  // ownersOf lists only faces with this edge
                ++report.leftBehind;
                continue;
            }
            const Vert x = n[e], y = n[(e + 1) % 3], apex = n[(e + 2) % 3];

            dead[si] = 1;
            dead[nb] = 1;
            added.push_back({x, m, apex});
            added.push_back({m, y, apex});
            ++report.removed;
            ++report.restitched;
        }

        std::vector<std::array<Vert, 3>> next;
        next.reserve(tris.size() + added.size());
        for (size_t i = 0; i < tris.size(); ++i) {
            if (dead[i]) continue;
            const auto& f = tris[i];
            next.push_back({resolve(f[0]), resolve(f[1]), resolve(f[2])});
        }
        for (const auto& f : added) {
            next.push_back({resolve(f[0]), resolve(f[1]), resolve(f[2])});
        }
        if (next.size() == tris.size() && added.empty()) break;
        tris.swap(next);
    }

    M out = mesh;
    out.triVerts.clear();
    out.triVerts.reserve(tris.size() * 3);
    for (const auto& f : tris) {
        out.triVerts.push_back(f[0]);
        out.triVerts.push_back(f[1]);
        out.triVerts.push_back(f[2]);
    }
    // These describe the old triangle list; a stale one is worse than none.
    out.runIndex.clear();
    out.runOriginalID.clear();
    out.faceID.clear();
    out.runTransform.clear();
    return out;
}


template <typename T>
std::vector<size_t> weldPoints(const T* data, size_t n, size_t stride, double tolerance) {
    std::vector<size_t> parent(n);
    for (size_t i = 0; i < n; ++i) parent[i] = i;
    auto find = [&](size_t v) {
        while (parent[v] != v) v = parent[v] = parent[parent[v]];
        return v;
    };
    // The lower index stays the root, so each point maps to the lowest it welds to.
    auto unite = [&](size_t a, size_t b) {
        a = find(a);
        b = find(b);
        if (a != b) parent[std::max(a, b)] = std::min(a, b);
    };

    // Grid key plus the point it came from, sorted so that one cell is a
    // run. Sorting rather than a map: one allocation, not a tree or hash
    // node per vertex (~885,000 of them for a 295K-triangle import).
    struct Keyed {
        int64_t k[3];
        size_t v;
        bool operator<(const Keyed& o) const {
            for (int a = 0; a < 3; ++a)
                if (k[a] != o.k[a]) return k[a] < o.k[a];
            return v < o.v;
        }
    };
    const bool exact = !(tolerance > 0.0);
    const double inv = exact ? 0.0 : 1.0 / tolerance;
    // How near a cell boundary a point must be to be compared with the
    // next cell's points. Well above rounding noise, well below a grid
    // step, and rare enough (~6% of points) to cost nothing.
    constexpr double kNear = 1.0 / 64;
    std::vector<Keyed> keyed(n);
    std::vector<std::pair<size_t, std::array<int, 3>>> leaning;  // (point, which way per axis)
    for (size_t i = 0; i < n; ++i) {
        const T* p = data + i * stride;
        std::array<int, 3> lean{};
        for (int a = 0; a < 3; ++a) {
            if (exact) {
                const double c = static_cast<double>(p[a]) + 0.0;  // -0 and 0 are one position
                std::memcpy(&keyed[i].k[a], &c, sizeof c);
                continue;
            }
            const double s = p[a] * inv;
            // Too far out for its cell to have a number (or NaN): doubles are
            // sparser than cells there, so it welds to its equals only. Its
            // bits are no number a nearer cell has.
            if (!(std::abs(s) < 0x1p60)) {
                std::memcpy(&keyed[i].k[a], &s, sizeof s);
                continue;
            }
            keyed[i].k[a] = std::llround(s);
            const double f = s - static_cast<double>(keyed[i].k[a]);  // in [-0.5, 0.5]
            lean[a] = f > 0.5 - kNear ? 1 : f < -0.5 + kNear ? -1 : 0;
        }
        keyed[i].v = i;
        if (lean[0] || lean[1] || lean[2]) leaning.push_back({i, lean});
    }
    std::vector<Keyed> sorted = keyed;
    std::sort(sorted.begin(), sorted.end());
    for (size_t i = 1; i < n; ++i)
        if (std::equal(sorted[i].k, sorted[i].k + 3, sorted[i - 1].k)) unite(sorted[i - 1].v, sorted[i].v);

    // Across a boundary: each cell the point leans toward, by each subset
    // of the axes it leans on, compared point by point.
    const double reach = 2 * kNear * tolerance;
    for (const auto& [i, lean] : leaning) {
        const T* p = data + i * stride;
        for (int mask = 1; mask < 8; ++mask) {
            Keyed probe{{keyed[i].k[0], keyed[i].k[1], keyed[i].k[2]}, 0};
            bool any = true;
            for (int a = 0; a < 3; ++a) {
                if (!(mask & (1 << a))) continue;
                if (!lean[a]) { any = false; break; }
                probe.k[a] += lean[a];
            }
            if (!any) continue;
            for (auto it = std::lower_bound(sorted.begin(), sorted.end(), probe);
                 it != sorted.end() && std::equal(it->k, it->k + 3, probe.k); ++it) {
                const T* q = data + it->v * stride;
                if (std::abs(p[0] - q[0]) <= reach && std::abs(p[1] - q[1]) <= reach
                    && std::abs(p[2] - q[2]) <= reach)
                    unite(i, it->v);
            }
        }
    }

    std::vector<size_t> rep(n);
    for (size_t i = 0; i < n; ++i) rep[i] = find(i);
    return rep;
}


// Instantiated for both precisions: MeshGL for the paths that are float by
// nature (STL, the renderer), MeshGL64 wherever the caller still has its
// real coordinates. Keeping the definitions in this file, rather than the
// header, keeps compile times where they were.
template MeshDiagnosis checkMesh<manifold::MeshGL>(const manifold::MeshGL&);
template MeshDiagnosis checkMesh<manifold::MeshGL64>(const manifold::MeshGL64&);
template manifold::MeshGL repairMesh<manifold::MeshGL>(const manifold::MeshGL&, MeshRepairReport&, double);
template manifold::MeshGL64 repairMesh<manifold::MeshGL64>(const manifold::MeshGL64&, MeshRepairReport&, double);
template manifold::MeshGL stripSlivers<manifold::MeshGL>(const manifold::MeshGL&, SliverStripReport&);
template manifold::MeshGL64 stripSlivers<manifold::MeshGL64>(const manifold::MeshGL64&, SliverStripReport&);
template std::vector<size_t> weldPoints<float>(const float*, size_t, size_t, double);
template std::vector<size_t> weldPoints<double>(const double*, size_t, size_t, double);

}  // namespace oscadeval
