#include "openscad_cpp_evaluator/colored_body.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace oscadeval {

Value colorToValue(const std::optional<std::array<double, 4>>& color) {
    if (!color) return Value{};
    std::vector<Value> items = {Value{(*color)[0]}, Value{(*color)[1]}, Value{(*color)[2]}, Value{(*color)[3]}};
    return Value{makeList(std::move(items))};
}

std::optional<std::array<float, 4>> valueToColor(const Value& v) {
    const ListPtr* l = std::get_if<ListPtr>(&v);
    if (!l || !*l || (*l)->items.size() != 4) return std::nullopt;
    std::array<float, 4> c{};
    for (int i = 0; i < 4; ++i) {
        const double* d = std::get_if<double>(&(*l)->items[static_cast<size_t>(i)]);
        if (!d) return std::nullopt;
        c[static_cast<size_t>(i)] = static_cast<float>(*d);
    }
    return c;
}

// kTopLevel2dHeight (colored_body.hpp), the default slab height: the
// reference extrudes a 2D shape to exactly 1 unit for preview -- measured
// against OpenSCAD at three camera tilts (60/70/80 degrees), which put it at
// 0.92/1.00/0.99, the 60 being pixel-rounding on the shallowest angle. Ours
// was 1e-3, which reads as a flat silhouette with no visible edge and, more
// annoyingly, gives --viewall a different bounding box to fit, so every 2D
// docs image came out at a different scale from the published one.

std::vector<ColoredBody> toRenderableBodies(const std::vector<ColoredBody>& bodies, double flatHeight) {
    std::vector<ColoredBody> out;
    out.reserve(bodies.size());
    for (const ColoredBody& cb : bodies) {
        if (!cb.body && cb.section) {
            ColoredBody flat;
            flat.body = manifold::Manifold::Extrude(cb.section->ToPolygons(), flatHeight);
            if (cb.sectionId && !flat.body->IsEmpty()) {
                // One run carrying the section's own ID, so a click on the
                // slab finds the node that built the shape (see
                // ColoredBody::sectionId). Manifold keeps a MeshGL's
                // runOriginalID when it is given one.
                // MeshGL64: rebuilt below, and float32 would move every vertex.
                manifold::MeshGL64 mesh = flat.body->GetMeshGL64();
                mesh.runOriginalID = {*cb.sectionId};
                mesh.runIndex = {0, mesh.triVerts.size()};
                mesh.runTransform.clear();
                mesh.faceID.clear();
                flat.body = manifold::Manifold(mesh);
            }
            // Put it back where the transforms a CrossSection could not
            // hold would have placed it -- a Z offset, a rotation out of
            // the plane. See ColoredBody::sectionXform.
            flat.body = flat.body->Transform(cb.sectionXform);
            flat.color = cb.color;
            flat.flatPreview = true;
            // Carried, not consumed: the 2D writers (writeSvg) need the
            // contours, and every caller that exports goes through this
            // conversion first -- the Python binding hands ONE body list to
            // both the renderer and export. Dropping it here made an SVG
            // export of any 2D script impossible from Python.
            flat.section = cb.section;
            flat.sectionXform = cb.sectionXform;
            flat.role = cb.role;
            flat.exportName = cb.exportName;
            flat.exportOwners = cb.exportOwners;
            out.push_back(std::move(flat));
        } else {
            out.push_back(cb);
        }
    }
    return out;
}

manifold::mat2x3 projectTo2d(const manifold::mat3x4& m) {
    return manifold::mat2x3(manifold::vec2(m[0].x, m[0].y), manifold::vec2(m[1].x, m[1].y),
                            manifold::vec2(m[3].x, m[3].y));
}

bool transformSection(manifold::CrossSection& cs, const manifold::mat3x4& m) {
    const manifold::mat2x3 p = projectTo2d(m);
    // A singular 2D matrix removes the shape.
    if (p[0].x * p[1].y - p[1].x * p[0].y == 0.0) {
        cs = manifold::CrossSection();
        return false;
    }
    cs = cs.Transform(p);
    return true;
}

bool projectSectionXform(ColoredBody& b) {
    const manifold::mat3x4 ident(manifold::vec3(1, 0, 0), manifold::vec3(0, 1, 0), manifold::vec3(0, 0, 1),
                                 manifold::vec3(0, 0, 0));
    if (!b.section || b.sectionXform == ident) return true;
    const bool kept = transformSection(*b.section, b.sectionXform);
    b.sectionXform = ident;
    return kept;
}

} // namespace oscadeval

namespace oscadeval {

namespace {

struct PosHash {
    size_t operator()(const std::array<double, 3>& p) const {
        const std::hash<double> h;
        return h(p[0]) ^ (h(p[1]) * 31) ^ (h(p[2]) * 1009);
    }
};

struct CellHash {
    size_t operator()(const std::array<long long, 3>& c) const {
        return std::hash<long long>()(c[0] * 73856093LL ^ c[1] * 19349663LL ^ c[2] * 83492791LL);
    }
};

bool nearBox(const manifold::Box& a, const manifold::Box& b, double reach) {
    for (int k = 0; k < 3; ++k)
        if (a.min[k] > b.max[k] + reach || b.min[k] > a.max[k] + reach) return false;
    return true;
}

// `part` with every vertex `moves` marks (by merged vertex) moved `eps`
// along its angle-weighted vertex normal. Summed on Manifold's merged vertex
// (mergeFromVert -> mergeToVert), so the copies a property seam splits a
// position into move together and the mesh stays closed.
using PosMap = std::unordered_map<std::array<double, 3>, std::array<double, 3>, PosHash>;

manifold::Manifold growMarked(const manifold::Manifold& part, const manifold::MeshGL64& g,
                              const std::vector<uint64_t>& canon, const std::vector<char>& moves, double eps,
                              PosMap& movedFrom) {
    const size_t np = g.numProp, nv = g.NumVert();
    const auto at = [&](size_t v) {
        return manifold::vec3(g.vertProperties[v * np], g.vertProperties[v * np + 1], g.vertProperties[v * np + 2]);
    };
    std::vector<manifold::vec3> normal(nv, manifold::vec3(0.0));
    for (size_t t = 0; t < g.NumTri(); ++t) {
        const size_t v[3] = {static_cast<size_t>(g.triVerts[3 * t]), static_cast<size_t>(g.triVerts[3 * t + 1]),
                             static_cast<size_t>(g.triVerts[3 * t + 2])};
        if (!moves[canon[v[0]]] && !moves[canon[v[1]]] && !moves[canon[v[2]]]) continue;
        const manifold::vec3 face = manifold::la::cross(at(v[1]) - at(v[0]), at(v[2]) - at(v[0]));
        const double len = manifold::la::length(face);
        if (len == 0) continue;
        for (int k = 0; k < 3; ++k) {
            const manifold::vec3 a = at(v[(k + 1) % 3]) - at(v[k]), b = at(v[(k + 2) % 3]) - at(v[k]);
            const double lenA = manifold::la::length(a), lenB = manifold::la::length(b);
            if (lenA == 0 || lenB == 0) continue;
            normal[canon[v[k]]] += face / len * std::acos(std::clamp(manifold::la::dot(a, b) / (lenA * lenB), -1.0, 1.0));
        }
    }
    PosMap moveTo;
    for (size_t v = 0; v < nv; ++v) {
        if (!moves[canon[v]]) continue;
        const manifold::vec3 n = normal[canon[v]];
        const double len = manifold::la::length(n);
        if (len == 0) continue;
        const std::array<double, 3> was{g.vertProperties[v * np], g.vertProperties[v * np + 1], g.vertProperties[v * np + 2]};
        const std::array<double, 3> to{was[0] + eps * n[0] / len, was[1] + eps * n[1] / len, was[2] + eps * n[2] / len};
        moveTo[was] = to;
        movedFrom[to] = was;
    }
    if (moveTo.empty()) return part;
    manifold::Manifold grown = part.Warp([&](manifold::vec3& p) {
        auto it = moveTo.find({p.x, p.y, p.z});
        if (it != moveTo.end()) p = manifold::vec3(it->second[0], it->second[1], it->second[2]);
    });
    return grown.Status() == manifold::Manifold::Error::NoError ? grown : part;
}

// The earlier parts' triangles where a later part may meet them, bucketed on
// a grid, so a part's triangle finds the few it could lie against.
struct ContactGrid {
    struct Tri { manifold::vec3 p[3], n; double d; manifold::Box box; };
    double h;
    manifold::vec3 o;
    std::vector<Tri> tris;
    std::unordered_map<std::array<long long, 3>, std::vector<uint32_t>, CellHash> cells;
    std::vector<uint32_t> big;   // spanning too many cells: tested against every query
    static constexpr long long kBig = 4096;

    std::array<long long, 3> cell(const manifold::vec3& q) const {
        return {(long long)std::floor((q.x - o.x) / h), (long long)std::floor((q.y - o.y) / h),
                (long long)std::floor((q.z - o.z) / h)};
    }
    template <class F> bool forCells(const manifold::Box& b, F f) const {
        const auto lo = cell(b.min), hi = cell(b.max);
        if ((hi[0] - lo[0] + 1) * (hi[1] - lo[1] + 1) * (hi[2] - lo[2] + 1) > kBig) return false;
        for (long long x = lo[0]; x <= hi[0]; ++x)
            for (long long y = lo[1]; y <= hi[1]; ++y)
                for (long long z = lo[2]; z <= hi[2]; ++z) f(std::array<long long, 3>{x, y, z});
        return true;
    }
    void add(const manifold::vec3& a, const manifold::vec3& b, const manifold::vec3& c, double reach) {
        const manifold::vec3 face = manifold::la::cross(b - a, c - a);
        const double len = manifold::la::length(face);
        if (len == 0) return;
        Tri t{{a, b, c}, face / len, 0, manifold::Box(a, b)};
        t.d = manifold::la::dot(t.n, a);
        t.box.Union(c);
        t.box = manifold::Box(t.box.min - reach, t.box.max + reach);
        const uint32_t id = static_cast<uint32_t>(tris.size());
        tris.push_back(t);
        if (!forCells(t.box, [&](const auto& k) { cells[k].push_back(id); })) big.push_back(id);
    }
    // Whether a triangle with these corners lies against (coplanar with and
    // facing) one stored here. Unsure -- too big to look up -- counts as yes.
    bool touches(const manifold::vec3& a, const manifold::vec3& b, const manifold::vec3& c, double reach) const {
        const manifold::vec3 face = manifold::la::cross(b - a, c - a);
        const double len = manifold::la::length(face);
        if (len == 0) return false;
        const manifold::vec3 n = face / len;
        const double d = manifold::la::dot(n, a);
        manifold::Box box(a, b);
        box.Union(c);
        const auto against = [&](uint32_t id) {
            const Tri& t = tris[id];
            if (manifold::la::dot(n, t.n) > -0.5 || !t.box.DoesOverlap(box)) return false;
            const auto on = [&](const manifold::vec3& m, double md, const manifold::vec3* q) {
                for (int k = 0; k < 3; ++k)
                    if (std::abs(manifold::la::dot(m, q[k]) - md) > reach) return false;
                return true;
            };
            const manifold::vec3 mine[3] = {a, b, c};
            return on(t.n, t.d, mine) || on(n, d, t.p);
        };
        if (std::any_of(big.begin(), big.end(), against)) return true;
        bool hit = false;
        if (!forCells(box, [&](const auto& k) {
                if (hit) return;
                auto it = cells.find(k);
                if (it != cells.end()) hit = std::any_of(it->second.begin(), it->second.end(), against);
            }))
            return true;
        return hit;
    }
};

} // namespace

manifold::Manifold unionWelded(std::vector<manifold::Manifold> parts) {
    std::erase_if(parts, [](const manifold::Manifold& p) {
        return p.Status() != manifold::Manifold::Error::NoError || p.IsEmpty();
    });
    if (parts.empty()) return manifold::Manifold();
    if (parts.size() == 1) return parts[0];
    std::vector<manifold::Box> boxes;
    boxes.reserve(parts.size());
    manifold::Box whole;
    for (const manifold::Manifold& p : parts) {
        boxes.push_back(p.BoundingBox());
        whole = whole.Union(boxes.back());
    }
    const double eps = 1e-9 * manifold::la::length(whole.Size());
    const double reach = 10 * eps;   // a rounding gap is ~1e-15 of the size
    PosMap movedFrom;
    std::vector<manifold::Box> meets;
    const auto meetOf = [&](size_t i, size_t j) {
        manifold::Box b;
        b.min = manifold::la::max(boxes[i].min, boxes[j].min) - reach;
        b.max = manifold::la::min(boxes[i].max, boxes[j].max) + reach;
        return b;
    };
    ContactGrid grid{std::max({whole.Size().x, whole.Size().y, whole.Size().z, 1e-9}) / 64, whole.min, {}, {}, {}};
    for (size_t i = 0; i < parts.size(); ++i) {
        // Where part i may meet each earlier part (the overlap of their
        // boxes), and where a later part may meet it.
        std::vector<manifold::Box> meet, later;
        for (size_t j = 0; j < parts.size(); ++j)
            if (j != i && nearBox(boxes[i], boxes[j], reach)) (j < i ? meet : later).push_back(meetOf(i, j));
        if (meet.empty() && later.empty()) continue;
        const manifold::MeshGL64 g = parts[i].GetMeshGL64();
        const size_t np = g.numProp;
        const auto at = [&](uint64_t v) {
            return manifold::vec3(g.vertProperties[v * np], g.vertProperties[v * np + 1], g.vertProperties[v * np + 2]);
        };
        const auto inAny = [](const std::vector<manifold::Box>& bs, const manifold::Box& t) {
            return std::any_of(bs.begin(), bs.end(), [&](const manifold::Box& b) { return b.DoesOverlap(t); });
        };
        // Only a face lying against an earlier part's face makes a wall:
        // grow those, not every vertex where the parts' boxes overlap.
        std::vector<uint64_t> canon(g.NumVert());
        for (size_t v = 0; v < canon.size(); ++v) canon[v] = v;
        for (size_t k = 0; k < g.mergeFromVert.size(); ++k) canon[g.mergeFromVert[k]] = g.mergeToVert[k];
        std::vector<char> moves(g.NumVert(), 0);
        bool any = false;
        for (size_t t = 0; t < g.NumTri(); ++t) {
            const manifold::vec3 a = at(g.triVerts[3 * t]), b = at(g.triVerts[3 * t + 1]), c = at(g.triVerts[3 * t + 2]);
            manifold::Box tb(a, b);
            tb.Union(c);
            if (!meet.empty() && inAny(meet, tb) && grid.touches(a, b, c, reach)) {
                for (int k = 0; k < 3; ++k) moves[canon[g.triVerts[3 * t + k]]] = 1;
                any = true;
            }
            if (!later.empty() && inAny(later, tb)) grid.add(a, b, c, reach);
        }
        if (!any) continue;
        parts[i] = growMarked(parts[i], g, canon, moves, eps, movedFrom);
        meets.insert(meets.end(), meet.begin(), meet.end());
    }
    const bool grew = !movedFrom.empty();
    manifold::Manifold out = manifold::Manifold::BatchBoolean(parts, manifold::OpType::Add);
    if (!grew) return out;
    // Only the contact needed the nudge, and the contact is gone: every grown
    // vertex that is still on the surface goes back where it was, so the
    // result keeps the parts' exact coordinates.
    // Edited as plain mesh data, with `out` and the grown parts released
    // first: on a big model each Manifold copy is hundreds of MB.
    manifold::MeshGL64 g = out.GetMeshGL64();
    parts.clear();
    out = manifold::Manifold();
    const size_t np = g.numProp;
    const double snap = 100 * eps;
    using Cell = std::array<long long, 3>;
    const auto cellOf = [&](const double* p) {
        return Cell{(long long)std::floor(p[0] / snap), (long long)std::floor(p[1] / snap), (long long)std::floor(p[2] / snap)};
    };
    std::unordered_map<Cell, std::vector<std::array<double, 3>>, CellHash> restoredAt;
    // The contact boxes by a coarse grid over the model, so a vertex is
    // tested against those near it rather than all of them.
    constexpr int kCoarse = 16;
    const manifold::vec3 coarse = whole.Size() / double(kCoarse);
    const auto coarseAxis = [&](double x, int k) {
        return std::clamp(coarse[k] > 0 ? int((x - whole.min[k]) / coarse[k]) : 0, 0, kCoarse - 1);
    };
    const auto coarseOf = [&](const manifold::vec3& q) {
        return (coarseAxis(q.x, 0) * kCoarse + coarseAxis(q.y, 1)) * kCoarse + coarseAxis(q.z, 2);
    };
    std::vector<std::vector<size_t>> meetsAt(kCoarse * kCoarse * kCoarse);
    for (size_t m = 0; m < meets.size(); ++m) {
        const manifold::vec3 lo = meets[m].min - snap, hi = meets[m].max + snap;
        for (int x = coarseAxis(lo.x, 0); x <= coarseAxis(hi.x, 0); ++x)
            for (int y = coarseAxis(lo.y, 1); y <= coarseAxis(hi.y, 1); ++y)
                for (int z = coarseAxis(lo.z, 2); z <= coarseAxis(hi.z, 2); ++z)
                    meetsAt[(x * kCoarse + y) * kCoarse + z].push_back(m);
    }
    std::vector<char> done(g.NumVert(), 0);
    std::vector<std::pair<size_t, std::array<double, 3>>> undo;   // if Manifold rejects the result
    const auto moveTo = [&](size_t v, const std::array<double, 3>& q) {
        undo.push_back({v, {g.vertProperties[v * np], g.vertProperties[v * np + 1], g.vertProperties[v * np + 2]}});
        for (int k = 0; k < 3; ++k) g.vertProperties[v * np + k] = q[k];
    };
    for (size_t v = 0; v < g.NumVert(); ++v) {
        auto it = movedFrom.find({g.vertProperties[v * np], g.vertProperties[v * np + 1], g.vertProperties[v * np + 2]});
        if (it == movedFrom.end()) continue;
        moveTo(v, it->second);
        restoredAt[cellOf(it->second.data())].push_back(it->second);
        done[v] = 1;
    }
    // A point the union made where it cut through grown geometry lies within
    // a few eps of a vertex just restored, or of another such point, not on
    // it: a needle float32 then collapses. Put it on that vertex.
    for (size_t v = 0; v < g.NumVert(); ++v) {
        if (done[v]) continue;
        const double* p = &g.vertProperties[v * np];
        const manifold::vec3 pv(p[0], p[1], p[2]);
        const auto& here = meetsAt[coarseOf(pv)];
        if (std::none_of(here.begin(), here.end(),
                         [&](size_t m) { return nearBox(manifold::Box(pv, pv), meets[m], snap); })) continue;
        const Cell c = cellOf(p);
        const std::array<double, 3>* best = nullptr;
        double bestD = snap * snap;
        for (long long dx = -1; dx <= 1; ++dx)
            for (long long dy = -1; dy <= 1; ++dy)
                for (long long dz = -1; dz <= 1; ++dz) {
                    auto it = restoredAt.find({c[0] + dx, c[1] + dy, c[2] + dz});
                    if (it == restoredAt.end()) continue;
                    for (const auto& q : it->second) {
                        const double d = (q[0] - p[0]) * (q[0] - p[0]) + (q[1] - p[1]) * (q[1] - p[1]) + (q[2] - p[2]) * (q[2] - p[2]);
                        if (d < bestD) { bestD = d; best = &q; }
                    }
                }
        if (best) moveTo(v, *best);
        else restoredAt[c].push_back({p[0], p[1], p[2]});
    }
    movedFrom = PosMap();
    // Restoring flattens each grown step to zero area; Simplify removes
    // those -- after merging the runs, as it never collapses across two
    // originals' runs, which is exactly where they are.
    manifold::Manifold restored(g);
    if (restored.Status() != manifold::Manifold::Error::NoError) {   // never seen: the plain union
        for (const auto& [v, q] : undo)
            for (int k = 0; k < 3; ++k) g.vertProperties[v * np + k] = q[k];
        return manifold::Manifold(g);
    }
    g = manifold::MeshGL64();
    restored = restored.AsOriginal();   // one copy alive at a time, not three
    return restored.Simplify(10 * eps);
}

} // namespace oscadeval
