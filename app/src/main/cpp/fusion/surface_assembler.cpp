#include "fusion/surface_assembler.h"

#include <algorithm>
#include <cmath>

namespace recon {
namespace {

// Open-addressing map from grid-edge id to welded vertex; ids are never ~0.
class EdgeMap {
public:
    explicit EdgeMap(size_t expected) {
        size_t size = 64;
        while (size < expected * 2) size *= 2;
        mask_ = size - 1;
        keys_.assign(size, ~0ull);
        values_.resize(size);
    }
    // Returns the stored vertex, or stores and returns `candidate`.
    uint32_t findOrInsert(uint64_t key, uint32_t candidate) {
        uint64_t h = key * 0x9E3779B97F4A7C15ull;
        size_t i = (h ^ (h >> 32)) & mask_;
        while (keys_[i] != ~0ull) {
            if (keys_[i] == key) return values_[i];
            i = (i + 1) & mask_;
        }
        keys_[i] = key;
        values_[i] = candidate;
        return candidate;
    }

private:
    size_t mask_ = 0;
    std::vector<uint64_t> keys_;
    std::vector<uint32_t> values_;
};

uint32_t findRoot(std::vector<uint32_t>& parent, uint32_t i) {
    while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    return i;
}

// While the mesh is assembled the colour bytes carry the observation count (a),
// the block resolution (r) and whether the vertex sits on a block face (g).
void weld(const std::vector<std::shared_ptr<const SurfacePatch>>& patches, MeshData& mesh) {
    size_t vertices = 0, indices = 0, borders = 0;
    for (const auto& p : patches) {
        if (!p) continue;
        vertices += p->vertices.size();
        indices += p->indices.size();
        borders += p->border.size();
    }
    mesh.vertices.reserve(vertices);
    mesh.indices.reserve(indices);
    EdgeMap edges(borders);
    constexpr uint32_t kUnset = ~0u;
    std::vector<uint32_t> remap;
    for (const auto& p : patches) {
        if (!p || p->indices.empty()) continue;
        remap.assign(p->vertices.size(), kUnset);
        auto append = [&](size_t local, uint8_t border) {
            const SurfacePatch::Vertex& v = p->vertices[local];
            mesh.vertices.push_back({v.x, v.y, v.z, 0.f, 0.f, 0.f, p->level, border, 0, v.weight});
        };
        for (const auto& [local, key] : p->border) {
            const uint32_t next = static_cast<uint32_t>(mesh.vertices.size());
            remap[local] = edges.findOrInsert(key, next);
            if (remap[local] == next) append(local, 1);
        }
        for (size_t i = 0; i < remap.size(); ++i) {
            if (remap[i] != kUnset) continue;
            remap[i] = static_cast<uint32_t>(mesh.vertices.size());
            append(i, 0);
        }
        for (const uint16_t i : p->indices) mesh.indices.push_back(remap[i]);
    }
}

// Loose pieces are judged by size and by how often they were really observed: a
// blob from a few bad depth maps goes, a mug that was looked at stays.
void dropDebris(MeshData& mesh) {
    const size_t count = mesh.vertices.size();
    std::vector<uint32_t> parent(count);
    for (uint32_t i = 0; i < count; ++i) parent[i] = i;
    auto join = [&](uint32_t a, uint32_t b) { parent[findRoot(parent, b)] = findRoot(parent, a); };
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        join(mesh.indices[i], mesh.indices[i + 1]);
        join(mesh.indices[i], mesh.indices[i + 2]);
    }
    // Blocks of different resolution meet without sharing vertices; border
    // vertices in the same 4 cm cell belong together.
    {
        size_t borders = 0;
        for (const MeshVertex& v : mesh.vertices) borders += v.g;
        EdgeMap cells(borders + 1);
        for (uint32_t i = 0; i < count; ++i) {
            const MeshVertex& v = mesh.vertices[i];
            if (!v.g) continue;
            auto cell = [](float c) {
                return static_cast<uint64_t>(static_cast<int64_t>(std::floor(c * 25.f)) & 0x1FFFFF);
            };
            const uint64_t key = cell(v.px) << 42 | cell(v.py) << 21 | cell(v.pz);
            join(cells.findOrInsert(key, i), i);
        }
    }
    struct Piece { float lo[3], hi[3]; double weight; uint32_t vertices; bool drop; };
    std::vector<uint32_t> slot(count, ~0u);
    std::vector<Piece> pieces;
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t root = findRoot(parent, i);
        const MeshVertex& v = mesh.vertices[i];
        const float p[3] = {v.px, v.py, v.pz};
        if (slot[root] == ~0u) {
            slot[root] = static_cast<uint32_t>(pieces.size());
            pieces.push_back({{p[0], p[1], p[2]}, {p[0], p[1], p[2]}, 0.0, 0, false});
        }
        Piece& piece = pieces[slot[root]];
        for (int k = 0; k < 3; ++k) {
            piece.lo[k] = std::min(piece.lo[k], p[k]);
            piece.hi[k] = std::max(piece.hi[k], p[k]);
        }
        piece.weight += v.a;
        ++piece.vertices;
    }
    bool any = false;
    for (Piece& p : pieces) {
        const float dx = p.hi[0] - p.lo[0], dy = p.hi[1] - p.lo[1], dz = p.hi[2] - p.lo[2];
        const float extent = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double observed = p.weight / p.vertices;
        p.drop = extent < 0.06f || (extent < 0.20f && observed < 20.0) || (extent < 0.45f && observed < 10.0);
        any = any || p.drop;
    }
    if (!any) return;
    size_t out = 0;
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        if (pieces[slot[findRoot(parent, mesh.indices[i])]].drop) continue;
        for (int k = 0; k < 3; ++k) mesh.indices[out++] = mesh.indices[i + k];
    }
    mesh.indices.resize(out);

    std::vector<uint32_t> remap(count, ~0u);
    std::vector<MeshVertex> kept;
    kept.reserve(count);
    for (uint32_t& index : mesh.indices) {
        if (remap[index] == ~0u) {
            remap[index] = static_cast<uint32_t>(kept.size());
            kept.push_back(mesh.vertices[index]);
        }
        index = remap[index];
    }
    mesh.vertices.swap(kept);
}

// Taubin smoothing: removes the voxel-scale ripple without shrinking the
// surface. In a closed fan every neighbour appears once as the next and once as
// the previous corner, so the signed sum is zero exactly for interior vertices;
// open borders keep their measured position.
void relax(MeshData& mesh) {
    const size_t count = mesh.vertices.size();
    std::vector<uint32_t> balance(count, 0);
    auto scramble = [](uint32_t i) { return (i + 1u) * 2654435761u; };
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        const uint32_t a = mesh.indices[i], b = mesh.indices[i + 1], c = mesh.indices[i + 2];
        balance[a] += scramble(b) - scramble(c);
        balance[b] += scramble(c) - scramble(a);
        balance[c] += scramble(a) - scramble(b);
    }
    std::vector<Vec3> sum(count);
    std::vector<uint32_t> degree(count);
    for (const float factor : {0.5f, -0.53f, 0.5f, -0.53f}) {
        std::fill(sum.begin(), sum.end(), Vec3());
        std::fill(degree.begin(), degree.end(), 0u);
        for (size_t i = 0; i < mesh.indices.size(); i += 3) {
            const uint32_t t[3] = {mesh.indices[i], mesh.indices[i + 1], mesh.indices[i + 2]};
            Vec3 p[3];
            for (int k = 0; k < 3; ++k) {
                const MeshVertex& v = mesh.vertices[t[k]];
                p[k] = Vec3(v.px, v.py, v.pz);
            }
            for (int k = 0; k < 3; ++k) {
                sum[t[k]] += p[(k + 1) % 3] + p[(k + 2) % 3];
                degree[t[k]] += 2;
            }
        }
        for (size_t i = 0; i < count; ++i) {
            if (balance[i] != 0 || degree[i] == 0) continue;
            MeshVertex& v = mesh.vertices[i];
            const float inv = 1.f / static_cast<float>(degree[i]);
            v.px += factor * (sum[i].x * inv - v.px);
            v.py += factor * (sum[i].y * inv - v.py);
            v.pz += factor * (sum[i].z * inv - v.pz);
        }
    }
}

// Puts vertices that belong to a known floor or wall exactly on it. This also
// repairs parts drawn before the plane was known.
void iron(MeshData& mesh, const std::vector<PlaneMap::Plane>& planes) {
    if (planes.empty()) return;
    for (MeshVertex& v : mesh.vertices) {
        const Vec3 p(v.px, v.py, v.pz), n(v.nx, v.ny, v.nz);
        // Fine blocks hold deliberate detail, so less is absorbed there.
        const float reach = v.r >= 16 ? 0.008f : v.r >= 8 ? 0.022f : 0.035f;
        float best = reach;
        const PlaneMap::Plane* on = nullptr;
        for (const PlaneMap::Plane& plane : planes) {
            const float d = std::fabs(plane.distance(p));
            if (d < best && plane.normal.dot(n) > 0.8f) {
                best = d;
                on = &plane;
            }
        }
        if (!on) continue;
        const float amount = clampf((1.f - best / reach) * 3.f, 0.f, 1.f);
        const Vec3 moved = p - on->normal * (on->distance(p) * amount);
        v.px = moved.x;
        v.py = moved.y;
        v.pz = moved.z;
    }
}

void computeNormals(MeshData& mesh) {
    for (MeshVertex& v : mesh.vertices) v.nx = v.ny = v.nz = 0.f;
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        MeshVertex& a = mesh.vertices[mesh.indices[i]];
        MeshVertex& b = mesh.vertices[mesh.indices[i + 1]];
        MeshVertex& c = mesh.vertices[mesh.indices[i + 2]];
        // Unnormalised on purpose: the length weights each face by its area.
        const Vec3 n = cross(Vec3(b.px - a.px, b.py - a.py, b.pz - a.pz),
                             Vec3(c.px - a.px, c.py - a.py, c.pz - a.pz));
        for (MeshVertex* v : {&a, &b, &c}) {
            v->nx += n.x;
            v->ny += n.y;
            v->nz += n.z;
        }
    }
    for (MeshVertex& v : mesh.vertices) {
        const float l = std::sqrt(v.nx * v.nx + v.ny * v.ny + v.nz * v.nz);
        if (l > 1e-12f) {
            v.nx /= l;
            v.ny /= l;
            v.nz /= l;
        } else {
            v.ny = 1.f;
        }
    }
}

}  // namespace

std::shared_ptr<MeshData> assembleSurface(
    const std::vector<std::shared_ptr<const SurfacePatch>>& patches,
    const std::vector<PlaneMap::Plane>& planes) {
    auto mesh = std::make_shared<MeshData>();
    weld(patches, *mesh);
    dropDebris(*mesh);
    relax(*mesh);
    computeNormals(*mesh);
    if (!planes.empty()) {
        iron(*mesh, planes);
        computeNormals(*mesh);
    }
    for (MeshVertex& v : mesh->vertices) {
        v.r = 178;
        v.g = 196;
        v.b = 204;
        v.a = 255;
    }
    mesh->triangleCount = static_cast<uint32_t>(mesh->indices.size() / 3);
    mesh->version = nextStaticMeshVersion();
    return mesh;
}

}  // namespace recon
