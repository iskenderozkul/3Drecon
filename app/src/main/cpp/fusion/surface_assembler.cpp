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
        auto append = [&](size_t local) {
            const SurfacePatch::Vertex& v = p->vertices[local];
            mesh.vertices.push_back({v.x, v.y, v.z, 0.f, 0.f, 0.f, v.r, v.g, v.b, 255});
        };
        for (const auto& [local, key] : p->border) {
            const uint32_t next = static_cast<uint32_t>(mesh.vertices.size());
            remap[local] = edges.findOrInsert(key, next);
            if (remap[local] == next) append(local);
        }
        for (size_t i = 0; i < remap.size(); ++i) {
            if (remap[i] != kUnset) continue;
            remap[i] = static_cast<uint32_t>(mesh.vertices.size());
            append(i);
        }
        for (const uint16_t i : p->indices) mesh.indices.push_back(remap[i]);
    }
}

// A patch of surface with no connection to anything and only a few voxels
// across is sensor debris hanging in the air, not an object.
void dropDebris(MeshData& mesh, float voxelSize) {
    const size_t count = mesh.vertices.size();
    std::vector<uint32_t> parent(count);
    for (uint32_t i = 0; i < count; ++i) parent[i] = i;
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        const uint32_t a = findRoot(parent, mesh.indices[i]);
        const uint32_t b = findRoot(parent, mesh.indices[i + 1]);
        parent[b] = a;
        const uint32_t c = findRoot(parent, mesh.indices[i + 2]);
        parent[c] = a;
    }
    std::vector<uint32_t> faces(count, 0);
    for (size_t i = 0; i < mesh.indices.size(); i += 3) ++faces[findRoot(parent, mesh.indices[i])];

    constexpr uint32_t kMinFaces = 60;
    const float minExtent = 6.f * voxelSize;
    struct Bounds { float lo[3], hi[3]; };
    std::vector<uint32_t> slot(count, ~0u);
    std::vector<Bounds> small;
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t root = findRoot(parent, i);
        if (faces[root] >= kMinFaces) continue;
        const float p[3] = {mesh.vertices[i].px, mesh.vertices[i].py, mesh.vertices[i].pz};
        if (slot[root] == ~0u) {
            slot[root] = static_cast<uint32_t>(small.size());
            small.push_back({{p[0], p[1], p[2]}, {p[0], p[1], p[2]}});
        }
        Bounds& b = small[slot[root]];
        for (int k = 0; k < 3; ++k) {
            b.lo[k] = std::min(b.lo[k], p[k]);
            b.hi[k] = std::max(b.hi[k], p[k]);
        }
    }
    if (small.empty()) return;
    size_t out = 0;
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        const uint32_t s = slot[findRoot(parent, mesh.indices[i])];
        if (s != ~0u) {
            const Bounds& b = small[s];
            const float dx = b.hi[0] - b.lo[0], dy = b.hi[1] - b.lo[1], dz = b.hi[2] - b.lo[2];
            if (dx * dx + dy * dy + dz * dz < minExtent * minExtent) continue;
        }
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

void computeNormals(MeshData& mesh) {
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
    const std::vector<std::shared_ptr<const SurfacePatch>>& patches, float voxelSize) {
    auto mesh = std::make_shared<MeshData>();
    weld(patches, *mesh);
    dropDebris(*mesh, voxelSize);
    relax(*mesh);
    computeNormals(*mesh);
    mesh->triangleCount = static_cast<uint32_t>(mesh->indices.size() / 3);
    mesh->version = nextStaticMeshVersion();
    return mesh;
}

}  // namespace recon
