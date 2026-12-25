#pragma once

#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "mesh/mesher.h"

namespace recon {

// Marching-cubes output of one 8^3 block. Vertices on a block face carry the
// global id of the grid edge they sit on, so the same vertex produced by two
// blocks is merged exactly instead of by searching for nearby positions.
struct SurfacePatch {
    struct Vertex {
        float x, y, z;
        uint8_t r, g, b, a;
    };
    std::vector<Vertex> vertices;
    std::vector<uint16_t> indices;
    std::vector<std::pair<uint16_t, uint64_t>> border;
};

// Joins the patches into one display/export mesh: welds block borders, removes
// floating debris, relaxes marching-cubes ripple and rebuilds the normals. All
// steps are linear in the triangle count.
std::shared_ptr<MeshData> assembleSurface(
    const std::vector<std::shared_ptr<const SurfacePatch>>& patches, float voxelSize);

}  // namespace recon
