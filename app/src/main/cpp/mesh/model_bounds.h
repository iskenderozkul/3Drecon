#pragma once

#include "mesh/mesher.h"

namespace recon {

// Size and placement of a scan for the 3D viewer. The horizontal box is turned
// to the walls, because the AR world axes have an arbitrary heading.
struct ModelBounds {
    Vec3 center;
    float width = 0.f;    // longer horizontal side, metres
    float depth = 0.f;    // shorter horizontal side
    float height = 0.f;
    float yaw = 0.f;      // radians around +Y that align the box
};

// Ignores the outermost 0.5 % on each side so a few stray vertices cannot
// inflate the result. Returns false for an empty mesh.
bool measureModel(const MeshData& mesh, ModelBounds& out);

}  // namespace recon
