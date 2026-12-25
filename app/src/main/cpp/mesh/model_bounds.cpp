#include "mesh/model_bounds.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace recon {
namespace {

std::pair<float, float> trimmedRange(std::vector<float>& values) {
    const size_t cut = values.size() / 200;
    std::nth_element(values.begin(), values.begin() + cut, values.end());
    const float lo = values[cut];
    const size_t top = values.size() - 1 - cut;
    std::nth_element(values.begin(), values.begin() + top, values.end());
    return {lo, values[top]};
}

}  // namespace

bool measureModel(const MeshData& mesh, ModelBounds& out) {
    if (mesh.indices.empty() || mesh.vertices.size() < 3) return false;
    const size_t stride = std::max<size_t>(1, mesh.vertices.size() / 8000);
    std::vector<Vec3> points;
    for (size_t i = 0; i < mesh.vertices.size(); i += stride) {
        points.emplace_back(mesh.vertices[i].px, mesh.vertices[i].py, mesh.vertices[i].pz);
    }
    std::vector<float> a(points.size()), b(points.size());
    float bestArea = 1e30f;
    std::pair<float, float> bestU, bestV;
    auto tryYaw = [&](float yaw) {
        const float c = std::cos(yaw), s = std::sin(yaw);
        for (size_t i = 0; i < points.size(); ++i) {
            a[i] = c * points[i].x + s * points[i].z;
            b[i] = -s * points[i].x + c * points[i].z;
        }
        const auto u = trimmedRange(a), v = trimmedRange(b);
        const float area = (u.second - u.first) * (v.second - v.first);
        if (area >= bestArea) return;
        bestArea = area;
        bestU = u;
        bestV = v;
        out.yaw = yaw;
    };
    for (int degree = 0; degree < 90; degree += 3) tryYaw(static_cast<float>(degree) * kPi / 180.f);
    const float coarse = out.yaw;
    for (int half = -5; half <= 5; ++half) {
        tryYaw(coarse + static_cast<float>(half) * 0.5f * kPi / 180.f);
    }
    for (size_t i = 0; i < points.size(); ++i) a[i] = points[i].y;
    const auto y = trimmedRange(a);
    const float cu = 0.5f * (bestU.first + bestU.second), cv = 0.5f * (bestV.first + bestV.second);
    const float c = std::cos(out.yaw), s = std::sin(out.yaw);
    out.center = Vec3(c * cu - s * cv, 0.5f * (y.first + y.second), s * cu + c * cv);
    out.width = bestU.second - bestU.first;
    out.depth = bestV.second - bestV.first;
    if (out.width < out.depth) std::swap(out.width, out.depth);
    out.height = y.second - y.first;
    return true;
}

}  // namespace recon
