// Behaviour checks for the FastFusion core; run on any ABI with
// tools/native-bench.sh app/src/test/cpp/fusion_test.cpp x86_64
#include "fusion/fast_fusion.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <thread>

using namespace recon;

namespace {

void check(bool ok, const char* message) {
    if (ok) return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
}

constexpr int kW = 160, kH = 120;
const Intrinsics kK{140.f, 140.f, 79.5f, 59.5f, kW, kH};

// Depth along camera rays given in world space; <= 0 means no hit.
using Scene = std::function<float(const Vec3& origin, const Vec3& ray)>;

// Camera at `eye` turned `yaw` around +Y in ARCore axes (looks down -Z at 0).
void observe(FastFusion& fusion, const Scene& scene, const Vec3& eye, float yaw, int id) {
    FrameInput f;
    f.width = 320; f.height = 240;
    f.K = {280.f, 280.f, 159.5f, 119.5f, 320, 240};
    f.y.assign(320 * 240, 150);
    f.u.assign(160 * 120, 90);
    f.v.assign(160 * 120, 180);
    f.depthWidth = kW; f.depthHeight = kH;
    f.timestampNs = id * 33000000LL;
    f.qy = std::sin(yaw / 2); f.qw = std::cos(yaw / 2);
    f.tx = eye.x; f.ty = eye.y; f.tz = eye.z;
    const Mat3 r = matFromQuat(0, f.qy, 0, f.qw);
    std::vector<float> depth(kW * kH, 0.f);
    for (int v = 0; v < kH; ++v) for (int u = 0; u < kW; ++u) {
        const Vec3 ray = r * Vec3((u - kK.cx) / kK.fx, -(v - kK.cy) / kK.fy, -1.f);
        depth[v * kW + u] = scene(eye, ray);
    }
    fusion.integrate(f, depth, kK);
}

float sphere(const Vec3& o, const Vec3& d, const Vec3& c, float r) {
    const Vec3 m = o - c;
    const float a = d.dot(d), b = m.dot(d), q = b * b - a * (m.dot(m) - r * r);
    return q < 0.f ? 0.f : (-b - std::sqrt(q)) / a;
}

void testGhostRemoval() {
    FastFusion fusion;
    fusion.reset(0.025f);
    auto wall = [](float z) { return [z](const Vec3& o, const Vec3& d) { return (z - o.z) / d.z; }; };
    int id = 0;
    for (int i = 0; i < 30; ++i) observe(fusion, wall(-1.5f), {}, 0.f, ++id);
    auto mesh = fusion.buildFullMesh();
    check(mesh->triangleCount > 1000, "a wall must be reconstructed");
    for (const auto& v : mesh->vertices) {
        check(std::fabs(v.pz + 1.5f) < 0.003f, "flat wall must be within 3 mm");
        check(v.nz > 0.9f, "normals must face the viewer");
        check(v.r > v.b, "camera colour must reach the mesh");
    }
    // The wall moves back: the old one must vanish within about a second.
    for (int i = 0; i < 20; ++i) observe(fusion, wall(-2.5f), {}, 0.f, ++id);
    mesh = fusion.buildFullMesh();
    size_t ghosts = 0;
    for (const auto& v : mesh->vertices) ghosts += std::fabs(v.pz + 1.5f) < 0.3f;
    std::printf("ghost vertices after 20 frames: %zu of %zu\n", ghosts, mesh->vertices.size());
    check(ghosts == 0, "a surface seen through must be removed");
}

void testClosedObject() {
    FastFusion fusion;
    fusion.reset(0.025f);
    const Vec3 centre(0.013f, -0.007f, 0.004f);
    const float radius = 0.4f;
    // Two rounds of 36 views; poles stay open because the camera never tilts.
    for (int i = 0; i < 72; ++i) {
        const float yaw = static_cast<float>(i) * kPi / 18.f;
        const Vec3 eye(1.2f * std::sin(yaw), 0.f, 1.2f * std::cos(yaw));
        observe(fusion, [&](const Vec3& o, const Vec3& d) { return sphere(o, d, centre, radius); },
                eye, yaw, i + 1);
    }
    const auto mesh = fusion.buildFullMesh();
    std::map<std::pair<uint32_t, uint32_t>, int> edges;
    for (size_t i = 0; i < mesh->indices.size(); i += 3) for (int k = 0; k < 3; ++k) {
        const uint32_t a = mesh->indices[i + k], b = mesh->indices[i + (k + 1) % 3];
        check(++edges[{a, b}] == 1, "an edge must not be used twice in one direction");
    }
    size_t open = 0;
    double worst = 0, mean = 0;   // where the camera had a fair view
    size_t fair = 0;
    double bands[8] = {}; int counts[8] = {};
    for (const auto& e : edges) {
        const float y = mesh->vertices[e.first.first].py - centre.y;
        if (std::fabs(y) < 0.25f && !edges.count({e.first.second, e.first.first})) ++open;
    }
    for (const auto& v : mesh->vertices) {
        const double e = std::fabs((Vec3(v.px, v.py, v.pz) - centre).length() - radius);
        const float y = std::fabs(v.py - centre.y);
        const int band = std::min(7, static_cast<int>(y * 20.f));
        bands[band] += e; ++counts[band];
        if (y > 0.25f) continue;
        worst = std::max(worst, e);
        mean += e;
        ++fair;
    }
    mean /= static_cast<double>(fair);
    for (int i = 0; i < 8; ++i) std::printf("  |y|<%.2fm mean err %.1fmm\n", (i + 1) * 0.05,
                                            counts[i] ? 1000 * bands[i] / counts[i] : 0.0);
    std::printf("sphere: tris=%u open edges at the waist=%zu err mean=%.1fmm max=%.1fmm\n",
                mesh->triangleCount, open, mean * 1000, worst * 1000);
    check(open == 0, "block borders must be welded without cracks");
    check(mean < 0.005, "sphere must be within 5 mm where it was seen");
}

void testResetWhilePublishing() {
    FastFusion fusion;
    auto wall = [](const Vec3& o, const Vec3& d) { return (-1.5f - o.z) / d.z; };
    for (int round = 0; round < 20; ++round) {
        fusion.reset(round % 2 ? 0.0125f : 0.025f);
        for (int i = 0; i < 4; ++i) observe(fusion, wall, {}, 0.f, i + 1);
    }
    fusion.reset(0.025f);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    check(fusion.mesh()->indices.empty() && fusion.triangleCount() == 0,
          "an old surface must not reappear after reset");
}

void testPublishesInBackground() {
    FastFusion fusion;
    fusion.reset(0.025f);
    auto wall = [](const Vec3& o, const Vec3& d) { return (-1.5f - o.z) / d.z; };
    for (int i = 0; i < 100 && fusion.mesh()->indices.empty(); ++i) {
        observe(fusion, wall, {}, 0.f, i + 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    check(!fusion.mesh()->indices.empty(), "live mesh must appear without an export");
}

}  // namespace

int main() {
    testGhostRemoval();
    testClosedObject();
    testResetWhilePublishing();
    testPublishesInBackground();
    std::puts("PASS: ghost removal, welding, accuracy, reset race, live publish");
}
