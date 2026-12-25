// Real-time scan benchmark: walks a synthetic furnished room through the whole
// engine at camera rate and reports how fast and how accurately it fills in.
// Build for arm64 with tools/native-bench.sh so the production Tango core runs.
//   scan_benchmark [seconds] [walk speed scale] [mode]
// mode: any of "classic", "phone" (error model fitted to a real HONOR REA-NX9
// log: 8 depth maps/s, two thirds of the pixels unconfident, blotchy errors that
// span many pixels), "drift" (the reported pose slides away and jumps back) and
// "near" (close-up of the desk). Combine them with commas.
#include "core/engine.h"
#ifndef RECON_NO_FAST_CORE
#include "mesh/model_bounds.h"
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <sys/resource.h>

using namespace std::chrono;
using recon::Engine;
using recon::Vec3;

namespace {

constexpr int kW = 160, kH = 90;
constexpr float kF = 118.f, kCx = 79.5f, kCy = 44.5f;
constexpr int kCw = 640, kCh = 480;

struct Box { Vec3 lo, hi; };
// World: Y up, metres. The room is hit from inside, the furniture from outside.
const Box kRoom{{-2.5f, 0.f, -2.0f}, {2.5f, 2.6f, 2.0f}};
const Box kFurniture[] = {
    {{-2.4f, 0.f, -0.9f}, {-1.6f, 0.80f, 0.9f}},   // sofa
    {{-0.5f, 0.f, 1.3f}, {0.8f, 0.75f, 1.95f}},    // desk
    {{0.0f, 0.75f, 1.6f}, {0.5f, 1.10f, 1.7f}},    // monitor
    {{2.0f, 0.f, -1.6f}, {2.45f, 1.9f, -0.6f}},    // wardrobe
    {{-0.3f, 0.f, -1.9f}, {0.7f, 0.45f, -1.5f}},   // bench
};

float hitBox(const Box& b, const Vec3& o, const Vec3& d, bool inside) {
    float t0 = -1e9f, t1 = 1e9f;
    const float oo[3] = {o.x, o.y, o.z}, dd[3] = {d.x, d.y, d.z};
    const float lo[3] = {b.lo.x, b.lo.y, b.lo.z}, hi[3] = {b.hi.x, b.hi.y, b.hi.z};
    for (int i = 0; i < 3; ++i) {
        const float s = std::fabs(dd[i]) < 1e-7f ? 1e-7f : dd[i];
        float a = (lo[i] - oo[i]) / s, c = (hi[i] - oo[i]) / s;
        if (a > c) std::swap(a, c);
        t0 = std::max(t0, a);
        t1 = std::min(t1, c);
    }
    if (t0 > t1) return -1.f;
    return inside ? t1 : (t0 > 0.f ? t0 : -1.f);
}

float cast(const Vec3& o, const Vec3& d) {
    float best = hitBox(kRoom, o, d, true);
    for (const Box& b : kFurniture) {
        const float t = hitBox(b, o, d, false);
        if (t > 0.f && t < best) best = t;
    }
    return best;
}

float boxDistance(const Box& b, const Vec3& p) {
    const float cx = (b.lo.x + b.hi.x) / 2, cy = (b.lo.y + b.hi.y) / 2, cz = (b.lo.z + b.hi.z) / 2;
    const float qx = std::fabs(p.x - cx) - (b.hi.x - b.lo.x) / 2;
    const float qy = std::fabs(p.y - cy) - (b.hi.y - b.lo.y) / 2;
    const float qz = std::fabs(p.z - cz) - (b.hi.z - b.lo.z) / 2;
    const float ax = std::max(qx, 0.f), ay = std::max(qy, 0.f), az = std::max(qz, 0.f);
    return std::fabs(std::sqrt(ax * ax + ay * ay + az * az) +
                     std::min(std::max(qx, std::max(qy, qz)), 0.f));
}

float surfaceDistance(const Vec3& p) {
    float best = boxDistance(kRoom, p);
    for (const Box& b : kFurniture) best = std::min(best, boxDistance(b, p));
    return best;
}

thread_local uint32_t rng = 12345;
float rnd() { rng = rng * 1664525u + 1013904223u; return static_cast<float>(rng >> 8) / 16777216.f; }
float gauss() { return (rnd() + rnd() + rnd() + rnd() - 2.f) * 1.7f; }

// Low-frequency "texture" of the world: ARCore's raw depth is only confident on
// textured parts, so plain wall regions carry no confident raw sample.
float texture(const Vec3& p) {
    return std::sin(p.x * 5.1f + p.y * 3.7f) * std::sin(p.z * 4.3f - p.y * 5.9f) +
           0.5f * std::sin(p.x * 23.f + p.z * 19.f + p.y * 29.f);
}

struct Depth { std::vector<uint16_t> raw, smooth; std::vector<uint8_t> conf; };
struct Pose { float q[4]; Vec3 t; };

Pose poseAt(float s) {
    Pose p;
    p.t = Vec3(0.55f * std::sin(s * 0.45f), 1.45f + 0.05f * std::sin(s * 2.f),
               0.45f * std::cos(s * 0.35f));
    const float yaw = s * 0.42f, pitch = 0.38f * std::sin(s * 0.9f) - 0.12f;
    const float cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
    const float cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    p.q[0] = cy * sp; p.q[1] = sy * cp; p.q[2] = -sy * sp; p.q[3] = cy * cp;
    return p;
}

// Smooth random field over the image: motion stereo is wrong in blotches, not
// per pixel, so averaging neighbouring pixels does not remove the error.
struct Blotches {
    float a[6], b[6], c[6];
    Blotches() {
        for (int k = 0; k < 6; ++k) {
            const float length = 14.f + 40.f * rnd(), angle = 6.2832f * rnd();
            a[k] = 6.2832f / length * std::cos(angle);
            b[k] = 6.2832f / length * std::sin(angle);
            c[k] = 6.2832f * rnd();
        }
    }
    float at(int u, int v) const {
        float s = 0.f;
        for (int k = 0; k < 6; ++k) s += std::sin(a[k] * u + b[k] * v + c[k]);
        return s * 0.577f;   // unit variance
    }
};

// What the tracker reports minus the truth, in world coordinates (yaw, shift).
struct Drift { float yaw = 0.f; Vec3 shift{0.f, 0.f, 0.f}; };
Drift driftAt(float s, float total) {
    Drift d;
    const float cut = total * 0.75f;            // loop closure snaps most of it back
    const float k = s < cut ? s / cut : 0.25f;
    d.yaw = 0.035f * k;
    d.shift = Vec3(0.07f * k, 0.02f * k, -0.06f * k);
    return d;
}

using Cell = std::tuple<int, int, int>;
Cell cellOf(float x, float y, float z) {
    return {static_cast<int>(std::floor(x * 10)), static_cast<int>(std::floor(y * 10)),
            static_cast<int>(std::floor(z * 10))};
}

}  // namespace

int main(int argc, char** argv) {
    const float seconds = argc > 1 ? std::strtof(argv[1], nullptr) : 12.f;
    const float speed = argc > 2 ? std::strtof(argv[2], nullptr) : 1.f;
    const std::string mode = argc > 3 ? argv[3] : "";
    const bool phone = mode.find("phone") != std::string::npos;
    const bool drifting = mode.find("drift") != std::string::npos;
    const bool near = mode.find("near") != std::string::npos;
    const bool classic = mode.find("classic") != std::string::npos;
    const int repeat = phone ? 4 : 2;           // camera frames per depth map
    const float depthRate = 30.f / static_cast<float>(repeat);
    const int frames = static_cast<int>(seconds * 30.f);
    auto poseAt = [near](float s) {
        if (!near) return ::poseAt(s);
        Pose p;                                  // half a metre from the desk edge
        p.t = Vec3(0.15f + 0.25f * std::sin(s * 0.5f), 1.05f + 0.05f * std::sin(s * 0.8f), 0.95f);
        const float yaw = 3.14159f + 0.25f * std::sin(s * 0.4f), pitch = -0.45f;
        const float cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
        const float cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
        p.q[0] = cy * sp; p.q[1] = sy * cp; p.q[2] = -sy * sp; p.q[3] = cy * cp;
        return p;
    };

    // Depth is precomputed so ray casting never steals time from the engine.
    std::vector<Depth> depth(frames / repeat + 1);
    std::set<Cell> visible;
    std::mutex visibleMutex;
    auto simulate = [&](size_t i) {
        std::set<Cell> seen;
        rng = 12345u + static_cast<uint32_t>(i) * 7919u;
        const Pose p = poseAt(static_cast<float>(i) / depthRate * speed);
        const recon::Mat3 r = recon::matFromQuat(p.q[0], p.q[1], p.q[2], p.q[3]);
        Depth& d = depth[i];
        d.raw.resize(kW * kH); d.smooth.resize(kW * kH); d.conf.resize(kW * kH);
        std::vector<float> z(kW * kH), error(kW * kH, 0.f);
        const Blotches good, bad, where;
        for (int v = 0; v < kH; ++v) for (int u = 0; u < kW; ++u) {
            const Vec3 ray = recon::rotate(r, Vec3((u - kCx) / kF, -(v - kCy) / kF, -1.f));
            const float t = cast(p.t, ray);
            const int k = v * kW + u;
            z[k] = t;
            const Vec3 hit = p.t + ray * t;
            if (u % 3 == 0 && v % 3 == 0 && t < 5.f) seen.insert(cellOf(hit.x, hit.y, hit.z));
            const float sigma = 0.006f + 0.004f * t * t;
            d.raw[k] = static_cast<uint16_t>(std::max(0.f, t + gauss() * sigma) * 1000.f);
            d.conf[k] = texture(hit) > -0.05f ? 220 : 60;
            if (phone) {
                const bool sure = texture(hit) + 0.5f * where.at(u, v) > 0.55f;
                d.conf[k] = sure ? 200 : 60;
                error[k] = t * (0.012f * good.at(u, v) + (sure ? 0.f : 0.022f * bad.at(u, v)));
                const float noise = gauss() * (sure ? 0.004f : 0.015f) * t;
                d.raw[k] = static_cast<uint16_t>(std::max(0.f, t + error[k] + noise) * 1000.f);
                if (!sure && rnd() < 0.3f) d.raw[k] = 0;
            }
        }
        // Smoothed depth: dense, low noise, but it blends across depth steps.
        const float wave = 0.004f * std::sin(static_cast<float>(i) * 0.7f);
        for (int v = 0; v < kH; ++v) for (int u = 0; u < kW; ++u) {
            float sum = 0.f; int n = 0;
            for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
                const int x = u + dx, y = v + dy;
                if (x < 0 || y < 0 || x >= kW || y >= kH) continue;
                sum += z[y * kW + x] + error[y * kW + x]; ++n;
            }
            d.smooth[v * kW + u] = static_cast<uint16_t>((sum / n + wave) * 1000.f);
        }
        std::lock_guard<std::mutex> lock(visibleMutex);
        visible.insert(seen.begin(), seen.end());
    };
    {
        std::atomic<size_t> next{0};
        std::vector<std::thread> threads;
        for (int k = 0; k < 4; ++k) threads.emplace_back([&] {
            for (size_t i; (i = next.fetch_add(1)) < depth.size();) simulate(i);
        });
        for (std::thread& t : threads) t.join();
    }

    Engine engine;
#ifndef RECON_NO_FAST_CORE
    engine.setClassicCore(classic);
#endif
    engine.setScanning(true);
    recon::FrameInput proto;
    proto.width = kCw; proto.height = kCh;
    proto.K = {472.f, 472.f, 319.5f, 239.5f, kCw, kCh};
    proto.y.assign(kCw * kCh, 128);
    proto.u.assign(kCw * kCh / 4, 120);
    proto.v.assign(kCw * kCh / 4, 135);
    proto.Kdepth = {kF, kF, kCx, kCy, kW, kH};
    proto.tracking = proto.depthApiActive = true;

    auto coverage = [&] {
        const auto mesh = engine.mesh();
        if (!mesh || visible.empty()) return 0.0;
        std::set<Cell> got;
        for (size_t i = 0; i + 2 < mesh->indices.size(); i += 3) {
            const auto &a = mesh->vertices[mesh->indices[i]], &b = mesh->vertices[mesh->indices[i + 1]],
                       &c = mesh->vertices[mesh->indices[i + 2]];
            got.insert(cellOf((a.px + b.px + c.px) / 3, (a.py + b.py + c.py) / 3, (a.pz + b.pz + c.pz) / 3));
        }
        size_t hit = 0;
        for (const Cell& c : visible) {
            bool found = false;
            for (int k = 0; k < 27 && !found; ++k)
                found = got.count({std::get<0>(c) + k % 3 - 1, std::get<1>(c) + k / 3 % 3 - 1,
                                   std::get<2>(c) + k / 9 - 1}) > 0;
            hit += found;
        }
        return 100.0 * static_cast<double>(hit) / static_cast<double>(visible.size());
    };

    // Processor time does not depend on what else the machine is doing.
    auto cpu = [] {
        rusage u{};
        getrusage(RUSAGE_SELF, &u);
        return 1e3 * static_cast<double>(u.ru_utime.tv_sec + u.ru_stime.tv_sec) +
               1e-3 * static_cast<double>(u.ru_utime.tv_usec + u.ru_stime.tv_usec);
    };
    const double cpuStart = cpu();
    const auto start = steady_clock::now();
    std::string lastDense, quality;
    auto drain = [&] {
        const std::string text = engine.drainDiagnostics();
        size_t at = 0;
        while (at < text.size()) {
            const size_t end = text.find('\n', at);
            const std::string line = text.substr(at, end - at);
            if (line.rfind("dense", 0) == 0) lastDense = line;
            else if (line.rfind("meshq", 0) == 0) quality = line;
            else std::printf("  %s\n", line.c_str());
            if (end == std::string::npos) break;
            at = end + 1;
        }
    };
    for (int i = 0; i < frames; ++i) {
        std::this_thread::sleep_until(start + microseconds(33333LL * i));
        recon::FrameInput f = proto;
        // One depth map per `repeat` camera frames, posed at its first frame.
        const float when = static_cast<float>(i / repeat) / depthRate;
        Pose p = poseAt(when * speed);
        if (drifting) {
            const Drift e = driftAt(when, seconds);
            const float c = std::cos(e.yaw / 2), h = std::sin(e.yaw / 2);
            const float x = p.q[0], y = p.q[1], z = p.q[2], w = p.q[3];
            p.q[0] = c * x + h * z; p.q[1] = c * y + h * w;
            p.q[2] = c * z - h * x; p.q[3] = c * w - h * y;
            p.t = recon::rotate(recon::matFromQuat(0.f, h, 0.f, c), p.t) + e.shift;
        }
        f.qx = p.q[0]; f.qy = p.q[1]; f.qz = p.q[2]; f.qw = p.q[3];
        f.tx = p.t.x; f.ty = p.t.y; f.tz = p.t.z;
        f.timestampNs = 1000000000LL + i * 33333333LL;
        f.depthTimestampNs = 1000000000LL + (i / repeat) * repeat * 33333333LL;
        const Depth& d = depth[i / repeat];
        f.depthMm = d.raw; f.smoothDepthMm = d.smooth; f.confidence = d.conf;
        f.depthWidth = f.smoothWidth = f.confidenceWidth = kW;
        f.depthHeight = f.smoothHeight = f.confidenceHeight = kH;
        engine.submitFrame(std::move(f));
        if (i % 90 == 89) {
            drain();
            std::printf("t=%2ds fused=%d ms=%.0f tris=%d\n", (i + 1) / 30, engine.keyframeCount(),
                        engine.processMs(), engine.triangleCount());
        }
    }
    const double cpuUsed = cpu() - cpuStart;
    drain();
    std::printf("cpu=%.0f ms per second of scanning, %.0f ms per depth map\n", cpuUsed / seconds,
                cpuUsed / std::max(1, engine.keyframeCount()));
    std::printf("%s\n%s\n", lastDense.c_str(), quality.c_str());
    const auto mesh = engine.mesh();
    std::vector<float> err;
    for (const auto& v : mesh->vertices) err.push_back(surfaceDistance(Vec3(v.px, v.py, v.pz)));
    std::sort(err.begin(), err.end());
    if (!err.empty()) {
        size_t bad = 0;
        for (float e : err) bad += e > 0.06f;
        std::printf("RESULT fused=%d/%d coverage=%.1f%% err_med=%.1fmm err_p95=%.1fmm "
                    "floating=%.2f%% tris=%zu\n",
                    engine.keyframeCount(), frames / repeat, coverage(), err[err.size() / 2] * 1000.f,
                    err[err.size() * 95 / 100] * 1000.f, 100.0 * bad / err.size(),
                    mesh->indices.size() / 3);
    }
    // Waviness: angle between triangles and the flat surface they lie on, for
    // the floor, the ceiling and the walls away from furniture.
    double bend = 0.0, flat = 0.0, nearEdge = 0.0, farEdge = 0.0;
    size_t nearCount = 0, farCount = 0;
    for (size_t i = 0; i + 2 < mesh->indices.size(); i += 3) {
        Vec3 q[3];
        for (int k = 0; k < 3; ++k) {
            const auto& v = mesh->vertices[mesh->indices[i + k]];
            q[k] = Vec3(v.px, v.py, v.pz);
        }
        const Vec3 n = recon::cross(q[1] - q[0], q[2] - q[0]);
        const float area = n.length();
        const float edge = ((q[1] - q[0]).length() + (q[2] - q[1]).length() + (q[0] - q[2]).length()) / 3.f;
        const Vec3 mid = (q[0] + q[1] + q[2]) * (1.f / 3.f);
        const bool desk = boxDistance(kFurniture[1], mid) < 0.03f || boxDistance(kFurniture[2], mid) < 0.03f;
        (desk ? nearEdge : farEdge) += edge;
        ++(desk ? nearCount : farCount);
        if (area < 1e-9f) continue;
        float clear = 1.f;
        for (const Box& b : kFurniture) clear = std::min(clear, boxDistance(b, mid));
        if (clear < 0.15f) continue;
        const float wall[3] = {std::min(mid.x + 2.5f, 2.5f - mid.x), std::min(mid.y, 2.6f - mid.y),
                               std::min(mid.z + 2.f, 2.f - mid.z)};
        const float normal[3] = {n.x, n.y, n.z};
        for (int k = 0; k < 3; ++k) {
            if (wall[k] > 0.10f || wall[(k + 1) % 3] < 0.2f || wall[(k + 2) % 3] < 0.2f) continue;
            bend += area * std::acos(std::min(1.f, std::fabs(normal[k]) / area)) * 57.2958;
            flat += area;
        }
    }
    std::printf("waviness=%.1f deg  edge desk=%.1fcm rest=%.1fcm\n", flat > 0.0 ? bend / flat : -1.0,
                nearCount ? 100.0 * nearEdge / nearCount : 0.0, farCount ? 100.0 * farEdge / farCount : 0.0);
#ifndef RECON_NO_FAST_CORE
    recon::ModelBounds size;
    if (recon::measureModel(*mesh, size)) {
        std::printf("size %.2f x %.2f x %.2f m (true 5.00 x 4.00 x 2.60)\n", size.width, size.depth,
                    size.height);
    }
#endif
    const auto exportStart = steady_clock::now();
    const bool ok = engine.exportMesh("bench.ply", "PLY");
    std::printf("export ok=%d ms=%lld\n", ok,
                static_cast<long long>(duration_cast<milliseconds>(steady_clock::now() - exportStart).count()));
    return ok ? 0 : 1;
}
