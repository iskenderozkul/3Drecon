#include "fusion/fast_fusion.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "mesh/mc_tables.h"

namespace recon {
namespace {

constexpr float kBlock = 0.20f;               // block edge in metres
constexpr float kUnit = 0.00002f;             // metres per stored distance step
constexpr size_t kMaxVoxels = 32u << 20;      // 4 bytes each, ~128 MB at the limit
constexpr int kMaxBlocks = 60000;
constexpr int kMaxWeight = 60;
// Unconfident depth fills areas nothing better has seen, never more than that.
constexpr int kMaxGuessWeight = 12;
// A surface shows up after one or two good or four doubtful observations.
constexpr int kMinWeight = 4;
constexpr int kTile = 8;
constexpr float kNear = 0.15f;

constexpr int kCorner[8][3] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                               {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
constexpr int kEdge[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                              {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
constexpr int kEdgeAxis[12] = {0, 1, 0, 1, 0, 1, 0, 1, 2, 2, 2, 2};

double now() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

inline uint32_t hashBlock(int x, int y, int z) {
    return static_cast<uint32_t>(x) * 73856093u ^ static_cast<uint32_t>(y) * 19349663u ^
           static_cast<uint32_t>(z) * 83492791u;
}

inline float truncation(int n) { return n == 4 ? 0.10f : n == 8 ? 0.07f : 0.04f; }

inline int16_t pack(float metres) {
    return static_cast<int16_t>(std::lround(clampf(metres / kUnit, -32000.f, 32000.f)));
}

inline int floorInt(float v) { return static_cast<int>(std::floor(v)); }

}  // namespace

FastFusion::FastFusion() : pool_(WorkerPool::defaultHelpers()) {
    table_.assign(1 << 14, -1);
    publisher_ = std::thread([this] { publisherLoop(); });
}

FastFusion::~FastFusion() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    publisher_.join();
}

void FastFusion::reset() {
    blocks_.clear();
    voxelCount_ = 0;
    fineBlocks_ = 0;
    std::fill(table_.begin(), table_.end(), -1);
    dirty_.clear();
    planes_.clear();
    planarShare_ = alignBefore_ = alignAfter_ = 0.f;
    lastTimestampNs_ = 0;
    jump_ = Jump::None;
    nextTriangulate_ = 0.0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++epoch_;
        correction_ = MapCorrection();
        patches_.clear();
        publishPlanes_.clear();
        pendingPublish_ = false;
        snapshot_ = std::make_shared<MeshData>();
        triangles_.store(0);
        vertices_.store(0);
    }
    wake_.notify_all();
    blockCount_.store(0);
    integrated_.store(0);
    full_.store(false);
}

int FastFusion::find(int x, int y, int z) const {
    const size_t mask = table_.size() - 1;
    size_t i = hashBlock(x, y, z) & mask;
    while (table_[i] >= 0) {
        const Block& b = *blocks_[static_cast<size_t>(table_[i])];
        if (b.x == x && b.y == y && b.z == z) return table_[i];
        i = (i + 1) & mask;
    }
    return -1;
}

void FastFusion::growTable() {
    std::vector<int32_t> bigger(table_.size() * 2, -1);
    const size_t mask = bigger.size() - 1;
    for (size_t n = 0; n < blocks_.size(); ++n) {
        size_t i = hashBlock(blocks_[n]->x, blocks_[n]->y, blocks_[n]->z) & mask;
        while (bigger[i] >= 0) i = (i + 1) & mask;
        bigger[i] = static_cast<int32_t>(n);
    }
    table_.swap(bigger);
}

int FastFusion::findOrCreate(int x, int y, int z) {
    const int found = find(x, y, z);
    if (found >= 0) return found;
    if (static_cast<int>(blocks_.size()) >= kMaxBlocks || voxelCount_ + 64 > kMaxVoxels) {
        full_.store(true);
        return -1;
    }
    if (blocks_.size() * 2 >= table_.size()) growTable();
    const int index = static_cast<int>(blocks_.size());
    blocks_.push_back(std::make_unique<Block>());
    Block& b = *blocks_.back();
    b.x = x;
    b.y = y;
    b.z = z;
    b.n = 4;
    b.voxels.resize(64);
    voxelCount_ += 64;
    const size_t mask = table_.size() - 1;
    size_t i = hashBlock(x, y, z) & mask;
    while (table_[i] >= 0) i = (i + 1) & mask;
    table_[i] = index;
    return index;
}

void FastFusion::trackMotion(const FrameInput& frame) {
    const float dt = static_cast<float>(frame.timestampNs - lastTimestampNs_) * 1e-9f;
    const Vec3 t(frame.tx, frame.ty, frame.tz);
    if (lastTimestampNs_ != 0 && dt > 1e-3f && dt < 1.f) {
        const float speed = (t - lastT_).length() / dt;
        const float dot = std::fabs(frame.qx * lastQ_[0] + frame.qy * lastQ_[1] +
                                    frame.qz * lastQ_[2] + frame.qw * lastQ_[3]);
        const float turn = 2.f * std::acos(std::min(1.f, dot)) / dt;
        // Fast sweeps only lay down the coarse shape; slowing down adds detail.
        finest_ = speed > 0.8f || turn > 1.2f ? 4 : speed > 0.35f || turn > 0.6f ? 8 : 16;
    }
    lastTimestampNs_ = frame.timestampNs;
    lastT_ = t;
    lastQ_[0] = frame.qx; lastQ_[1] = frame.qy; lastQ_[2] = frame.qz; lastQ_[3] = frame.qw;
}

// A 3D plane is linear in image coordinates in inverse depth, so a small
// least-squares fit yields both a denoised depth and the exact plane the voxel
// distances are measured against. A wide window is tried first because phone
// depth errors span many pixels; where the surface is not that flat (an edge, a
// small object) the narrow one is used, and there a pixel that fits nothing
// keeps its own depth.
void FastFusion::buildSurfels(const std::vector<float>& depth, const std::vector<float>& trust,
                              const Intrinsics& K) {
    const int w = gridW_, h = gridH_;
    surfels_.resize(depth.size());
    auto confident = [&](size_t i) { return trust.empty() || trust[i] >= 0.9f; };

    // Summed-area tables of k, ku, kv, kuu, kuv, kvv, kq, kuq, kvq, kqq
    // (q = inverse depth, k = trust) make the wide fit independent of its size.
    constexpr int kSums = 10;
    const size_t row = static_cast<size_t>(w + 1) * kSums;
    integral_.assign(row * static_cast<size_t>(h + 1), 0.0);
    for (int y = 0; y < h; ++y) {
        double run[kSums] = {};
        for (int x = 0; x < w; ++x) {
            const size_t i = static_cast<size_t>(y) * w + x;
            if (depth[i] > kNear) {
                const double k = confident(i) ? 1.0 : 0.25, q = 1.0 / depth[i], u = x, v = y;
                const double value[kSums] = {k, k * u, k * v, k * u * u, k * u * v, k * v * v,
                                             k * q, k * u * q, k * v * q, k * q * q};
                for (int s = 0; s < kSums; ++s) run[s] += value[s];
            }
            double* out = &integral_[row * static_cast<size_t>(y + 1) + static_cast<size_t>(x + 1) * kSums];
            const double* up = out - row;
            for (int s = 0; s < kSums; ++s) out[s] = up[s] + run[s];
        }
    }

    struct Fit { double a, b, c; float rms; bool ok; };   // q = a*du + b*dv + c
    auto solve = [](const double* m, double u0, double v0, double minWeight) {
        Fit f{0, 0, 0, 0, false};
        const double k = m[0];
        if (k < minWeight) return f;
        const double mu = m[1] / k, mv = m[2] / k, mq = m[6] / k;
        const double uu = m[3] / k - mu * mu, uv = m[4] / k - mu * mv, vv = m[5] / k - mv * mv;
        const double uq = m[7] / k - mu * mq, vq = m[8] / k - mv * mq, qq = m[9] / k - mq * mq;
        const double det = uu * vv - uv * uv;
        if (det < 0.05) return f;
        f.a = (uq * vv - vq * uv) / det;
        f.b = (vq * uu - uq * uv) / det;
        f.c = mq + f.a * (u0 - mu) + f.b * (v0 - mv);
        f.rms = static_cast<float>(std::sqrt(std::max(0.0, qq - f.a * uq - f.b * vq)));
        f.ok = f.c > 1e-3;
        return f;
    };

    pool_.run(h, 6, [&](int y0, int y1) {
        for (int y = y0; y < y1; ++y) for (int x = 0; x < w; ++x) {
            const size_t i = static_cast<size_t>(y) * w + x;
            Surfel& s = surfels_[i];
            const float d = depth[i];
            s = Surfel{0.f, 0.f, 1.f, d, d, 1.f, confident(i), false};
            if (d <= kNear) {
                s.depth = 0.f;
                continue;
            }
            Fit fit{0, 0, 0, 0, false};
            for (const int r : {7, 4}) {
                const int xa = std::max(0, x - r), xb = std::min(w, x + r + 1);
                const int ya = std::max(0, y - r), yb = std::min(h, y + r + 1);
                double m[kSums];
                const double* A = &integral_[row * static_cast<size_t>(ya) + static_cast<size_t>(xa) * kSums];
                const double* B = &integral_[row * static_cast<size_t>(ya) + static_cast<size_t>(xb) * kSums];
                const double* C = &integral_[row * static_cast<size_t>(yb) + static_cast<size_t>(xa) * kSums];
                const double* D = &integral_[row * static_cast<size_t>(yb) + static_cast<size_t>(xb) * kSums];
                for (int k = 0; k < kSums; ++k) m[k] = D[k] - B[k] - C[k] + A[k];
                fit = solve(m, x, y, 0.15 * (2 * r + 1) * (2 * r + 1));
                if (!fit.ok) continue;
                const float allowed = 0.004f + 0.010f * d * d;
                fit.ok = fit.rms * d * d < allowed &&
                         std::fabs(static_cast<float>(1.0 / fit.c) - d) < 2.f * allowed;
                if (fit.ok) break;
            }
            if (!fit.ok) {
                double m[kSums] = {};
                int n = 0;
                const float reach = 0.03f + 0.08f * d;
                for (int yy = std::max(0, y - 2); yy <= std::min(h - 1, y + 2); ++yy) {
                    for (int xx = std::max(0, x - 2); xx <= std::min(w - 1, x + 2); ++xx) {
                        const size_t j = static_cast<size_t>(yy) * w + xx;
                        if (depth[j] <= kNear || std::fabs(depth[j] - d) > reach) continue;
                        const double k = confident(j) ? 1.0 : 0.25, q = 1.0 / depth[j];
                        const double value[kSums] = {k, k * xx, k * yy, k * xx * xx, k * xx * yy,
                                                     k * yy * yy, k * q, k * xx * q, k * yy * q, k * q * q};
                        for (int c = 0; c < kSums; ++c) m[c] += value[c];
                        ++n;
                    }
                }
                fit = solve(m, x, y, 0.0);
                const float allowed = 0.010f + 0.006f * d;
                fit.ok = n >= 10 && fit.ok && fit.rms * d * d < allowed &&
                         std::fabs(static_cast<float>(1.0 / fit.c) - d) < 1.5f * allowed;
            }
            if (!fit.ok) {
                // A doubtful pixel without a surface around it is a flyer.
                if (!s.confident) s.depth = 0.f;
                continue;
            }
            const float nx = static_cast<float>(fit.a) * K.fx, ny = static_cast<float>(fit.b) * K.fy;
            const float nz = static_cast<float>(fit.c - fit.a * (x - K.cx) - fit.b * (y - K.cy));
            const float length = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (length < 1e-6f) continue;
            const float il = 1.f / length;
            const float rx = (static_cast<float>(x) - K.cx) / K.fx, ry = (static_cast<float>(y) - K.cy) / K.fy;
            // N.ray == c for the ray through this pixel.
            const float cosine = static_cast<float>(fit.c) * il / std::sqrt(rx * rx + ry * ry + 1.f);
            if (cosine < (s.confident ? 0.08f : 0.16f)) {   // edge-on: unreliable
                s.depth = 0.f;
                continue;
            }
            s.nx = nx * il;
            s.ny = ny * il;
            s.nz = nz * il;
            s.offset = il;
            s.depth = static_cast<float>(1.0 / fit.c);
            s.weight = s.confident ? clampf(5.f * cosine / std::max(1.f, d * d * 0.4f), 2.f, 4.f) : 1.f;
        }
    });
}

// Replaces samples on a known floor or wall by that plane and closes the small
// gaps between them.
void FastFusion::usePlanes(const Mat3& R, const Vec3& t, const Intrinsics& K) {
    const int w = gridW_, h = gridH_;
    planeOf_.assign(surfels_.size(), -1);
    const Mat3 Rt = R.transposed();
    std::vector<SurfaceSample> samples;
    samples.reserve(surfels_.size() / 4);
    auto ray = [&](int x, int y) {
        return Vec3((static_cast<float>(x) - K.cx) / K.fx, (static_cast<float>(y) - K.cy) / K.fy, 1.f);
    };
    auto mapped = [&](int x, int y, const Surfel& s) {
        const Vec3 r = ray(x, y);
        return SurfaceSample{R * (r * s.depth) + t, R * Vec3(-s.nx, -s.ny, -s.nz), s.depth * r.length(),
                             s.confident};
    };
    for (int y = 0; y < h; y += 2) for (int x = 0; x < w; x += 2) {
        const Surfel& s = surfels_[static_cast<size_t>(y) * w + x];
        if (s.depth > 0.f && s.nx * s.nx + s.ny * s.ny > 1e-9f) samples.push_back(mapped(x, y, s));
    }
    planes_.observe(samples);
    const auto& planes = planes_.planes();

    auto lay = [&](Surfel& s, const PlaneMap::Plane& p, float amount, const Vec3& r) {
        const Vec3 n = Rt * p.normal;
        const float offset = p.normal.dot(t) - p.offset;   // camera height over the plane
        const float ox = s.nx * (1.f - amount) - n.x * amount, oy = s.ny * (1.f - amount) - n.y * amount,
                    oz = s.nz * (1.f - amount) - n.z * amount;
        const float l = std::sqrt(ox * ox + oy * oy + oz * oz);
        const float o = (s.offset * (1.f - amount) + offset * amount) / l;
        const float slope = (ox * r.x + oy * r.y + oz * r.z) / l;
        if (offset <= 0.f || slope < 0.06f) return false;
        s.nx = ox / l; s.ny = oy / l; s.nz = oz / l;
        s.offset = o;
        s.depth = o / slope;
        return true;
    };
    pool_.run(h, 8, [&](int y0, int y1) {
        for (int y = y0; y < y1; ++y) for (int x = 0; x < w; ++x) {
            const size_t i = static_cast<size_t>(y) * w + x;
            Surfel& s = surfels_[i];
            if (s.depth <= 0.f || planes.empty()) continue;
            const SurfaceSample m = mapped(x, y, s);
            const int p = planes_.match(m.position, m.normal, m.range, m.confident);
            if (p < 0) continue;
            const PlaneMap::Plane& plane = planes[static_cast<size_t>(p)];
            const float off = std::fabs(plane.distance(m.position)) /
                              PlaneMap::tolerance(m.range, m.confident);
            // Full strength in the middle, fading out so there is no step.
            const float amount = clampf((1.f - off) * 2.5f, 0.f, 1.f);
            if (!lay(s, plane, amount, ray(x, y))) continue;
            planeOf_[i] = static_cast<int16_t>(p);
            s.planar = amount > 0.5f;
        }
    });
    int planar = 0, measured = 0;
    constexpr int kReach = 7;
    for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
        const size_t i = static_cast<size_t>(y) * w + x;
        Surfel& s = surfels_[i];
        measured += s.depth > 0.f;
        planar += s.planar;
        if (s.depth > 0.f || planes.empty()) continue;
        int votes[4] = {-1, -1, -1, -1};
        for (int k = 1; k <= kReach; ++k) {
            if (votes[0] < 0 && x >= k) votes[0] = planeOf_[i - static_cast<size_t>(k)];
            if (votes[1] < 0 && x + k < w) votes[1] = planeOf_[i + static_cast<size_t>(k)];
            if (votes[2] < 0 && y >= k) votes[2] = planeOf_[i - static_cast<size_t>(k) * w];
            if (votes[3] < 0 && y + k < h) votes[3] = planeOf_[i + static_cast<size_t>(k) * w];
        }
        for (int a = 0; a < 2; ++a) {
            int same = 0;
            for (const int v : votes) same += v >= 0 && v == votes[a];
            if (votes[a] < 0 || same < 3) continue;
            Surfel filled{0.f, 0.f, 1.f, 1.f, 0.f, 1.f, false, true};
            if (lay(filled, planes[static_cast<size_t>(votes[a])], 1.f, ray(x, y)) && filled.depth < 5.f) {
                s = filled;
            }
            break;
        }
    }
    planarShare_ = measured ? static_cast<float>(planar) / static_cast<float>(measured) : 0.f;
}

void FastFusion::buildTiles() {
    const int w = gridW_, h = gridH_;
    tilesX_ = (w + kTile - 1) / kTile;
    tilesY_ = (h + kTile - 1) / kTile;
    tileFar_.assign(static_cast<size_t>(tilesX_) * tilesY_, 0.f);
    clear_.assign(surfels_.size(), 0.f);
    for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
        const size_t i = static_cast<size_t>(y) * w + x;
        const float d = surfels_[i].depth;
        float& f = tileFar_[static_cast<size_t>(y / kTile) * tilesX_ + x / kTile];
        f = std::max(f, d);
        if (d <= 0.f) continue;
        // Next to an outline the nearer surface counts, so looking past a chair
        // leg does not eat it.
        float nearest = d;
        for (int yy = std::max(0, y - 1); yy <= std::min(h - 1, y + 1); ++yy) {
            for (int xx = std::max(0, x - 1); xx <= std::min(w - 1, x + 1); ++xx) {
                const float e = surfels_[static_cast<size_t>(yy) * w + xx].depth;
                if (e > 0.f) nearest = std::min(nearest, e);
            }
        }
        clear_[i] = nearest;
    }
}

bool FastFusion::sampleField(const Vec3& p, float& sdf, Vec3& gradient) const {
    const float gx = p.x / kBlock, gy = p.y / kBlock, gz = p.z / kBlock;
    const int bx = floorInt(gx), by = floorInt(gy), bz = floorInt(gz);
    const int index = find(bx, by, bz);
    if (index < 0) return false;
    const Block& b = *blocks_[static_cast<size_t>(index)];
    const float scale = static_cast<float>(b.n);
    const float lx = (gx - static_cast<float>(bx)) * scale, ly = (gy - static_cast<float>(by)) * scale,
                lz = (gz - static_cast<float>(bz)) * scale;
    // The last cell of a block continues the one before it.
    const int i = std::min(static_cast<int>(lx), b.n - 2), j = std::min(static_cast<int>(ly), b.n - 2),
              k = std::min(static_cast<int>(lz), b.n - 2);
    const float fx = lx - static_cast<float>(i), fy = ly - static_cast<float>(j), fz = lz - static_cast<float>(k);
    float v[2][2][2];
    const float limit = 0.95f * truncation(b.n) / kUnit;
    for (int c = 0; c < 2; ++c) for (int e = 0; e < 2; ++e) for (int a = 0; a < 2; ++a) {
        const Voxel& s = b.at(i + a, j + e, k + c);
        if (s.weight < 6 || std::fabs(static_cast<float>(s.sdf)) > limit) return false;
        v[c][e][a] = static_cast<float>(s.sdf) * kUnit;
    }
    auto mix = [](float a, float c, float f) { return a + (c - a) * f; };
    const float x00 = mix(v[0][0][0], v[0][0][1], fx), x01 = mix(v[0][1][0], v[0][1][1], fx);
    const float x10 = mix(v[1][0][0], v[1][0][1], fx), x11 = mix(v[1][1][0], v[1][1][1], fx);
    const float y0 = mix(x00, x01, fy), y1 = mix(x10, x11, fy);
    sdf = mix(y0, y1, fz);
    const float inv = scale / kBlock;
    gradient.x = inv * mix(mix(v[0][0][1] - v[0][0][0], v[0][1][1] - v[0][1][0], fy),
                           mix(v[1][0][1] - v[1][0][0], v[1][1][1] - v[1][1][0], fy), fz);
    gradient.y = inv * mix(x01 - x00, x11 - x10, fz);
    gradient.z = inv * (y1 - y0);
    return true;
}

// Point-to-surface registration over yaw and shift with a prior: directions the
// view does not constrain (sliding along a bare wall) stay where the tracker
// put them. Returns the robust mean distance after the fit.
float FastFusion::alignFrom(MapCorrection& c, const Mat3& R, const Vec3& t, const Intrinsics& K,
                            float& before, float& share) const {
    before = share = 0.f;
    float after = 1.f;
    const MapCorrection start = c;
    double prior[4] = {1.0 / (0.012 * 0.012), 1.0 / (0.012 * 0.012), 1.0 / (0.012 * 0.012),
                       1.0 / (0.006 * 0.006)};
    double moved[4] = {};
    for (int round = 0; round < 6; ++round) {
        const Mat3 M = c.rotation() * R;
        const Vec3 eye = c.apply(t);
        double H[4][5] = {};
        double total = 0.0, weight = 0.0;
        int asked = 0, used = 0;
        for (int y = 1; y < gridH_; y += 3) for (int x = 1; x < gridW_; x += 3) {
            const Surfel& s = surfels_[static_cast<size_t>(y) * gridW_ + x];
            if (s.depth <= 0.f || !s.confident || s.depth > 4.5f) continue;
            // Near outlines the field bends away from the measured surface.
            if (s.offset < 0.45f * s.depth) continue;
            ++asked;
            const Vec3 local = M * (Vec3((static_cast<float>(x) - K.cx) / K.fx,
                                         (static_cast<float>(y) - K.cy) / K.fy, 1.f) * s.depth);
            float r;
            Vec3 g;
            if (!sampleField(local + eye, r, g)) continue;
            const float length = g.length();
            if (length < 0.4f || length > 1.6f) continue;
            const Vec3 n = M * Vec3(-s.nx, -s.ny, -s.nz);
            if (n.dot(g) < 0.75f * length) continue;
            ++used;
            const float sigma = 0.010f + 0.010f * s.depth * s.depth;
            const float robust = std::fabs(r) < 1.5f * sigma ? 1.f : 1.5f * sigma / std::fabs(r);
            const double k = robust / (sigma * sigma);
            // d(position)/d(yaw) = up x local
            const double J[4] = {g.x, g.y, g.z, g.x * local.z - g.z * local.x};
            for (int a = 0; a < 4; ++a) {
                for (int b = 0; b < 4; ++b) H[a][b] += k * J[a] * J[b];
                H[a][4] -= k * J[a] * r;
            }
            const double e = robust / sigma;
            total += e * std::fabs(r);
            weight += e;
        }
        share = asked ? static_cast<float>(used) / static_cast<float>(asked) : 0.f;
        if (used < 80) return 1.f;
        after = static_cast<float>(total / weight);
        if (round == 0) before = after;
        if (round == 5) break;
        // Blotchy errors make neighbours agree with each other: a frame is worth
        // a few dozen independent samples, not thousands.
        const double f = std::min(1.0, 40.0 / used);
        for (int a = 0; a < 4; ++a) {
            for (int b = 0; b < 5; ++b) H[a][b] *= f;
            H[a][a] += prior[a];
            H[a][4] -= prior[a] * moved[a];
        }
        for (int a = 0; a < 4; ++a) {
            for (int b = a + 1; b < 4; ++b) {
                const double q = H[b][a] / H[a][a];
                for (int e = a; e < 5; ++e) H[b][e] -= q * H[a][e];
            }
        }
        double d[4];
        for (int a = 3; a >= 0; --a) {
            d[a] = H[a][4];
            for (int b = a + 1; b < 4; ++b) d[a] -= H[a][b] * d[b];
            d[a] /= H[a][a];
        }
        for (int a = 0; a < 4; ++a) moved[a] += d[a];
        // Turn about the camera, then shift.
        const Vec3 at = eye + Vec3(static_cast<float>(d[0]), static_cast<float>(d[1]), static_cast<float>(d[2]));
        c.yaw += static_cast<float>(d[3]);
        c.shift = at - c.rotation() * t;
        if (std::fabs(d[0]) + std::fabs(d[1]) + std::fabs(d[2]) < 2e-4 && std::fabs(d[3]) < 1e-4) round = 4;
    }
    const Vec3 step = c.apply(t) - start.apply(t);
    if (step.length() > 0.15f || std::fabs(c.yaw - start.yaw) > 0.09f) {
        c = start;
        return before;
    }
    return after;
}

void FastFusion::align(const FrameInput& frame, const Intrinsics& K) {
    alignBefore_ = alignAfter_ = 0.f;
    if (integrated_.load() < 4) {
        jump_ = Jump::None;
        return;
    }
    const Mat3 R = arcoreToCvRotation(matFromQuat(frame.qx, frame.qy, frame.qz, frame.qw));
    const Vec3 t(frame.tx, frame.ty, frame.tz);
    MapCorrection best = correction_;
    float before = 0.f, share = 0.f;
    float after = alignFrom(best, R, t, K, before, share);
    bool good = share > 0.3f && after < 0.05f;
    bool jumped = false;
    if (jump_ != Jump::None) {
        MapCorrection other = jumpCorrection_;
        float otherBefore = 0.f, otherShare = 0.f;
        const float otherAfter = alignFrom(other, R, t, K, otherBefore, otherShare);
        const bool otherGood = otherShare > 0.3f && otherAfter < 0.05f;
        // More overlap and a closer fit wins.
        if (otherGood && (!good || otherShare / (otherAfter + 0.01f) > share / (after + 0.01f))) {
            best = other;
            before = otherBefore;
            after = otherAfter;
            good = jumped = true;
        }
        ++jumpTries_;
        if (good) jump_ = Jump::None;
        else if (jumpTries_ >= 10) jump_ = jumpLarge_ ? Jump::Lost : Jump::None;
    }
    alignBefore_ = before;
    alignAfter_ = after;
    if (!good || after > before) return;
    // Already on the surface: there is nothing to repair, and following the last
    // millimetres would let the shape of an object drag the map around it. After
    // a jump `before` describes the new place, which still has to be adopted.
    if (!jumped && before < 0.004f) return;
    std::lock_guard<std::mutex> lock(mutex_);
    correction_ = best;
}

void FastFusion::noteJump(const FrameInput& before, const FrameInput& after, bool large) {
    // If the user did not really move, map = C.before = C'.after.
    const Mat3 turned = matFromQuat(before.qx, before.qy, before.qz, before.qw) *
                        matFromQuat(after.qx, after.qy, after.qz, after.qw).transposed();
    const float turn = std::atan2(turned.at(0, 2) - turned.at(2, 0), turned.at(0, 0) + turned.at(2, 2));
    jumpCorrection_.yaw = correction_.yaw + turn;
    jumpCorrection_.shift = correction_.apply(Vec3(before.tx, before.ty, before.tz)) -
                            jumpCorrection_.rotation() * Vec3(after.tx, after.ty, after.tz);
    // A second jump during the search still starts from the last fused pose.
    jumpLarge_ = large || (jump_ != Jump::None && jumpLarge_);
    jumpTries_ = 0;
    jump_ = Jump::Searching;
}

MapCorrection FastFusion::correction() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return correction_;
}

void FastFusion::allocate(const Mat3& R, const Vec3& t, const Intrinsics& K) {
    std::vector<int> touched;
    int lx = 1 << 30, ly = 0, lz = 0, last = -1;
    for (int y = 0; y < gridH_; ++y) for (int x = 0; x < gridW_; ++x) {
        const Surfel& s = surfels_[static_cast<size_t>(y) * gridW_ + x];
        if (s.depth <= 0.f) continue;
        const Vec3 local((static_cast<float>(x) - K.cx) / K.fx, (static_cast<float>(y) - K.cy) / K.fy, 1.f);
        const Vec3 ray = R * local;
        const float d = s.depth;
        const int want = s.planar ? (d < 0.7f ? 8 : 4) : (d < 0.95f ? 16 : d < 2.4f ? 8 : 4);
        // At a grazing angle the band around the plane is longer along the ray.
        const float slope = s.nx * local.x + s.ny * local.y + s.nz;
        const float band = truncation(want) / std::max(0.3f, slope);
        const float from = std::max(kNear, d - band), to = d + band;
        const int steps = std::max(2, static_cast<int>(std::ceil((to - from) / kBlock * 2.5f)));
        int previous = -1;
        for (int k = 0; k <= steps; ++k) {
            const Vec3 p = t + ray * (from + (to - from) * static_cast<float>(k) / static_cast<float>(steps));
            const int bx = floorInt(p.x / kBlock), by = floorInt(p.y / kBlock), bz = floorInt(p.z / kBlock);
            if (bx != lx || by != ly || bz != lz) {
                lx = bx; ly = by; lz = bz;
                last = findOrCreate(bx, by, bz);
            }
            if (last < 0 || last == previous) continue;
            previous = last;
            Block& b = *blocks_[static_cast<size_t>(last)];
            if (b.seen++ == 0) touched.push_back(last);
            b.wantMedium += want >= 8;
            b.wantFine += want >= 16;
        }
    }
    // Several pixels must agree before a block gets finer: one flyer on a wall
    // is not detail.
    for (const int index : touched) {
        Block& b = *blocks_[static_cast<size_t>(index)];
        const int need = std::max(8, b.seen / 5);
        const int n = std::min(finest_, b.wantFine >= need ? 16 : b.wantMedium >= need ? 8 : 4);
        b.seen = b.wantMedium = b.wantFine = 0;
        if (n > b.n) refine(index, n);
    }
}

void FastFusion::gather(const Block& block, Neighbours& out) const {
    for (int k = 0; k < 27; ++k) {
        if (k == 13) {
            out.at[k] = &block;
            continue;
        }
        const int index = find(block.x + k % 3 - 1, block.y + k / 3 % 3 - 1, block.z + k / 9 - 1);
        out.at[k] = index >= 0 ? blocks_[static_cast<size_t>(index)].get() : nullptr;
    }
}

// Value at lattice point (i, j, k) in 0..n of the centre block. A point on a
// face shared with a coarser block takes the coarser block's value, so both
// sides triangulate the same field and no crack opens between resolutions.
FastFusion::Voxel FastFusion::node(const Neighbours& around, int n, int i, int j, int k) {
    const int c[3] = {i, j, k};
    int m = n;
    for (int o = 0; o < 8; ++o) {
        int at = 13;
        bool valid = true;
        for (int a = 0, step = 1; a < 3 && valid; ++a, step *= 3) {
            if (!((o >> a) & 1)) continue;
            if (c[a] == 0) at -= step;
            else if (c[a] == n) at += step;
            else valid = false;
        }
        if (valid && around.at[at]) m = std::min(m, around.at[at]->n);
    }
    auto stored = [&]() {
        int at = 13;
        int own[3];
        for (int a = 0, step = 1; a < 3; ++a, step *= 3) {
            own[a] = c[a];
            if (c[a] == n) {
                at += step;
                own[a] = 0;
            }
        }
        const Block* b = around.at[at];
        if (!b || b->n < n) return Voxel{};
        const int stride = b->n / n;
        return b->at(own[0] * stride, own[1] * stride, own[2] * stride);
    };
    if (m == n) return stored();
    const int ratio = n / m;
    float sdf = 0.f;
    int weight = 255;
    for (int o = 0; o < 8; ++o) {
        int q[3];
        float share = 1.f;
        for (int a = 0; a < 3; ++a) {
            const float f = static_cast<float>(c[a] % ratio) / static_cast<float>(ratio);
            q[a] = c[a] / ratio + ((o >> a) & 1);
            share *= (o >> a) & 1 ? f : 1.f - f;
        }
        if (share <= 0.f) continue;
        const Voxel v = node(around, m, q[0], q[1], q[2]);
        sdf += share * static_cast<float>(v.sdf);
        weight = std::min(weight, static_cast<int>(v.weight));
    }
    // The coarse side has not seen this spot, so there is nothing to line up with.
    if (weight == 0) return stored();
    Voxel out;
    out.weight = static_cast<uint8_t>(weight);
    out.sdf = static_cast<int16_t>(std::lround(clampf(sdf, -32000.f, 32000.f)));
    return out;
}

// Splits the voxels of a block, keeping the surface it already holds.
void FastFusion::refine(int index, int n) {
    Block& b = *blocks_[static_cast<size_t>(index)];
    const size_t size = static_cast<size_t>(n) * n * n;
    if (voxelCount_ + size > kMaxVoxels) {
        full_.store(true);
        return;
    }
    std::vector<Voxel> finer(size);
    bool empty = true;
    for (const Voxel& v : b.voxels) empty = empty && v.weight == 0;
    if (!empty) {
        Neighbours around;
        gather(b, around);
        const int m = b.n, ratio = n / m;
        std::vector<Voxel> coarse(static_cast<size_t>(m + 1) * (m + 1) * (m + 1));
        for (int k = 0; k <= m; ++k) for (int j = 0; j <= m; ++j) for (int i = 0; i <= m; ++i) {
            coarse[static_cast<size_t>((k * (m + 1) + j) * (m + 1) + i)] = node(around, m, i, j, k);
        }
        const float limit = truncation(n) / kUnit;
        for (int k = 0; k < n; ++k) for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) {
            const int c[3] = {i, j, k};
            float sdf = 0.f;
            int weight = 255;
            for (int o = 0; o < 8; ++o) {
                float share = 1.f;
                int q[3];
                for (int a = 0; a < 3; ++a) {
                    const float f = static_cast<float>(c[a] % ratio) / static_cast<float>(ratio);
                    q[a] = c[a] / ratio + ((o >> a) & 1);
                    share *= (o >> a) & 1 ? f : 1.f - f;
                }
                if (share <= 0.f) continue;
                const Voxel& v = coarse[static_cast<size_t>((q[2] * (m + 1) + q[1]) * (m + 1) + q[0])];
                sdf += share * static_cast<float>(v.sdf);
                weight = std::min(weight, static_cast<int>(v.weight));
            }
            if (weight == 0) continue;
            Voxel& v = finer[static_cast<size_t>((k * n + j) * n + i)];
            v.sdf = static_cast<int16_t>(std::lround(clampf(sdf, -limit, limit)));
            // Low weight: the close-up that asked for detail should win quickly.
            v.weight = static_cast<uint8_t>(std::min(weight, 8));
        }
    }
    voxelCount_ += size - b.voxels.size();
    if (b.n < 16 && n == 16) ++fineBlocks_;
    b.voxels.swap(finer);
    b.n = n;
    if (empty) return;
    for (int k = 0; k < 27; ++k) queue(find(b.x + k % 3 - 1, b.y + k / 3 % 3 - 1, b.z + k / 9 - 1));
}

bool FastFusion::possiblyVisible(const Block& block, const Mat3& Rt, const Vec3& t,
                                 const Intrinsics& K) const {
    const float radius = 0.87f * kBlock;
    const Vec3 c = Rt * (Vec3((static_cast<float>(block.x) + 0.5f) * kBlock,
                              (static_cast<float>(block.y) + 0.5f) * kBlock,
                              (static_cast<float>(block.z) + 0.5f) * kBlock) - t);
    if (c.z < -radius) return false;
    if (c.z < radius + kNear) return c.x * c.x + c.y * c.y < 4.f * radius * radius;
    const float iz = 1.f / (c.z - radius);
    const float ru = radius * K.fx * iz * 1.5f + 1.f, rv = radius * K.fy * iz * 1.5f + 1.f;
    const float u = c.x / c.z * K.fx + K.cx, v = c.y / c.z * K.fy + K.cy;
    const int x0 = std::max(0, static_cast<int>(u - ru)), x1 = std::min(gridW_ - 1, static_cast<int>(u + ru));
    const int y0 = std::max(0, static_cast<int>(v - rv)), y1 = std::min(gridH_ - 1, static_cast<int>(v + rv));
    if (u + ru < 0.f || v + rv < 0.f || x0 > x1 || y0 > y1) return false;
    float farthest = 0.f;
    for (int y = y0 / kTile; y <= y1 / kTile; ++y) for (int x = x0 / kTile; x <= x1 / kTile; ++x) {
        farthest = std::max(farthest, tileFar_[static_cast<size_t>(y) * tilesX_ + x]);
    }
    return farthest > 0.f && c.z - radius < farthest + 0.3f;
}

// Bit 0: surface changed. Bits 1-3: it changed on the low x/y/z face, which the
// neighbour on that side also triangulates.
int FastFusion::updateBlock(Block& block, const Mat3& Rt, const Vec3& t, const Intrinsics& K) const {
    int result = 0;
    const int n = block.n;
    const float size = kBlock / static_cast<float>(n);
    const float trunc = truncation(n);
    // Under a fiftieth of a voxel nothing visible moves; a settled wall then
    // costs no meshing at all.
    const float visible = 0.02f * size;
    const Vec3 stepX = Vec3(Rt.m[0], Rt.m[3], Rt.m[6]) * size;
    const Vec3 origin(static_cast<float>(block.x) * kBlock, static_cast<float>(block.y) * kBlock,
                      static_cast<float>(block.z) * kBlock);
    Voxel* voxel = block.voxels.data();
    for (int z = 0; z < n; ++z) for (int y = 0; y < n; ++y) {
        Vec3 p = Rt * (origin + Vec3(0.f, static_cast<float>(y) * size, static_cast<float>(z) * size) - t);
        for (int x = 0; x < n; ++x, ++voxel, p += stepX) {
            if (p.z < kNear) continue;
            const float iz = 1.f / p.z;
            const float u = p.x * iz * K.fx + K.cx, v = p.y * iz * K.fy + K.cy;
            if (u < -0.5f || v < -0.5f) continue;
            const int px = static_cast<int>(u + 0.5f), py = static_cast<int>(v + 0.5f);
            if (px >= gridW_ || py >= gridH_) continue;
            const size_t pixel = static_cast<size_t>(py) * gridW_ + px;
            const Surfel& s = surfels_[pixel];
            if (s.depth <= 0.f) continue;
            float sdf = s.offset - (s.nx * p.x + s.ny * p.y + s.nz * p.z);
            if (sdf < -trunc) continue;   // hidden behind the surface
            const int oldWeight = voxel->weight;
            float w, base;
            int cap;
            if (sdf < trunc) {
                if (!s.confident && oldWeight > kMaxGuessWeight) continue;
                w = s.weight;
                base = static_cast<float>(oldWeight);
                cap = s.confident ? kMaxWeight : kMaxGuessWeight;
            } else {
                // Seen empty. Depth errors grow with range, so a far surface must
                // be missed by more before it counts.
                if (p.z > clear_[pixel] - (0.03f + 0.035f * s.depth) || sdf < 0.03f + 0.03f * s.depth) continue;
                if (oldWeight >= kMinWeight && static_cast<float>(voxel->sdf) * kUnit >= trunc * 0.999f) continue;
                if (!s.confident && oldWeight > 2 * kMaxGuessWeight) continue;
                // Where something used to be, forget fast: a moved chair or a
                // surface drawn from a bad pose disappears within a few frames.
                sdf = trunc;
                w = s.confident ? 3.f : 1.f;
                base = std::min(static_cast<float>(oldWeight), s.confident ? 8.f : 12.f);
                cap = 20;
            }
            const float before = oldWeight ? static_cast<float>(voxel->sdf) * kUnit : sdf;
            const float after = (before * base + sdf * w) / (base + w);
            const int newWeight = std::max(std::min(cap, static_cast<int>(base + w + 0.5f)),
                                           sdf < trunc ? oldWeight : 0);
            voxel->sdf = pack(after);
            voxel->weight = static_cast<uint8_t>(newWeight);
            const bool crossed = (oldWeight < kMinWeight) != (newWeight < kMinWeight);
            // Small steps add up: a surface easing into place is redrawn too.
            const float moved = static_cast<float>(voxel->moved) + (after - before) / visible * 32.f;
            const bool redraw = crossed || std::fabs(moved) > 32.f;
            voxel->moved = redraw ? int8_t{0} : static_cast<int8_t>(std::lround(moved));
            if (redraw) {
                result |= 1 | (x == 0 ? 2 : 0) | (y == 0 ? 4 : 0) | (z == 0 ? 8 : 0);
            }
        }
    }
    return result;
}

void FastFusion::queue(int index) {
    if (index < 0) return;
    Block& b = *blocks_[static_cast<size_t>(index)];
    if (b.queued) return;
    b.queued = true;
    dirty_.push_back(index);
}

bool FastFusion::integrate(const FrameInput& frame, const std::vector<float>& depth,
                           const std::vector<float>& trust, const Intrinsics& K) {
    gridW_ = frame.depthWidth;
    gridH_ = frame.depthHeight;
    if (gridW_ < 8 || gridH_ < 8 || depth.size() != static_cast<size_t>(gridW_) * gridH_ ||
        (!trust.empty() && trust.size() != depth.size()) || !(K.fx > 1.f && K.fy > 1.f)) {
        return false;
    }
    const double start = now();
    trackMotion(frame);
    buildSurfels(depth, trust, K);
    align(frame, K);
    if (jump_ != Jump::None) return false;
    const Mat3 R = correction_.rotation() *
                   arcoreToCvRotation(matFromQuat(frame.qx, frame.qy, frame.qz, frame.qw));
    const Mat3 Rt = R.transposed();
    const Vec3 t = correction_.apply(Vec3(frame.tx, frame.ty, frame.tz));
    usePlanes(R, t, K);
    buildTiles();
    allocate(R, t, K);

    visible_.clear();
    for (size_t i = 0; i < blocks_.size(); ++i) {
        if (possiblyVisible(*blocks_[i], Rt, t, K)) visible_.push_back(static_cast<int>(i));
    }
    changed_.assign(visible_.size(), 0);
    pool_.run(static_cast<int>(visible_.size()), 8, [&](int begin, int end) {
        for (int i = begin; i < end; ++i) {
            changed_[static_cast<size_t>(i)] = static_cast<uint8_t>(updateBlock(
                *blocks_[static_cast<size_t>(visible_[static_cast<size_t>(i)])], Rt, t, K));
        }
    });
    for (size_t i = 0; i < visible_.size(); ++i) {
        const int mask = changed_[i];
        if (!mask) continue;
        Block& b = *blocks_[static_cast<size_t>(visible_[i])];
        queue(visible_[i]);
        if (b.fresh) {
            // Finer neighbours must now match the shared faces of this block.
            b.fresh = false;
            for (int k = 0; k < 27; ++k) {
                queue(find(b.x + k % 3 - 1, b.y + k / 3 % 3 - 1, b.z + k / 9 - 1));
            }
        }
        for (int k = 1; k < 8; ++k) {
            if (((mask >> 1) & k) != k) continue;
            queue(find(b.x - (k & 1), b.y - ((k >> 1) & 1), b.z - ((k >> 2) & 1)));
        }
    }
    blockCount_.store(static_cast<int>(blocks_.size()));
    integrateMs_.store(static_cast<float>((now() - start) * 1000.0));
    integrated_.fetch_add(1);

    if (now() >= nextTriangulate_ && !dirty_.empty()) {
        bool busy;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            busy = pendingPublish_;
        }
        if (!busy) {
            triangulateQueued();
            nextTriangulate_ = now() + 0.2;
        }
    }
    return !visible_.empty();
}

void FastFusion::triangulateQueued() {
    const double start = now();
    std::vector<std::shared_ptr<const SurfacePatch>> fresh(dirty_.size());
    pool_.run(static_cast<int>(dirty_.size()), 8, [&](int begin, int end) {
        for (int i = begin; i < end; ++i) {
            Block& b = *blocks_[static_cast<size_t>(dirty_[static_cast<size_t>(i)])];
            b.queued = false;
            fresh[static_cast<size_t>(i)] = triangulate(b);
        }
    });
    {
        std::lock_guard<std::mutex> lock(mutex_);
        patches_.resize(blocks_.size());
        for (size_t i = 0; i < dirty_.size(); ++i) {
            patches_[static_cast<size_t>(dirty_[i])] = std::move(fresh[i]);
        }
        publishPlanes_.clear();
        for (const PlaneMap::Plane& p : planes_.planes()) {
            if (p.settled()) publishPlanes_.push_back(p);
        }
        pendingPublish_ = true;
    }
    dirty_.clear();
    wake_.notify_one();
    meshMs_.store(static_cast<float>((now() - start) * 1000.0));
}

std::shared_ptr<const SurfacePatch> FastFusion::triangulate(const Block& block) const {
    // Samples of this block plus the shared layer on the high side.
    const int n = block.n, side = n + 1;
    Neighbours around;
    gather(block, around);
    bool uniform = true;
    for (const Block* b : around.at) uniform = uniform && (!b || b->n >= n);
    Voxel grid[17 * 17 * 17];
    bool negative = false, positive = false;
    for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const bool inside = x > 0 && y > 0 && z > 0 && x < n && y < n && z < n;
        Voxel v;
        if (inside) {
            v = block.at(x, y, z);
        } else if (uniform) {
            const Block* b = around.at[13 + (x == n) + 3 * (y == n) + 9 * (z == n)];
            if (b) {
                const int stride = b->n / n;
                v = b->at(x == n ? 0 : x * stride, y == n ? 0 : y * stride, z == n ? 0 : z * stride);
            }
        } else {
            v = node(around, n, x, y, z);
        }
        grid[(z * side + y) * side + x] = v;
        if (v.weight >= kMinWeight) (v.sdf < 0 ? negative : positive) = true;
    }
    if (!negative || !positive) return nullptr;

    auto patch = std::make_shared<SurfacePatch>();
    patch->level = static_cast<uint8_t>(n);
    int16_t vertexOf[17 * 17 * 17 * 3];
    std::memset(vertexOf, -1, sizeof(int16_t) * static_cast<size_t>(side) * side * side * 3);
    const float size = kBlock / static_cast<float>(n);
    for (int z = 0; z < n; ++z) for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) {
        const Voxel* corner[8];
        int cube = 0, sure = 0;
        bool known = true;
        for (int c = 0; c < 8 && known; ++c) {
            corner[c] = &grid[((z + kCorner[c][2]) * side + y + kCorner[c][1]) * side + x + kCorner[c][0]];
            known = corner[c]->weight > 0;
            sure += corner[c]->weight >= kMinWeight;
            if (corner[c]->sdf < 0) cube |= 1 << c;
        }
        // A cell on the rim of the seen area may lack a few observations.
        if (!known || sure < 5 || cube == 0 || cube == 255) continue;
        const int8_t* tri = mc::kTriTable[cube];
        for (int k = 0; k < 15 && tri[k] >= 0; k += 3) {
            uint16_t face[3];
            for (int j = 0; j < 3; ++j) {
                const int edge = tri[k + j];
                int a = kEdge[edge][0], b = kEdge[edge][1];
                const int axis = kEdgeAxis[edge];
                if (kCorner[a][axis] > kCorner[b][axis]) std::swap(a, b);
                const int e[3] = {x + kCorner[a][0], y + kCorner[a][1], z + kCorner[a][2]};
                int16_t& slot = vertexOf[((e[2] * side + e[1]) * side + e[0]) * 3 + axis];
                if (slot < 0) {
                    slot = static_cast<int16_t>(patch->vertices.size());
                    const float va = corner[a]->sdf, vb = corner[b]->sdf;
                    float at[3] = {static_cast<float>(e[0]), static_cast<float>(e[1]), static_cast<float>(e[2])};
                    at[axis] += va / (va - vb);   // signs differ on a cut edge
                    patch->vertices.push_back({static_cast<float>(block.x) * kBlock + at[0] * size,
                                               static_cast<float>(block.y) * kBlock + at[1] * size,
                                               static_cast<float>(block.z) * kBlock + at[2] * size,
                                               std::min(corner[a]->weight, corner[b]->weight)});
                    const int o1 = e[(axis + 1) % 3], o2 = e[(axis + 2) % 3];
                    if (o1 % n == 0 || o2 % n == 0) {
                        // Grid edge id in units of the finest voxel, plus the
                        // resolution it belongs to.
                        const int f = 16 / n;
                        const uint64_t gx = static_cast<uint32_t>(block.x * 16 + e[0] * f) & 0xFFFFFu;
                        const uint64_t gy = static_cast<uint32_t>(block.y * 16 + e[1] * f) & 0xFFFFFu;
                        const uint64_t gz = static_cast<uint32_t>(block.z * 16 + e[2] * f) & 0xFFFFFu;
                        const uint64_t level = n == 4 ? 0 : n == 8 ? 1 : 2;
                        patch->border.emplace_back(
                            static_cast<uint16_t>(slot),
                            gx << 44 | gy << 24 | gz << 4 | level << 2 | static_cast<uint64_t>(axis));
                    }
                }
                face[j] = static_cast<uint16_t>(slot);
            }
            if (face[0] == face[1] || face[1] == face[2] || face[0] == face[2]) continue;
            // The table winds towards the solid side; flip so normals face the viewer.
            patch->indices.push_back(face[0]);
            patch->indices.push_back(face[2]);
            patch->indices.push_back(face[1]);
        }
    }
    if (patch->indices.empty()) return nullptr;
    return patch;
}

void FastFusion::publisherLoop() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
        wake_.wait(lock, [this] { return stop_ || pendingPublish_; });
        if (stop_) return;
        const auto patches = patches_;
        const uint64_t epoch = epoch_;
        const auto planes = publishPlanes_;
        lock.unlock();
        const double start = now();
        std::shared_ptr<const MeshData> mesh = assembleSurface(patches, planes);
        const double cost = now() - start;
        publishMs_.store(static_cast<float>(cost * 1000.0));
        lock.lock();
        if (epoch == epoch_) {
            triangles_.store(static_cast<int>(mesh->triangleCount));
            vertices_.store(static_cast<int>(mesh->vertices.size()));
            snapshot_ = std::move(mesh);
            // Keep one core mostly free and the GPU upload rare on huge scans.
            const auto rest = std::chrono::duration<double>(clampf(static_cast<float>(cost) * 2.5f, 0.2f, 1.5f));
            wake_.wait_for(lock, rest, [this, epoch] { return stop_ || epoch != epoch_; });
            if (epoch == epoch_) pendingPublish_ = false;
        }
    }
}

std::shared_ptr<const MeshData> FastFusion::mesh() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return snapshot_;
}

std::shared_ptr<const MeshData> FastFusion::buildFullMesh() {
    if (!dirty_.empty()) triangulateQueued();
    std::vector<std::shared_ptr<const SurfacePatch>> patches;
    std::vector<PlaneMap::Plane> planes;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        patches = patches_;
        planes = publishPlanes_;
    }
    return assembleSurface(patches, planes);
}

}  // namespace recon
