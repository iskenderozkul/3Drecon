#include "fusion/fast_fusion.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "mesh/mc_tables.h"

namespace recon {
namespace {

constexpr int kMaxBlocks = 30000;      // 4 KB each, ~120 MB at the limit
constexpr int kMaxWeight = 60;
// A surface shows up after about two close or four distant observations.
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

inline uint8_t toByte(float v) { return static_cast<uint8_t>(clampf(v, 0.f, 255.f)); }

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

void FastFusion::reset(float voxelSize) {
    voxel_ = voxelSize;
    trunc_ = 3.f * voxelSize;
    blocks_.clear();
    std::fill(table_.begin(), table_.end(), -1);
    dirty_.clear();
    nextTriangulate_ = 0.0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++epoch_;
        patches_.clear();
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
    if (static_cast<int>(blocks_.size()) >= kMaxBlocks) {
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
    const size_t mask = table_.size() - 1;
    size_t i = hashBlock(x, y, z) & mask;
    while (table_[i] >= 0) i = (i + 1) & mask;
    table_[i] = index;
    return index;
}

// A 3D plane is linear in image coordinates in inverse depth, so a small
// least-squares fit yields both a denoised depth and the exact plane the voxel
// distances are measured against. Pixels on an edge fail the residual test and
// keep their own depth.
void FastFusion::buildSurfels(const std::vector<float>& depth, const Intrinsics& K) {
    const int w = gridW_, h = gridH_;
    surfels_.resize(depth.size());
    pool_.run(h, 8, [&](int y0, int y1) {
        for (int y = y0; y < y1; ++y) {
            for (int x = 0; x < w; ++x) {
                const size_t i = static_cast<size_t>(y) * w + x;
                Surfel& s = surfels_[i];
                const float d = depth[i];
                s.depth = d;
                if (d <= kNear) {
                    s.depth = 0.f;
                    continue;
                }
                s.nx = s.ny = 0.f;
                s.nz = 1.f;
                s.offset = d;
                s.weight = 1.f;

                float inv[25];
                int du[25], dv[25], n = 0;
                const float reach = 0.03f + 0.08f * d;
                float su = 0, sv = 0, suu = 0, suv = 0, svv = 0, sw = 0, suw = 0, svw = 0;
                for (int dy = -2; dy <= 2; ++dy) {
                    const int yy = y + dy;
                    if (yy < 0 || yy >= h) continue;
                    for (int dx = -2; dx <= 2; ++dx) {
                        const int xx = x + dx;
                        if (xx < 0 || xx >= w) continue;
                        const float e = depth[static_cast<size_t>(yy) * w + xx];
                        if (e <= kNear || std::fabs(e - d) > reach) continue;
                        const float iw = 1.f / e, fu = static_cast<float>(dx),
                                    fv = static_cast<float>(dy);
                        inv[n] = iw;
                        du[n] = dx;
                        dv[n] = dy;
                        ++n;
                        su += fu; sv += fv; suu += fu * fu; suv += fu * fv; svv += fv * fv;
                        sw += iw; suw += fu * iw; svw += fv * iw;
                    }
                }
                if (n < 10) continue;
                const float in = 1.f / static_cast<float>(n);
                const float cuu = suu - su * su * in, cuv = suv - su * sv * in,
                            cvv = svv - sv * sv * in;
                const float cuw = suw - su * sw * in, cvw = svw - sv * sw * in;
                const float det = cuu * cvv - cuv * cuv;
                if (det < 1.f) continue;
                const float a = (cuw * cvv - cvw * cuv) / det;
                const float b = (cvw * cuu - cuw * cuv) / det;
                const float c = (sw - a * su - b * sv) * in;
                if (c < 1e-3f) continue;
                float squared = 0.f;
                for (int k = 0; k < n; ++k) {
                    const float r = a * static_cast<float>(du[k]) +
                                    b * static_cast<float>(dv[k]) + c - inv[k];
                    squared += r * r;
                }
                // Inverse-depth residual converted to metres.
                const float rms = std::sqrt(squared * in) * d * d;
                const float tolerance = 0.010f + 0.006f * d;
                if (rms > tolerance || std::fabs(1.f / c - d) > 1.5f * tolerance) continue;
                const float nx = a * K.fx, ny = b * K.fy;
                const float nz = c - a * (static_cast<float>(x) - K.cx) -
                                 b * (static_cast<float>(y) - K.cy);
                const float length = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (length < 1e-6f) continue;
                const float il = 1.f / length;
                const float rx = (static_cast<float>(x) - K.cx) / K.fx;
                const float ry = (static_cast<float>(y) - K.cy) / K.fy;
                // N.ray == c for the ray through this pixel.
                const float cosine = c * il / std::sqrt(rx * rx + ry * ry + 1.f);
                if (cosine < 0.08f) {   // edge-on: the depth itself is unreliable
                    s.depth = 0.f;
                    continue;
                }
                s.nx = nx * il;
                s.ny = ny * il;
                s.nz = nz * il;
                s.offset = il;
                s.depth = 1.f / c;
                s.weight = clampf(4.f * cosine / std::max(1.f, d * d * 0.5f), 1.f, 3.f);
            }
        }
    });

    tilesX_ = (w + kTile - 1) / kTile;
    tilesY_ = (h + kTile - 1) / kTile;
    tileFar_.assign(static_cast<size_t>(tilesX_) * tilesY_, 0.f);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            float& f = tileFar_[static_cast<size_t>(y / kTile) * tilesX_ + x / kTile];
            f = std::max(f, surfels_[static_cast<size_t>(y) * w + x].depth);
        }
    }
}

void FastFusion::allocate(const Mat3& R, const Vec3& t, const Intrinsics& K) {
    const float blockSize = 8.f * voxel_;
    const float inv = 1.f / blockSize;
    int lx = 1 << 30, ly = 0, lz = 0;
    for (int y = 0; y < gridH_; ++y) {
        for (int x = 0; x < gridW_; ++x) {
            const Surfel& s = surfels_[static_cast<size_t>(y) * gridW_ + x];
            if (s.depth <= 0.f) continue;
            const Vec3 ray = R * Vec3((static_cast<float>(x) - K.cx) / K.fx,
                                      (static_cast<float>(y) - K.cy) / K.fy, 1.f);
            // At a grazing angle the band around the plane is longer along the ray.
            const float slope = s.nx * ((static_cast<float>(x) - K.cx) / K.fx) +
                                s.ny * ((static_cast<float>(y) - K.cy) / K.fy) + s.nz;
            const float band = trunc_ / std::max(0.3f, slope);
            const float from = std::max(kNear, s.depth - band), to = s.depth + band;
            const int steps = std::max(2, static_cast<int>(std::ceil((to - from) * inv * 2.5f)));
            for (int k = 0; k <= steps; ++k) {
                const float z = from + (to - from) * static_cast<float>(k) /
                                           static_cast<float>(steps);
                const Vec3 p = t + ray * z;
                const int bx = static_cast<int>(std::floor(p.x * inv));
                const int by = static_cast<int>(std::floor(p.y * inv));
                const int bz = static_cast<int>(std::floor(p.z * inv));
                if (bx == lx && by == ly && bz == lz) continue;
                lx = bx;
                ly = by;
                lz = bz;
                findOrCreate(bx, by, bz);
            }
        }
    }
}

bool FastFusion::possiblyVisible(const Block& block, const Mat3& Rt, const Vec3& t,
                                 const Intrinsics& K) const {
    const float size = 8.f * voxel_;
    const float radius = 0.87f * size;
    const Vec3 c = Rt * (Vec3((static_cast<float>(block.x) + 0.5f) * size,
                              (static_cast<float>(block.y) + 0.5f) * size,
                              (static_cast<float>(block.z) + 0.5f) * size) - t);
    if (c.z < -radius) return false;
    if (c.z < radius + kNear) return c.x * c.x + c.y * c.y < 4.f * radius * radius;
    const float iz = 1.f / (c.z - radius);
    const float ru = radius * K.fx * iz * 1.5f + 1.f, rv = radius * K.fy * iz * 1.5f + 1.f;
    const float u = c.x / c.z * K.fx + K.cx, v = c.y / c.z * K.fy + K.cy;
    const int x0 = std::max(0, static_cast<int>(u - ru)), x1 = std::min(gridW_ - 1, static_cast<int>(u + ru));
    const int y0 = std::max(0, static_cast<int>(v - rv)), y1 = std::min(gridH_ - 1, static_cast<int>(v + rv));
    if (u + ru < 0.f || v + rv < 0.f || x0 > x1 || y0 > y1) return false;
    float farthest = 0.f;
    for (int y = y0 / kTile; y <= y1 / kTile; ++y) {
        for (int x = x0 / kTile; x <= x1 / kTile; ++x) {
            farthest = std::max(farthest, tileFar_[static_cast<size_t>(y) * tilesX_ + x]);
        }
    }
    return farthest > 0.f && c.z - radius < farthest + 4.f * trunc_;
}

int FastFusion::updateBlock(Block& block, const FrameInput& frame, const Mat3& Rt, const Vec3& t,
                            const Intrinsics& K, const float* toImage) const {
    int result = 0;
    const float invTrunc = 1.f / trunc_;
    const Vec3 stepX = Vec3(Rt.m[0], Rt.m[3], Rt.m[6]) * voxel_;
    Voxel* voxel = block.voxels;
    for (int z = 0; z < 8; ++z) {
        for (int y = 0; y < 8; ++y) {
            Vec3 p = Rt * (Vec3((static_cast<float>(block.x * 8) + 0.5f) * voxel_,
                                (static_cast<float>(block.y * 8 + y) + 0.5f) * voxel_,
                                (static_cast<float>(block.z * 8 + z) + 0.5f) * voxel_) - t);
            for (int x = 0; x < 8; ++x, ++voxel, p += stepX) {
                if (p.z < kNear) continue;
                const float iz = 1.f / p.z;
                const float u = p.x * iz * K.fx + K.cx, v = p.y * iz * K.fy + K.cy;
                if (u < 0.f || v < 0.f) continue;
                const int px = static_cast<int>(u + 0.5f), py = static_cast<int>(v + 0.5f);
                if (px >= gridW_ || py >= gridH_) continue;
                const Surfel& s = surfels_[static_cast<size_t>(py) * gridW_ + px];
                if (s.depth <= 0.f) continue;
                float sdf = (s.offset - (s.nx * p.x + s.ny * p.y + s.nz * p.z)) * invTrunc;
                if (sdf < -1.f) continue;   // hidden behind the surface
                const bool nearSurface = sdf < 1.f;
                sdf = std::min(sdf, 1.f);
                const float before = static_cast<float>(voxel->sdf) * (1.f / 32767.f);
                const int oldWeight = voxel->weight;
                if (!nearSurface && oldWeight >= kMinWeight && voxel->sdf == 32767) continue;

                // Seen empty where something used to be: forget faster, so a moved
                // chair or an early bad sample disappears within a second.
                const float w = nearSurface ? s.weight : 2.f;
                const float base = !nearSurface && before < 1.f
                                       ? std::min(static_cast<float>(oldWeight), 20.f)
                                       : static_cast<float>(oldWeight);
                const float after = (before * base + sdf * w) / (base + w);
                const int newWeight = std::min(kMaxWeight, static_cast<int>(base + w + 0.5f));
                voxel->sdf = static_cast<int16_t>(std::lround(after * 32767.f));
                voxel->weight = static_cast<uint8_t>(newWeight);

                if (nearSurface && std::fabs(sdf) < 0.6f) {
                    const float iu = toImage[0] * u + toImage[1] * v + toImage[2];
                    const float iv = toImage[3] * u + toImage[4] * v + toImage[5];
                    if (iu >= 0.f && iv >= 0.f && iu < static_cast<float>(frame.width) &&
                        iv < static_cast<float>(frame.height)) {
                        const int cx = static_cast<int>(iu), cy = static_cast<int>(iv);
                        const size_t chroma = static_cast<size_t>(cy / 2) * (frame.width / 2) + cx / 2;
                        if (chroma < frame.u.size()) {
                            const float Y = 1.164f * (static_cast<float>(
                                frame.y[static_cast<size_t>(cy) * frame.width + cx]) - 16.f);
                            const float U = static_cast<float>(frame.u[chroma]) - 128.f;
                            const float V = static_cast<float>(frame.v[chroma]) - 128.f;
                            const float cw = static_cast<float>(voxel->colorWeight);
                            const float k = s.weight / (cw + s.weight);
                            voxel->r = toByte(voxel->r + (toByte(Y + 1.596f * V) - voxel->r) * k + 0.5f);
                            voxel->g = toByte(voxel->g + (toByte(Y - 0.813f * V - 0.391f * U) - voxel->g) * k + 0.5f);
                            voxel->b = toByte(voxel->b + (toByte(Y + 2.018f * U) - voxel->b) * k + 0.5f);
                            voxel->colorWeight = static_cast<uint8_t>(std::min(30.f, cw + s.weight));
                        }
                    }
                }

                const bool crossed = (oldWeight < kMinWeight) != (newWeight < kMinWeight);
                // Under half a millimetre nothing visible moves; a settled wall
                // then costs no meshing at all.
                if (crossed || std::fabs(after - before) * trunc_ > 0.0005f) {
                    result |= 1 | (x == 0 ? 2 : 0) | (y == 0 ? 4 : 0) | (z == 0 ? 8 : 0);
                }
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
                           const Intrinsics& K) {
    gridW_ = frame.depthWidth;
    gridH_ = frame.depthHeight;
    if (gridW_ < 8 || gridH_ < 8 || depth.size() != static_cast<size_t>(gridW_) * gridH_ ||
        !(K.fx > 1.f && K.fy > 1.f)) {
        return false;
    }
    const double start = now();
    const Mat3 R = arcoreToCvRotation(matFromQuat(frame.qx, frame.qy, frame.qz, frame.qw));
    const Mat3 Rt = R.transposed();
    const Vec3 t(frame.tx, frame.ty, frame.tz);
    buildSurfels(depth, K);
    allocate(R, t, K);

    // Depth pixel -> camera image pixel. ARCore crops the depth map to the
    // display aspect, so this is the inverse of the measured affine transform.
    float toImage[6];
    {
        const float* m = frame.depthTransform;
        const float det = m[0] * m[4] - m[1] * m[3];
        const float W = static_cast<float>(frame.width), H = static_cast<float>(frame.height);
        const float gw = 1.f / static_cast<float>(gridW_), gh = 1.f / static_cast<float>(gridH_);
        if (std::fabs(det) > 1e-6f) {
            const float i00 = m[4] / det, i01 = -m[1] / det, i10 = -m[3] / det, i11 = m[0] / det;
            const float ou = 0.5f * gw - m[2], ov = 0.5f * gh - m[5];
            toImage[0] = W * i00 * gw; toImage[1] = W * i01 * gh; toImage[2] = W * (i00 * ou + i01 * ov);
            toImage[3] = H * i10 * gw; toImage[4] = H * i11 * gh; toImage[5] = H * (i10 * ou + i11 * ov);
        } else {
            toImage[0] = W * gw; toImage[1] = 0.f; toImage[2] = 0.f;
            toImage[3] = 0.f; toImage[4] = H * gh; toImage[5] = 0.f;
        }
    }

    visible_.clear();
    for (size_t i = 0; i < blocks_.size(); ++i) {
        if (possiblyVisible(*blocks_[i], Rt, t, K)) visible_.push_back(static_cast<int>(i));
    }
    changed_.assign(visible_.size(), 0);
    pool_.run(static_cast<int>(visible_.size()), 16, [&](int begin, int end) {
        for (int i = begin; i < end; ++i) {
            changed_[static_cast<size_t>(i)] = static_cast<uint8_t>(
                updateBlock(*blocks_[static_cast<size_t>(visible_[static_cast<size_t>(i)])], frame,
                            Rt, t, K, toImage));
        }
    });
    for (size_t i = 0; i < visible_.size(); ++i) {
        const int mask = changed_[i];
        if (!mask) continue;
        const Block& b = *blocks_[static_cast<size_t>(visible_[i])];
        queue(visible_[i]);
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
            nextTriangulate_ = now() + 0.1;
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
        pendingPublish_ = true;
    }
    dirty_.clear();
    wake_.notify_one();
    meshMs_.store(static_cast<float>((now() - start) * 1000.0));
}

std::shared_ptr<const SurfacePatch> FastFusion::triangulate(const Block& block) const {
    // Samples of this block plus one layer of the neighbours on the high side.
    const Voxel* grid[9][9][9];
    static const Voxel kEmpty{};
    const Block* neighbour[8];
    neighbour[0] = &block;
    for (int k = 1; k < 8; ++k) {
        const int index = find(block.x + (k & 1), block.y + ((k >> 1) & 1), block.z + ((k >> 2) & 1));
        neighbour[k] = index >= 0 ? blocks_[static_cast<size_t>(index)].get() : nullptr;
    }
    bool negative = false, positive = false;
    for (int z = 0; z < 9; ++z) for (int y = 0; y < 9; ++y) for (int x = 0; x < 9; ++x) {
        const Block* b = neighbour[(x >> 3) | (y >> 3) << 1 | (z >> 3) << 2];
        const Voxel* v = b ? &b->voxels[((z & 7) * 8 + (y & 7)) * 8 + (x & 7)] : &kEmpty;
        grid[z][y][x] = v;
        if (v->weight >= kMinWeight) (v->sdf < 0 ? negative : positive) = true;
    }
    if (!negative || !positive) return nullptr;

    auto patch = std::make_shared<SurfacePatch>();
    int16_t vertexOf[9 * 9 * 9 * 3];
    std::memset(vertexOf, -1, sizeof(vertexOf));
    for (int z = 0; z < 8; ++z) for (int y = 0; y < 8; ++y) for (int x = 0; x < 8; ++x) {
        const Voxel* corner[8];
        int cube = 0;
        bool known = true;
        for (int c = 0; c < 8 && known; ++c) {
            corner[c] = grid[z + kCorner[c][2]][y + kCorner[c][1]][x + kCorner[c][0]];
            known = corner[c]->weight >= kMinWeight;
            if (corner[c]->sdf < 0) cube |= 1 << c;
        }
        if (!known || cube == 0 || cube == 255) continue;
        const int8_t* tri = mc::kTriTable[cube];
        for (int k = 0; k < 15 && tri[k] >= 0; k += 3) {
            uint16_t face[3];
            for (int j = 0; j < 3; ++j) {
                const int edge = tri[k + j];
                int a = kEdge[edge][0], b = kEdge[edge][1];
                const int axis = kEdgeAxis[edge];
                if (kCorner[a][axis] > kCorner[b][axis]) std::swap(a, b);
                const int ex = x + kCorner[a][0], ey = y + kCorner[a][1], ez = z + kCorner[a][2];
                int16_t& slot = vertexOf[((ez * 9 + ey) * 9 + ex) * 3 + axis];
                if (slot < 0) {
                    slot = static_cast<int16_t>(patch->vertices.size());
                    const float va = corner[a]->sdf, vb = corner[b]->sdf;
                    const float f = va / (va - vb);   // signs differ on a cut edge
                    float at[3] = {static_cast<float>(block.x * 8 + ex) + 0.5f,
                                   static_cast<float>(block.y * 8 + ey) + 0.5f,
                                   static_cast<float>(block.z * 8 + ez) + 0.5f};
                    at[axis] += f;
                    // The colour of the closer sample that has one.
                    const Voxel* c = f < 0.5f ? corner[a] : corner[b];
                    if (c->colorWeight == 0) c = c == corner[a] ? corner[b] : corner[a];
                    patch->vertices.push_back({at[0] * voxel_, at[1] * voxel_, at[2] * voxel_,
                                               c->r, c->g, c->b, 255});
                    const int e[3] = {ex, ey, ez};
                    const int o1 = e[(axis + 1) % 3], o2 = e[(axis + 2) % 3];
                    if ((o1 & 7) == 0 || (o2 & 7) == 0) {
                        const uint64_t gx = static_cast<uint32_t>(block.x * 8 + ex) & 0xFFFFFu;
                        const uint64_t gy = static_cast<uint32_t>(block.y * 8 + ey) & 0xFFFFFu;
                        const uint64_t gz = static_cast<uint32_t>(block.z * 8 + ez) & 0xFFFFFu;
                        patch->border.emplace_back(
                            static_cast<uint16_t>(slot),
                            gx << 42 | gy << 22 | gz << 2 | static_cast<uint64_t>(axis));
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
        const float voxel = voxel_;
        lock.unlock();
        const double start = now();
        std::shared_ptr<const MeshData> mesh = assembleSurface(patches, voxel);
        const double cost = now() - start;
        publishMs_.store(static_cast<float>(cost * 1000.0));
        lock.lock();
        if (epoch == epoch_) {
            triangles_.store(static_cast<int>(mesh->triangleCount));
            vertices_.store(static_cast<int>(mesh->vertices.size()));
            snapshot_ = std::move(mesh);
            // Keep one core mostly free and the GPU upload rare on huge scans.
            const auto rest = std::chrono::duration<double>(std::min(1.5, cost * 1.5));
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
    {
        std::lock_guard<std::mutex> lock(mutex_);
        patches = patches_;
    }
    return assembleSurface(patches, voxel_);
}

}  // namespace recon
