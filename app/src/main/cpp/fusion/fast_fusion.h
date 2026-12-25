#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "core/frame.h"
#include "fusion/surface_assembler.h"
#include "fusion/worker_pool.h"

namespace recon {

// Depth fusion built for scanning speed. Every depth map updates a sparse TSDF
// in a few milliseconds, only blocks whose surface really changed are
// re-triangulated, and joining/cleaning the display mesh happens on a separate
// thread, so the cost of a frame does not grow with the size of the scan.
//
// integrate()/reset()/buildFullMesh() belong to one fusion thread; the mesh and
// the counters may be read from anywhere.
class FastFusion {
public:
    FastFusion();
    ~FastFusion();
    FastFusion(const FastFusion&) = delete;
    FastFusion& operator=(const FastFusion&) = delete;

    void reset(float voxelSize);
    float voxelSize() const { return voxel_; }

    // depth is in metres on the frame's depth grid (0 = no measurement) with
    // intrinsics K. Returns false when it holds nothing usable.
    bool integrate(const FrameInput& frame, const std::vector<float>& depth, const Intrinsics& K);

    std::shared_ptr<const MeshData> mesh() const;
    // Triangulates everything still queued and joins it synchronously.
    std::shared_ptr<const MeshData> buildFullMesh();

    int triangleCount() const { return triangles_.load(); }
    int vertexCount() const { return vertices_.load(); }
    int blockCount() const { return blockCount_.load(); }
    uint64_t integratedFrames() const { return integrated_.load(); }
    bool full() const { return full_.load(); }
    float integrateMs() const { return integrateMs_.load(); }
    float meshMs() const { return meshMs_.load(); }
    float publishMs() const { return publishMs_.load(); }

private:
    struct Voxel {
        int16_t sdf = 32767;   // scaled by the truncation distance
        uint8_t weight = 0;
        uint8_t colorWeight = 0;
        uint8_t r = 200, g = 200, b = 200;
        uint8_t pad = 0;
    };
    struct Block {
        int x, y, z;
        Voxel voxels[512];
        bool queued = false;
    };
    // Local plane seen by one depth pixel, in camera space:
    // signed distance of p = offset - n.p, positive in front of the surface.
    struct Surfel {
        float nx, ny, nz, offset;
        float depth;
        float weight;
    };

    void buildSurfels(const std::vector<float>& depth, const Intrinsics& K);
    void allocate(const Mat3& R, const Vec3& t, const Intrinsics& K);
    // Bit 0: surface changed. Bits 1-3: it changed on the low x/y/z face, which
    // the neighbour on that side also triangulates.
    int updateBlock(Block& block, const FrameInput& frame, const Mat3& Rt, const Vec3& t,
                    const Intrinsics& K, const float* toImage) const;
    bool possiblyVisible(const Block& block, const Mat3& Rt, const Vec3& t,
                         const Intrinsics& K) const;
    void queue(int index);
    void triangulateQueued();
    std::shared_ptr<const SurfacePatch> triangulate(const Block& block) const;
    int find(int x, int y, int z) const;
    int findOrCreate(int x, int y, int z);
    void growTable();
    void publisherLoop();

    float voxel_ = 0.025f;
    float trunc_ = 0.075f;
    WorkerPool pool_;
    std::vector<std::unique_ptr<Block>> blocks_;
    std::vector<int32_t> table_;
    std::vector<int> dirty_;
    std::vector<Surfel> surfels_;
    std::vector<float> tileFar_;
    int gridW_ = 0, gridH_ = 0, tilesX_ = 0, tilesY_ = 0;
    std::vector<int> visible_;
    std::vector<uint8_t> changed_;

    // Patches by block index, handed to the publisher as shared immutable data.
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::vector<std::shared_ptr<const SurfacePatch>> patches_;
    std::shared_ptr<const MeshData> snapshot_ = std::make_shared<MeshData>();
    uint64_t epoch_ = 0;       // bumped by reset(); drops a stale publish
    bool pendingPublish_ = false;
    bool stop_ = false;
    double nextTriangulate_ = 0.0;

    std::atomic<int> triangles_{0}, vertices_{0}, blockCount_{0};
    std::atomic<uint64_t> integrated_{0};
    std::atomic<bool> full_{false};
    std::atomic<float> integrateMs_{0.f}, meshMs_{0.f}, publishMs_{0.f};
    std::thread publisher_;
};

}  // namespace recon
