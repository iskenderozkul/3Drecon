#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "core/frame.h"
#include "fusion/plane_map.h"
#include "fusion/surface_assembler.h"
#include "fusion/worker_pool.h"

namespace recon {

// Yaw and shift that take tracker coordinates to map coordinates. Roll and
// pitch come from gravity and do not drift, so they are never touched.
struct MapCorrection {
    float yaw = 0.f;
    Vec3 shift{0.f, 0.f, 0.f};
    Mat3 rotation() const { return matFromQuat(0.f, std::sin(yaw * 0.5f), 0.f, std::cos(yaw * 0.5f)); }
    Vec3 apply(const Vec3& p) const { return rotation() * p + shift; }
};

// Depth fusion built for scanning speed on noisy phone depth:
//  - the map is a sparse grid of 20 cm blocks holding 5, 2.5 or 1.25 cm voxels:
//    coarse while moving fast, far away or on plain walls, fine on close objects;
//  - every depth map is first registered against the map, so returning to a place
//    does not draw it twice when the tracker has drifted;
//  - samples on known floors and walls are fused as that plane (PlaneMap);
//  - only changed blocks are re-triangulated and the display mesh is joined on a
//    separate thread, so a frame does not get slower as the scan grows.
//
// integrate()/reset()/buildFullMesh() belong to one fusion thread; the mesh, the
// correction and the counters may be read from anywhere.
class FastFusion {
public:
    FastFusion();
    ~FastFusion();
    FastFusion(const FastFusion&) = delete;
    FastFusion& operator=(const FastFusion&) = delete;

    void reset();

    // depth is in metres on the frame's depth grid (0 = no measurement) with
    // intrinsics K. trust holds 0..1 per pixel; empty means fully trusted.
    // Returns false when it holds nothing usable.
    bool integrate(const FrameInput& frame, const std::vector<float>& depth,
                   const std::vector<float>& trust, const Intrinsics& K);

    // The tracker's world jumped between two poses that belong to nearly the
    // same real place. The next depth map decides whether the map moved too.
    void noteJump(const FrameInput& before, const FrameInput& after, bool large);
    // A jump of `large` size is not fused until a depth map fits the map again.
    enum class Jump { None, Searching, Lost };
    Jump jump() const { return jump_; }

    MapCorrection correction() const;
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
    int planeCount() const { return static_cast<int>(planes_.planes().size()); }
    float planarShare() const { return planarShare_; }
    // Mean distance of the last depth map to the map before/after registration.
    float alignBefore() const { return alignBefore_; }
    float alignAfter() const { return alignAfter_; }
    int fineBlocks() const { return fineBlocks_; }

private:
    struct Voxel {
        int16_t sdf = 32767;   // in kUnit metres, positive in front of the surface
        uint8_t weight = 0;
        int8_t moved = 0;      // change since the block was last redrawn
    };
    struct Block {
        int x, y, z;
        int n;                 // voxels per side: 4, 8 or 16
        std::vector<Voxel> voxels;
        bool queued = false;
        bool fresh = true;     // never triangulated
        int wantMedium = 0, wantFine = 0, seen = 0;   // votes of this frame
        const Voxel& at(int i, int j, int k) const {
            return voxels[static_cast<size_t>((k * n + j) * n + i)];
        }
    };
    // Local plane seen by one depth pixel, in camera space:
    // signed distance of p = offset - n.p, positive in front of the surface.
    struct Surfel {
        float nx, ny, nz, offset;
        float depth;           // 0 = nothing measured
        float weight;
        bool confident, planar;
    };
    struct Neighbours { const Block* at[27]; };

    void buildSurfels(const std::vector<float>& depth, const std::vector<float>& trust,
                      const Intrinsics& K);
    void usePlanes(const Mat3& R, const Vec3& t, const Intrinsics& K);
    void buildTiles();
    void trackMotion(const FrameInput& frame);
    // Finds the correction that lays the depth map onto the existing surface.
    void align(const FrameInput& frame, const Intrinsics& K);
    float alignFrom(MapCorrection& c, const Mat3& R, const Vec3& t, const Intrinsics& K,
                    float& before, float& share) const;
    bool sampleField(const Vec3& p, float& sdf, Vec3& gradient) const;

    void allocate(const Mat3& R, const Vec3& t, const Intrinsics& K);
    void refine(int index, int n);
    int updateBlock(Block& block, const Mat3& Rt, const Vec3& t, const Intrinsics& K) const;
    bool possiblyVisible(const Block& block, const Mat3& Rt, const Vec3& t,
                         const Intrinsics& K) const;
    void queue(int index);
    void triangulateQueued();
    std::shared_ptr<const SurfacePatch> triangulate(const Block& block) const;
    void gather(const Block& block, Neighbours& out) const;
    static Voxel node(const Neighbours& around, int n, int i, int j, int k);
    int find(int x, int y, int z) const;
    int findOrCreate(int x, int y, int z);
    void growTable();
    void publisherLoop();

    WorkerPool pool_;
    std::vector<std::unique_ptr<Block>> blocks_;
    std::vector<int32_t> table_;
    std::vector<int> dirty_;
    size_t voxelCount_ = 0;
    int fineBlocks_ = 0;
    std::vector<Surfel> surfels_;
    std::vector<int16_t> planeOf_;
    std::vector<float> clear_;      // nearest depth around each pixel
    std::vector<float> tileFar_;
    std::vector<double> integral_;
    int gridW_ = 0, gridH_ = 0, tilesX_ = 0, tilesY_ = 0;
    std::vector<int> visible_;
    std::vector<uint8_t> changed_;
    PlaneMap planes_;
    float planarShare_ = 0.f;
    int finest_ = 16;               // limited by the camera motion
    int64_t lastTimestampNs_ = 0;
    float lastQ_[4] = {0.f, 0.f, 0.f, 1.f};
    Vec3 lastT_{0.f, 0.f, 0.f};

    MapCorrection correction_;      // written by the fusion thread under mutex_
    MapCorrection jumpCorrection_;
    Jump jump_ = Jump::None;
    bool jumpLarge_ = false;
    int jumpTries_ = 0;
    float alignBefore_ = 0.f, alignAfter_ = 0.f;

    // Patches by block index, handed to the publisher as shared immutable data.
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::vector<std::shared_ptr<const SurfacePatch>> patches_;
    std::vector<PlaneMap::Plane> publishPlanes_;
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
