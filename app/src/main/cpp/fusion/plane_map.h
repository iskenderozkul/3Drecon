#pragma once

#include <vector>

#include "math/math.h"

namespace recon {

// One measured surface element in map coordinates.
struct SurfaceSample {
    Vec3 position;
    Vec3 normal;      // unit, towards the camera
    float range;      // metres from the camera
    bool confident;
};

// Large level and upright planes of the scene: floor, ceiling, table tops,
// walls, doors. Phone depth is wrong in blotches many pixels wide, so averaging
// neighbours leaves a floor wavy; a plane estimated from thousands of samples
// over many frames does not. ARCore measures gravity, so a level plane has one
// unknown (height) and an upright one two (heading, offset).
class PlaneMap {
public:
    struct Plane {
        Vec3 normal;                // towards the side it was seen from
        float offset = 0.f;         // normal . p == offset on the plane
        bool level = false;
        int sightings = 0;
        int missed = 0;
        // Weighted sums of the samples in (x, z) or of the height; the weight is
        // capped, which makes this a Kalman filter with slow process noise.
        double w = 0, sx = 0, sz = 0, sxx = 0, sxz = 0, szz = 0, sy = 0;
        bool settled() const { return sightings >= 3; }
        float distance(const Vec3& p) const { return normal.dot(p) - offset; }
    };

    void clear() { planes_.clear(); }
    // Updates known planes with this frame's samples and looks for new ones.
    void observe(const std::vector<SurfaceSample>& samples);
    // Nearest settled plane that explains the sample, or -1.
    int match(const Vec3& position, const Vec3& normal, float range, bool confident) const;
    const std::vector<Plane>& planes() const { return planes_; }

    // Depth error a plane may absorb at this range.
    static float tolerance(float range, bool confident) {
        const float t = std::min(0.08f, 0.012f + 0.011f * range * range);
        return confident ? t : std::min(0.11f, t * 1.6f);
    }

private:
    int nearest(const Vec3& position, const Vec3& normal, float range, bool confident,
                bool settledOnly) const;
    void findLevel(const std::vector<SurfaceSample>& samples, const std::vector<int>& owner);
    void findUpright(const std::vector<SurfaceSample>& samples, const std::vector<int>& owner);
    static bool solve(Plane& plane);
    void merge();

    std::vector<Plane> planes_;
};

}  // namespace recon
