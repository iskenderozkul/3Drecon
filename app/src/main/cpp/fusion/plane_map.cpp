#include "fusion/plane_map.h"

#include <algorithm>
#include <cmath>

namespace recon {
namespace {

constexpr size_t kMaxPlanes = 48;
constexpr double kMaxWeight = 40.0;   // frames of memory
constexpr int kMinSupport = 110;      // samples a new plane needs in one frame

struct Sums {
    double w = 0, sx = 0, sz = 0, sxx = 0, sxz = 0, szz = 0, sy = 0, syy = 0;
    int count = 0;
    void add(const SurfaceSample& s) {
        // Error variance grows with the fourth power of the range.
        const double sigma = 0.008 + 0.010 * s.range * s.range;
        const double k = (s.confident ? 1.0 : 0.25) * 1e-4 / (sigma * sigma);
        const double x = s.position.x, z = s.position.z;
        w += k; sx += k * x; sz += k * z; sy += k * s.position.y;
        syy += k * s.position.y * s.position.y;
        sxx += k * x * x; sxz += k * x * z; szz += k * z * z;
        ++count;
    }
    // The near-flat cap of a ball or a chair back is only a hand wide; a floor, a
    // wall or a table top reaches further (deviation 0.12 m = 40 cm across).
    bool wide(bool level) const {
        const double mx = sx / w, mz = sz / w, my = sy / w;
        const double xx = sxx / w - mx * mx, xz = sxz / w - mx * mz, zz = szz / w - mz * mz;
        const double half = 0.5 * (xx + zz), root = std::sqrt(0.25 * (xx - zz) * (xx - zz) + xz * xz);
        const double a = half + root, b = level ? half - root : syy / w - my * my;
        return std::max(a, b) > 0.12 * 0.12 && std::min(a, b) > 0.05 * 0.05;
    }
    // The errors inside one frame are correlated: the frame counts as one
    // observation however many samples it brings.
    void addTo(PlaneMap::Plane& p) const {
        if (w <= 0) return;
        const double k = std::min(1.0, w / 60.0) / w;
        p.w += w * k; p.sx += sx * k; p.sz += sz * k; p.sy += sy * k;
        p.sxx += sxx * k; p.sxz += sxz * k; p.szz += szz * k;
        if (p.w > kMaxWeight) {
            const double f = kMaxWeight / p.w;
            p.w *= f; p.sx *= f; p.sz *= f; p.sy *= f; p.sxx *= f; p.sxz *= f; p.szz *= f;
        }
    }
};

}  // namespace

bool PlaneMap::solve(Plane& p) {
    if (p.w <= 0) return false;
    if (p.level) {
        p.offset = static_cast<float>(p.sy / p.w) * p.normal.y;
        return true;
    }
    const double mx = p.sx / p.w, mz = p.sz / p.w;
    const double xx = p.sxx / p.w - mx * mx, xz = p.sxz / p.w - mx * mz, zz = p.szz / p.w - mz * mz;
    const double half = 0.5 * (xx + zz), root = std::sqrt(0.25 * (xx - zz) * (xx - zz) + xz * xz);
    if (half + root < 0.01) {   // under ~10 cm of spread the heading means nothing
        p.offset = p.normal.dot(Vec3(static_cast<float>(mx), 0.f, static_cast<float>(mz)));
        return true;
    }
    // Direction of least spread.
    const double angle = 0.5 * std::atan2(2.0 * xz, xx - zz) + 1.5707963267948966;
    Vec3 n(static_cast<float>(std::cos(angle)), 0.f, static_cast<float>(std::sin(angle)));
    if (n.dot(p.normal) < 0.f) n = -n;
    if (n.dot(p.normal) < 0.9f) return false;
    p.normal = n;
    p.offset = n.dot(Vec3(static_cast<float>(mx), 0.f, static_cast<float>(mz)));
    return true;
}

int PlaneMap::nearest(const Vec3& position, const Vec3& normal, float range, bool confident,
                      bool settledOnly) const {
    int best = -1;
    float bestDistance = tolerance(range, confident);
    const float agree = confident ? 0.85f : 0.75f;
    for (size_t i = 0; i < planes_.size(); ++i) {
        const Plane& p = planes_[i];
        if (settledOnly && !p.settled()) continue;
        if (p.normal.dot(normal) < agree) continue;
        const float d = std::fabs(p.distance(position));
        if (d < bestDistance) {
            bestDistance = d;
            best = static_cast<int>(i);
        }
    }
    return best;
}

int PlaneMap::match(const Vec3& position, const Vec3& normal, float range, bool confident) const {
    return nearest(position, normal, range, confident, true);
}

void PlaneMap::findLevel(const std::vector<SurfaceSample>& samples, const std::vector<int>& owner) {
    constexpr int kBins = 256;            // 3 cm each, +-3.8 m around the camera
    constexpr float kBin = 0.03f;
    for (const float side : {1.f, -1.f}) {
        int bins[kBins] = {};
        for (size_t i = 0; i < samples.size(); ++i) {
            const SurfaceSample& s = samples[i];
            if (owner[i] >= 0 || s.normal.y * side < 0.9f) continue;
            const int b = static_cast<int>(s.position.y / kBin + kBins / 2);
            if (b >= 0 && b < kBins) ++bins[b];
        }
        int best = 0, at = -1;
        for (int b = 1; b + 1 < kBins; ++b) {
            const int n = bins[b - 1] + bins[b] + bins[b + 1];
            if (n > best) { best = n; at = b; }
        }
        if (best < kMinSupport) continue;
        const float centre = (static_cast<float>(at - kBins / 2) + 0.5f) * kBin;
        Sums sums;
        for (size_t i = 0; i < samples.size(); ++i) {
            const SurfaceSample& s = samples[i];
            if (owner[i] >= 0 || s.normal.y * side < 0.85f) continue;
            if (std::fabs(s.position.y - centre) < 2.f * kBin) sums.add(s);
        }
        if (!sums.wide(true)) continue;
        Plane p;
        p.level = true;
        p.normal = Vec3(0.f, side, 0.f);
        sums.addTo(p);
        p.sightings = 1;
        if (solve(p)) planes_.push_back(p);
    }
}

void PlaneMap::findUpright(const std::vector<SurfaceSample>& samples, const std::vector<int>& owner) {
    constexpr int kHeadings = 72;
    float heading[kHeadings] = {};
    auto upright = [&](size_t i) {
        return owner[i] < 0 && std::fabs(samples[i].normal.y) < 0.35f;
    };
    for (size_t i = 0; i < samples.size(); ++i) {
        if (!upright(i)) continue;
        const float a = std::atan2(samples[i].normal.z, samples[i].normal.x);
        const int b = static_cast<int>((a / (2.f * kPi) + 1.f) * kHeadings) % kHeadings;
        heading[b] += 1.f;
    }
    float best = 0.f;
    int at = -1;
    for (int b = 0; b < kHeadings; ++b) {
        float n = 0.f;
        for (int k = -2; k <= 2; ++k) n += heading[(b + k + kHeadings) % kHeadings];
        if (n > best) { best = n; at = b; }
    }
    if (best < kMinSupport) return;
    const float a = (static_cast<float>(at) + 0.5f) / kHeadings * 2.f * kPi;
    const Vec3 n(std::cos(a), 0.f, std::sin(a));
    constexpr int kBins = 256;
    constexpr float kBin = 0.04f;
    int bins[kBins] = {};
    float origin = 0.f;
    bool first = true;
    for (size_t i = 0; i < samples.size(); ++i) {
        if (!upright(i) || samples[i].normal.dot(n) < 0.94f) continue;
        const float d = n.dot(samples[i].position);
        if (first) { origin = d; first = false; }
        const int b = static_cast<int>((d - origin) / kBin + kBins / 2);
        if (b >= 0 && b < kBins) ++bins[b];
    }
    int count = 0;
    at = -1;
    for (int b = 1; b + 1 < kBins; ++b) {
        const int c = bins[b - 1] + bins[b] + bins[b + 1];
        if (c > count) { count = c; at = b; }
    }
    if (count < kMinSupport) return;
    Plane p;
    p.normal = n;
    p.offset = origin + (static_cast<float>(at - kBins / 2) + 0.5f) * kBin;
    // The heading bin is 5 degrees wide: refine with shrinking reach.
    for (const float reach : {0.14f, 0.08f}) {
        Sums sums;
        for (size_t i = 0; i < samples.size(); ++i) {
            if (!upright(i) || samples[i].normal.dot(p.normal) < 0.85f) continue;
            if (std::fabs(p.distance(samples[i].position)) < reach) sums.add(samples[i]);
        }
        if (sums.count < kMinSupport || !sums.wide(false)) return;
        p.w = p.sx = p.sz = p.sxx = p.sxz = p.szz = p.sy = 0;
        sums.addTo(p);
        if (!solve(p)) return;
    }
    p.sightings = 1;
    planes_.push_back(p);
}

// The same surface found twice (for example from two rooms' ends) must not pull
// samples to two different depths.
void PlaneMap::merge() {
    for (size_t i = 0; i < planes_.size(); ++i) {
        for (size_t j = i + 1; j < planes_.size();) {
            Plane &a = planes_[i], &b = planes_[j];
            bool same = a.level == b.level && a.normal.dot(b.normal) > 0.995f;
            if (same) {
                const Vec3 ca(static_cast<float>(a.sx / a.w), static_cast<float>(a.sy / a.w),
                              static_cast<float>(a.sz / a.w));
                const Vec3 cb(static_cast<float>(b.sx / b.w), static_cast<float>(b.sy / b.w),
                              static_cast<float>(b.sz / b.w));
                same = std::fabs(a.distance(cb)) < 0.03f && std::fabs(b.distance(ca)) < 0.03f;
            }
            if (!same) { ++j; continue; }
            a.w += b.w; a.sx += b.sx; a.sz += b.sz; a.sy += b.sy;
            a.sxx += b.sxx; a.sxz += b.sxz; a.szz += b.szz;
            a.sightings = std::max(a.sightings, b.sightings);
            solve(a);
            planes_.erase(planes_.begin() + static_cast<std::ptrdiff_t>(j));
        }
    }
}

void PlaneMap::observe(const std::vector<SurfaceSample>& samples) {
    std::vector<int> owner(samples.size(), -1);
    std::vector<Sums> sums(planes_.size());
    for (size_t i = 0; i < samples.size(); ++i) {
        const SurfaceSample& s = samples[i];
        owner[i] = nearest(s.position, s.normal, s.range, s.confident, false);
        if (owner[i] >= 0) sums[static_cast<size_t>(owner[i])].add(s);
    }
    for (size_t i = 0; i < sums.size(); ++i) {
        Plane& p = planes_[i];
        if (sums[i].count < 40) {
            ++p.missed;
            continue;
        }
        const Plane before = p;
        sums[i].addTo(p);
        if (!solve(p)) p = before;
        else ++p.sightings;
        p.missed = 0;
    }
    // A candidate that is not confirmed soon was a coincidence.
    planes_.erase(std::remove_if(planes_.begin(), planes_.end(),
                                 [](const Plane& p) { return !p.settled() && p.missed > 6; }),
                  planes_.end());
    if (planes_.size() < kMaxPlanes) {
        findLevel(samples, owner);
        findUpright(samples, owner);
    }
    merge();
}

}  // namespace recon
