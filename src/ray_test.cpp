#include "ray_test.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <ostream>
#include <random>

namespace voxel {
namespace {

double percentile(std::vector<double>& sorted, double percent) {
    if (sorted.empty()) return 0;
    return sorted[std::max<std::size_t>(1, std::size_t(std::ceil(sorted.size() * percent))) - 1];
}

struct Ray {
    Vec from, to;
};

// Rays are regenerated from a (frame, salt) seeded generator, so the timed pass,
// the validation pass and any replay all see exactly the same endpoints and order
// without keeping a copy of the whole run. The anchors stay at their frame-0
// positions: nothing is rebuilt, so every frame only adds more random rays.
//
// One ray is an external query: the surface target sits within `spread` metres of
// the anchor, and the ray crosses it from `above` metres over the surface to
// `below` metres under it. The spread and both heights scale with the voxel step,
// so the same list fits the locally resolvable coverage at 1 m, 0.5 m or 0.125 m
// spacing.
void fillFrame(const std::vector<Vec>& anchors, const Planet& planet, double scale, double spread, double above,
               double below, int raysPerInvoker, int frame, std::uint64_t salt, std::vector<Ray>& rays) {
    std::mt19937_64 rng(salt ^ (0x9e3779b97f4a7c15ULL * std::uint64_t(frame + 1)));
    auto random = [&] { return (rng() >> 11) * 0x1p-53; };
    rays.clear();
    rays.reserve(anchors.size() * std::size_t(raysPerInvoker));
    for (std::size_t i = 0; i < anchors.size(); ++i) {
        const Vec up = unit(anchors[i]);
        const auto axes = frameAt(up);
        for (int r = 0; r < raysPerInvoker; ++r) {
            const Vec dir = unit(up * planetRadius + axes[0] * (spread * scale * (random() - 0.5))
                                                  + axes[1] * (spread * scale * (random() - 0.5)));
            const Vec surface = planet.surface(dir);
            rays.push_back({surface + dir * (above * scale), surface - dir * (below * scale)});
        }
    }
}

}  // namespace

RayProfile measureRay(const Planet& planet, Method backend, double density, int invokers, int raysPerInvoker,
                      int frames, int warmup, double spread, double above, double below, bool keepRays) {
    constexpr std::uint64_t measuredSalt = 0x51ed270b1a6c3f27ULL;
    constexpr std::uint64_t warmupSalt = 0x2545f4914f6cdd1dULL;

    RayProfile profile;
    profile.backend = backend;
    profile.density = density;
    profile.invokers = invokers;
    profile.raysPerInvoker = raysPerInvoker;
    profile.frames = frames;
    profile.spread = spread;
    profile.above = above;
    profile.below = below;

    // Only this backend is built; no mesh world exists in this path at all.
    World world(planet, backend, false, density);
    const auto anchors = invokerPositions(planet, invokers, 0.0);
    profile.raysPerFrame = int(anchors.size()) * raysPerInvoker;
    profile.buildMs = world.update(anchors, false, std::nullopt).updateMs;

    const double scale = std::pow(2.0, double(voxelDensityShift(density)));
    const auto generate = [&](int frame, std::uint64_t salt, std::vector<Ray>& rays) {
        fillFrame(anchors, planet, scale, spread, above, below, raysPerInvoker, frame, salt, rays);
    };

    std::vector<Ray> rays;
    for (int frame = 0; frame < warmup; ++frame) {
        generate(frame, warmupSalt, rays);
        for (const Ray& ray : rays) world.physics.ray(ray.from, ray.to);
    }

    // Timed pass: the clock sits outside the ray loop, so only the ray calls are
    // measured and the per-ray figure is total / rays.
    std::vector<Ray> local;
    local.reserve(std::size_t(profile.raysPerFrame));
    double micro = 0.0;
    for (int frame = 0; frame < frames; ++frame) {
        generate(frame, measuredSalt, local);
        const auto start = Clock::now();
        for (const Ray& ray : local) world.physics.ray(ray.from, ray.to);
        micro += milliseconds(start) * 1000;
    }
    profile.microseconds = micro;

    // Separate untimed pass for the state tally, so counting never pollutes the timing.
    if (keepRays) profile.rays.reserve(std::size_t(frames) * local.capacity());
    int index = 0;
    for (int frame = 0; frame < frames; ++frame) {
        generate(frame, measuredSalt, local);
        index = 0;
        for (const Ray& ray : local) {
            const Hit hit = world.physics.ray(ray.from, ray.to);
            profile.contact += hit.state == Hit::State::Contact;
            profile.miss += hit.state == Hit::State::Miss;
            profile.unresolved += hit.state == Hit::State::Unresolved;
            profile.initial += hit.initial;
            if (keepRays) profile.rays.push_back({frame, index, ray.from, ray.to, Hit{}, hit});
            ++index;
        }
    }
    return profile;
}

void printRayProfile(const RayProfile& profile, std::ostream& out) {
    const double rays = double(profile.frames) * profile.raysPerFrame;
    out << std::fixed << std::setprecision(3) << "  ray " << name(profile.backend) << " only: " << profile.invokers
        << " static invokers x " << profile.raysPerInvoker << " rays x " << profile.frames << " frames = "
        << std::size_t(rays) << " rays (targets within " << profile.spread << " m, +" << profile.above << "/-"
        << profile.below << " m)\n"
        << "    build " << name(profile.backend) << ' ' << profile.buildMs << " ms\n"
        << "    total " << profile.microseconds / 1000 << " ms, mean "
        << (rays > 0 ? profile.microseconds / rays : 0.0) << " us, "
        << (profile.microseconds > 0 ? rays / (profile.microseconds / 1e6) : 0.0) << " rays/s\n"
        << "    states " << profile.contact << '/' << profile.miss << '/' << profile.unresolved
        << " (contact/miss/unresolved), initial " << profile.initial << '\n';
}

RayComparison compareRayToMesh(const Planet& planet, Method other, double density, int invokers, int raysPerInvoker,
                               int frames, int warmup, double spread, double above, double below, bool keepRays) {
    constexpr std::uint64_t measuredSalt = 0x51ed270b1a6c3f27ULL;
    constexpr std::uint64_t warmupSalt = 0x2545f4914f6cdd1dULL;

    RayComparison comparison;
    comparison.other = other;
    comparison.density = density;
    comparison.invokers = invokers;
    comparison.raysPerInvoker = raysPerInvoker;
    comparison.frames = frames;
    comparison.spread = spread;
    comparison.above = above;
    comparison.below = below;

    World meshWorld(planet, Method::Mesh, false, density);
    World otherWorld(planet, other, false, density);
    const auto anchors = invokerPositions(planet, invokers, 0.0);
    comparison.raysPerFrame = int(anchors.size()) * raysPerInvoker;
    comparison.meshBuildMs = meshWorld.update(anchors, false, std::nullopt).updateMs;
    comparison.otherBuildMs = otherWorld.update(anchors, false, std::nullopt).updateMs;

    const double scale = std::pow(2.0, double(voxelDensityShift(density)));
    const auto generate = [&](int frame, std::uint64_t salt, std::vector<Ray>& rays) {
        fillFrame(anchors, planet, scale, spread, above, below, raysPerInvoker, frame, salt, rays);
    };

    // Warmup only primes both caches; nothing here is measured.
    std::vector<Ray> rays;
    for (int frame = 0; frame < warmup; ++frame) {
        generate(frame, warmupSalt, rays);
        for (const Ray& ray : rays) meshWorld.physics.ray(ray.from, ray.to);
        for (const Ray& ray : rays) otherWorld.physics.ray(ray.from, ray.to);
    }

    // A single ray is only a microsecond or so, so the clock read around one call
    // would eat a large part of it; the stamp sits outside the ray loop and only
    // the ray calls are inside, and the per-ray figure is total / rays.
    auto timePass = [&](World& world) {
        std::vector<Ray> local;
        local.reserve(std::size_t(comparison.raysPerFrame));
        double micro = 0.0;
        for (int frame = 0; frame < frames; ++frame) {
            generate(frame, measuredSalt, local);
            const auto start = Clock::now();
            for (const Ray& ray : local) world.physics.ray(ray.from, ray.to);
            micro += milliseconds(start) * 1000;
        }
        return micro;  // microseconds
    };

    comparison.meshMicroseconds = timePass(meshWorld);
    comparison.otherMicroseconds = timePass(otherWorld);

    // Correctness lives in a separate untimed pass: both backends answer the same
    // ray, so their states, hit distances and hit points can be paired up.
    std::vector<Ray> local;
    local.reserve(std::size_t(comparison.raysPerFrame));
    if (keepRays) comparison.rays.reserve(std::size_t(frames) * local.capacity());
    int index = 0;
    for (int frame = 0; frame < frames; ++frame) {
        generate(frame, measuredSalt, local);
        index = 0;
        for (const Ray& ray : local) {
            const Hit mesh = meshWorld.physics.ray(ray.from, ray.to);
            const Hit field = otherWorld.physics.ray(ray.from, ray.to);
            comparison.meshContact += mesh.state == Hit::State::Contact;
            comparison.meshMiss += mesh.state == Hit::State::Miss;
            comparison.meshUnresolved += mesh.state == Hit::State::Unresolved;
            comparison.otherContact += field.state == Hit::State::Contact;
            comparison.otherMiss += field.state == Hit::State::Miss;
            comparison.otherUnresolved += field.state == Hit::State::Unresolved;
            comparison.mismatch += mesh.state != field.state;
            const double span = length(ray.to - ray.from);
            if (mesh.state == Hit::State::Contact && field.state == Hit::State::Contact) {
                ++comparison.paired;
                comparison.pointDistances.push_back(length(field.position - mesh.position));
                comparison.pathDistances.push_back(std::abs(mesh.fraction - field.fraction) * span);
            }
            if (keepRays) comparison.rays.push_back({frame, index, ray.from, ray.to, mesh, field});
            ++index;
        }
    }

    std::sort(comparison.pointDistances.begin(), comparison.pointDistances.end());
    std::sort(comparison.pathDistances.begin(), comparison.pathDistances.end());
    comparison.p95PathDistance = percentile(comparison.pathDistances, 0.95);
    if (!comparison.pointDistances.empty()) {
        comparison.meanPointDistance = std::accumulate(comparison.pointDistances.begin(),
                                                       comparison.pointDistances.end(), 0.0) /
                                       double(comparison.pointDistances.size());
        comparison.p95PointDistance = percentile(comparison.pointDistances, 0.95);
        comparison.maxPointDistance = comparison.pointDistances.back();
    }
    return comparison;
}

void printRayComparison(const RayComparison& comparison, std::ostream& out) {
    const double rays = double(comparison.frames) * comparison.raysPerFrame;
    out << std::fixed << std::setprecision(3) << "  ray " << name(comparison.other) << " vs mesh: "
        << comparison.invokers << " static invokers x " << comparison.raysPerInvoker << " rays x " << comparison.frames
        << " frames = " << std::size_t(rays) << " rays per backend (identical list, targets within "
        << comparison.spread << " m, +" << comparison.above << "/-" << comparison.below << " m)\n"
        << "    build mesh " << comparison.meshBuildMs << " ms, " << name(comparison.other) << ' '
        << comparison.otherBuildMs << " ms\n"
        << "    mesh " << comparison.meshMicroseconds / 1000 << " ms, " << name(comparison.other) << ' '
        << comparison.otherMicroseconds / 1000 << " ms, mean " << comparison.meshMicroseconds / rays << " / "
        << comparison.otherMicroseconds / rays << " us, ratio "
        << (comparison.meshMicroseconds > 0 ? comparison.otherMicroseconds / comparison.meshMicroseconds : 0.0)
        << "x\n"
        << "    states mesh " << comparison.meshContact << '/' << comparison.meshMiss << '/'
        << comparison.meshUnresolved << ", " << name(comparison.other) << ' ' << comparison.otherContact << '/'
        << comparison.otherMiss << '/' << comparison.otherUnresolved << " (contact/miss/unresolved)\n"
        << "    mismatches " << comparison.mismatch << '\n';
    if (comparison.paired > 0)
        out << "    paired hits " << comparison.paired << ", hit point gap mean " << comparison.meanPointDistance
            << " m, p95 " << comparison.p95PointDistance << " m, max " << comparison.maxPointDistance
            << " m, hit distance p95 difference " << comparison.p95PathDistance << " m\n";
}

}  // namespace voxel
