#pragma once

// Side-by-side ray comparison between the mesh backend and one field backend.
//
// The same ray list is issued on both worlds, so the speed ratio, the hit-state
// mismatches (contact / miss / unresolved) and the gap between the two reported
// hit points can be compared, exactly like sweep_test does for shape casts.
//
// Sampling follows the reference ray benchmark: each invoker stays at its frame-0
// position, the clipmap is built once and never rebuilt, and every "frame" is just
// another batch of random rays around the same anchors. One ray is an external
// query: a random surface target within `spread` metres of the anchor, crossed from
// `above` metres over the surface to `below` metres under it (default 30 / 5, all
// scaled by the voxel step).
//
// The reference used a 1100 m spread, which assumes a clipmap whose outer rings can
// still resolve the surface. Here the locally resolvable coverage is only about
// 100 m (beyond the first few rings the cells are too coarse to carry the surface,
// so a ray that far out reports a plain miss), hence the smaller default.

#include "world.hpp"

#include <cstdint>
#include <iosfwd>
#include <vector>

namespace voxel {

// Default query placement, shared by both entries and by the reports: the ray starts
// this many metres above the surface and ends this many below it. Both scale with
// the LOD0 spacing together with the spread, so the same list fits 1 m, 0.5 m and
// 0.125 m coverage. Callers pass their own values when a scenario needs a longer air
// leg or a deeper tail below the surface.
constexpr double rayAboveDefault = 30;
constexpr double rayBelowDefault = 5;

// One measured ray: identical endpoints were issued on both backends, so a caller
// can replay it or draw it without regenerating the list.
struct RaySample {
    int frame{};     // frame index the ray belongs to
    int index{};     // ray index inside that frame
    Vec from{}, to{};  // ray endpoints, in metres
    Hit mesh{};      // mesh backend answer
    Hit field{};     // field backend answer
};

struct RayComparison {
    Method other{Method::Grid};
    double density{1};
    double spread{100};  // lateral spread of the surface targets around an anchor, in metres
    double above{rayAboveDefault};  // metres the ray starts over the surface
    double below{rayBelowDefault};  // metres the ray ends under the surface
    int invokers{}, raysPerInvoker{}, frames{}, raysPerFrame{};
    double meshBuildMs{}, otherBuildMs{};
    double meshMicroseconds{}, otherMicroseconds{};
    int meshContact{}, meshMiss{}, meshUnresolved{};
    int otherContact{}, otherMiss{}, otherUnresolved{};
    int mismatch{}, paired{};
    std::vector<double> pointDistances;  // distance between the two hit points, paired rays only
    std::vector<double> pathDistances;   // difference between the two fractions along the ray
    std::vector<RaySample> rays;         // filled when keepRays is set
    double meanPointDistance{};
    double p95PointDistance{};
    double maxPointDistance{};
    double p95PathDistance{};
};

// Builds a mesh world and one field world over the same static anchors, issues the
// same ray list on both (one timed pass per backend plus an untimed validation
// pass) and returns the tally. density is the LOD0 spacing in metres and spread the
// lateral radius of the target disc; both scale together, so the targets stay inside
// the locally resolvable coverage at any LOD0 spacing.
RayComparison compareRayToMesh(const Planet& planet, Method other, double density = 1, int invokers = 2,
                               int raysPerInvoker = 20, int frames = 24, int warmup = 3, double spread = 100,
                               double above = rayAboveDefault, double below = rayBelowDefault, bool keepRays = false);

// Single-backend measurement: no mesh reference, no pairing, no comparison. Exactly
// one world is built for the requested backend and only its rays are timed and
// tallied, so a caller can profile one scheme in isolation.
struct RayProfile {
    Method backend{Method::Grid};
    double density{1};
    double spread{100};
    double above{rayAboveDefault};
    double below{rayBelowDefault};
    int invokers{}, raysPerInvoker{}, frames{}, raysPerFrame{};
    double buildMs{};
    double microseconds{};  // total time of the measured rays
    int contact{}, miss{}, unresolved{};
    int initial{};
    std::vector<RaySample> rays;  // filled when keepRays is set; only field is valid
};

RayProfile measureRay(const Planet& planet, Method backend, double density = 1, int invokers = 2,
                      int raysPerInvoker = 20, int frames = 24, int warmup = 3, double spread = 100,
                      double above = rayAboveDefault, double below = rayBelowDefault, bool keepRays = false);

// Text report for a single-backend measurement.
void printRayProfile(const RayProfile& profile, std::ostream& out);

// Text report in the same shape the sweep report uses.
void printRayComparison(const RayComparison& comparison, std::ostream& out);

}  // namespace voxel
