#pragma once

// Collision comparison between the mesh backend and one field backend, ported
// from the standalone codes/VoxelWorld harness into the editor build.
//
// Two scenarios:
//  * Drop: every static invoker gets shapesPerInvoker bodies dropped from
//    support + 40..65 m with an 18 m/s downward launch. After settle steps the
//    mesh world and the field world are stepped side by side, so terrain
//    manifolds, body drift and bodies below the analytic surface can be
//    compared on identical spawn data.
//  * Trajectory: the invokers travel (invokerPositions with the frame number),
//    the terrain is refreshed every streamEvery frames and a fresh batch of
//    bodies is spawned every spawnEvery frames, so the contact statistics cover
//    streaming terrain instead of a frozen field.
//
// dropParity() replays the viewer's Drop command (nine bodies on a golden-angle
// spiral around one invoker) on two backends and asserts they agree, which is
// what the self test uses to keep a new storage backend honest.

#include "world.hpp"

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <vector>

namespace voxel {

// Everything a collision run needs that already exists in Options. The module
// mirrors run(): same seed, terrain, voxel spacing, LOD0 range, Morton order,
// global clipmaps and invoker count.
struct CollisionRunSettings {
    std::uint64_t seed{42};
    TerrainPreset terrain{TerrainPreset::Classic};
    double density{1};
    std::uint32_t lod0Cells{defaultLod0Cells};
    bool morton{};
    bool global{};
    int invokers{6};
    int shapesPerInvoker{21};  // 3 columns x 7 rows around each invoker
    double spacing{0};         // 0 = fit the grid inside 80% of the loaded LOD0 half extent
    int frames{60};            // measured steps after settling
    int settle{180};           // free-fall steps before measurement (40 m at 18 m/s)
    int streamEvery{6};
    int spawnEvery{10};
    double metersPerFrame{0.2};  // trajectory: invoker orbit speed per frame
};

// One spawned body, kept only when a caller asks for per-body rows.
struct CollisionBodySample {
    ShapeKind kind{ShapeKind::Sphere};
    Vec size{}, spawn{}, position{}, velocity{};
    double speed{};
    double sdf{};  // signed distance at the final centre, from the analytic planet (not the backend)
};

struct CollisionComparison {
    CollisionRunSettings settings{};  // full run configuration, echoed into the CSV header
    Method other{Method::Grid};
    double density{1};
    int invokers{}, shapesPerInvoker{}, frames{}, settle{};
    int meshFirstContact{-1}, otherFirstContact{-1};
    double meshContactsPerStep{}, otherContactsPerStep{};
    int meshMaxContacts{}, otherMaxContacts{}, worstContactGap{};
    int bodyFrames{};  // frames in which at least one body-body AABB overlap existed
    int meshBelow{}, otherBelow{};
    double meshSdfMin{}, otherSdfMin{};  // most negative analytic distance at rest; < -1 means tunnelled
    double meanDrift{}, maxDrift{};
    double closestBodyGap{};
    double meshBuildMs{}, otherBuildMs{};
    double meshPhysicsMs{}, otherPhysicsMs{};
    std::vector<CollisionBodySample> meshBodies, otherBodies;  // filled when keepBodies is set
};

// Builds a mesh world and one field world with identical spawn data, settles
// both, then steps them side by side for settings.frames and reports the
// comparison. Contacts are counted per step through Physics::terrainContacts().
CollisionComparison compareCollisionToMesh(const CollisionRunSettings& settings, Method other,
                                           bool keepBodies = false);

// Replays the same drop against every requested field backend and returns one
// comparison per backend, in the order given. Each comparison carries its own
// mesh baseline, so the mesh world is rebuilt per backend in exchange for a
// single uniform code path; a multi-backend run therefore costs N * (mesh + 1).
std::vector<CollisionComparison> compareAllBackendsToMesh(const CollisionRunSettings& settings,
                                                           const std::vector<Method>& backends,
                                                           bool keepBodies = false);

// One row per backend: contacts per step, peak, bodies below the analytic
// surface, the most negative analytic distance, and the gap against mesh.
void printAlignmentTable(const std::vector<CollisionComparison>& rows, std::ostream& out);

void printCollisionComparison(const CollisionComparison& comparison, std::ostream& out);
void writeCollisionCsv(const CollisionComparison& comparison, std::ostream& out);

// Single-backend streaming run: no mesh reference, no pairing. Exactly one world
// is built and streamed for the requested backend, so a caller can profile one
// scheme in isolation. Bodies spawn 6..16 m above the surface instead of the
// drop scenario's 40..65 m, so they reach the ground inside the default 90
// frame window and the contact statistics are not empty.
struct TrajectoryProfile {
    CollisionRunSettings settings{};  // full run configuration, echoed into the CSV header
    Method backend{Method::Grid};
    double density{1};
    int invokers{}, shapesPerInvoker{}, frames{}, streamEvery{}, spawnEvery{};
    std::size_t bodies{};
    int terrainUpdates{}, chunksBuilt{};
    double buildMs{}, updateMs{}, physicsMs{};
    double contactsPerStep{};
    int maxContacts{};
    int resting{}, below{};
    int stranded{};  // bodies the moving coverage left behind; excluded from `below` and `resting`
    double meanSpeed{}, maxSpeed{};
    std::vector<CollisionBodySample> samples;  // filled when keepBodies is set
};

TrajectoryProfile measureTrajectory(const CollisionRunSettings& settings, Method backend, bool keepBodies = false);

void printTrajectoryProfile(const TrajectoryProfile& profile, std::ostream& out);
void writeTrajectoryCsv(const TrajectoryProfile& profile, std::ostream& out);

// Replays the viewer's Drop command (nine bodies, golden-angle spiral, 3 m
// spacing, up to 5.3 m above the surface) on both backends and asserts equal
// manifold counts, no tunnelling and identical resting positions. Throws
// std::runtime_error on a mismatch, so the self test reports it like any other
// failed check.
struct DropParity {
    Method reference{Method::Grid};
    Method other{Method::Brick};
    int referenceContacts{}, otherContacts{};
    int referenceBuried{}, otherBuried{};
    double worstDistance{};
};

DropParity dropParity(const CollisionRunSettings& settings, Method reference, Method other);
void printDropParity(const DropParity& parity, std::ostream& out);

}  // namespace voxel
