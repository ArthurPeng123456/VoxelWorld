#pragma once

// Side-by-side sweep comparison between the mesh backend and one field backend.
//
// The same cast list is issued on both worlds, so three things can be compared:
// the speed ratio, the hit-state mismatches (contact / miss / unresolved) and the
// distance between the two reported contact points. The editor and the command
// line both drive this module: main.cpp prints the report, viewer.cpp draws the
// start pose, the end pose and the two contact points of every cast.
//
// The run keeps the streaming benchmark's timing model but changes the path: each
// invoker glides along its own great circle at a constant 1.5 m per frame (like a
// body orbiting instead of swinging around a crater axis), the worlds are
// refreshed at those positions every streamEvery frames (default 6), and every
// frame issues a fresh cast list generated around the invokers of that frame.
// 1.5 m per frame means six frames move the invoker only 9 m, far below the LOD0
// window, so the refresh interval costs nothing in coverage while cutting the
// update work by that factor.
//
// Memory is reported with the same accounting as the memory benchmark
// (main.cpp measureMemory / memory-test.csv): unique chunk field payloads, the
// world-wide palette exactly once, and the HashDAG index for the adaptive
// backends. Row masks and Marching Cubes output are counted per chunk, exactly
// like the memory rows of this project.

#include "world.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <vector>

namespace voxel {

// Which cast list a comparison issues. Standard mixes the three kinds at random
// sizes and tilts; CapsuleStress narrows to big, strongly tilted capsules and cycles
// the three boundary scenarios (tilted dive, grazing, cross-chunk) so the fragile
// cases are always covered.
enum class SweepPlacement { Standard, CapsuleStress };

// Everything a sweep run needs that already exists in Options. The sweep test
// deliberately mirrors run(): same seed, terrain, voxel spacing, LOD0 range,
// Morton order, global clipmaps, invoker count, frame count and warmup frames.
struct SweepRunSettings {
    std::uint64_t seed{42};
    TerrainPreset terrain{TerrainPreset::Classic};
    double density{1};
    std::uint32_t lod0Cells{defaultLod0Cells};
    bool morton{};
    bool global{};
    int invokers{80};
    int shapesPerInvoker{13};
    int frames{1};
    int warmup{0};
    int streamEvery{6};
};

// What one world occupies, computed the way the memory benchmark does it:
//   voxelBytes  unique chunk field payloads + the world-wide TileQuant or
//               TileAdaptive palette (or the HashDAG payloads and index for the
//               adaptive backends, counted once instead of once per chunk).
//   rowBytes    the narrow-band row mask; resident per chunk, never shared.
//   meshBytes   the Marching Cubes output the renderer draws: indexed vertices,
//               indices and ray groups, i.e. the render triangles.
//   triangleBytes physics representation: triangle soup + BVH for the mesh
//               backend, the field's own collider bytes for the others.
struct SweepStorage {
    std::size_t chunks{}, lod0Chunks{};
    std::array<int, lodCount> lodChunks{};  // chunks per LOD level, from World::lodCounts
    std::size_t chunkFieldBytes{}, sharedFieldBytes{}, sharedFieldIndexBytes{}, dagIndexBytes{};
    std::size_t rowBytes{};
    std::size_t meshBytes{}, triangles{};
    std::size_t triangleBytes{};
    std::size_t payloads{}, references{};  // interned payloads vs. references asking for them
    std::size_t voxelBytes() const { return chunkFieldBytes + sharedFieldBytes + dagIndexBytes; }
    // Render triangles (Marching Cubes output) and collision triangles (physics
    // proxy: triangle soup + BVH, or the field's collider) are separate budgets, so
    // report them separately and summed.
    std::size_t renderTriangleBytes() const { return meshBytes; }
    std::size_t collisionTriangleBytes() const { return triangleBytes; }
    std::size_t geometryBytes() const { return meshBytes + triangleBytes; }
    // Everything one world keeps for its terrain: voxel payloads and palette, row
    // masks, render triangles and collision proxies. This is the number to compare
    // against a budget; geometryBytes() is only the render + collision part.
    std::size_t allBytes() const { return voxelBytes() + rowBytes + meshBytes + triangleBytes; }
    double payloadDedupPercent() const {
        return references ? 100.0 * (1.0 - double(payloads) / double(references)) : 0.0;
    }
};

// Streaming layout the run measured, printed with the flag spelled out so a log
// can be read without guessing: every report says global=1 or global=0.
inline const char* sweepLayoutName(bool global) {
    return global ? "global adaptive streaming (global=1)" : "3D clipmap (global=0)";
}

// Reads a finished world; no streaming, no rebuild.
SweepStorage measureSweepStorage(const World& world);

// One measured sweep: the identical shape and placement was issued on both
// backends, so a caller can replay it or draw it without regenerating the list.
struct SweepCastSample {
    int frame{};       // frame index the cast belongs to
    int index{};       // cast index inside that frame
    Shape shape{};     // shape at the start pose (axes and size of the cast)
    Vec from{}, to{};  // shape centres at the two ends of the path
    Hit mesh{};        // mesh backend answer
    Hit field{};       // field backend answer
    int scenario{-1};  // stress scenario index, -1 for the standard list
    std::size_t invoker{}; // owner invoker; casts are generated in invoker order
    bool meshInInvokerLod0{};
    bool fieldInInvokerLod0{};
};

struct SweepComparison {
    Method other{Method::Grid};
    SweepPlacement placement{SweepPlacement::Standard};
    TerrainPreset terrain{TerrainPreset::Classic};  // which planet the run built
    bool global{};  // true: global adaptive streaming, false: 3D clipmap
    double density{1};
    int invokers{}, shapesPerInvoker{}, frames{}, castsPerFrame{};
    int streamEvery{}, terrainUpdates{};
    int meshBuildPrepareCalls{}, otherBuildPrepareCalls{};
    double meshBuildPrepareMs{}, otherBuildPrepareMs{};  // accumulated streaming build and prepare time
    std::size_t meshBuiltChunks{}, otherBuiltChunks{};
    SweepStorage meshStorage, otherStorage;
    double meshBuildMs{}, otherBuildMs{};
    // Per-phase build budget of each world, straight from World::update: SDF
    // sampling, storage encoding, Marching Cubes, and the physics activation that
    // carries the collider build (BVH for mesh, a field shape for the others).
    WorldStats meshStats, otherStats;
    double meshMicroseconds{}, otherMicroseconds{};
    int meshContact{}, meshMiss{}, meshUnresolved{};
    int otherContact{}, otherMiss{}, otherUnresolved{};
    int mismatch{}, refusal{}, paired{};
    int mismatchByKind[3]{}, refusalByKind[3]{};
    std::vector<double> pointDistances;  // distance between the two contact points, paired casts only
    std::vector<double> pathDistances;   // difference between the two fractions along the path
    std::vector<SweepCastSample> casts;  // filled when keepCasts is set
    double meanPointDistance{};
    double p95PointDistance{};
    double maxPointDistance{};
    double p95PathDistance{};
    // Per stress scenario tallies (capsules only; empty for the standard list).
    int scenarioCasts[3]{}, scenarioMismatch[3]{}, scenarioMeshContact[3]{}, scenarioOtherContact[3]{};
};

// Builds a mesh world and one field world, streams both over the moving invokers
// exactly like run() does, issues the same cast list on both every frame (timed
// while recording the answers) and returns the tally. static_cast<Method> chooses
// the backend under test; density is the LOD0 spacing in metres and every
// placement margin scales with it, so the casts stay inside local coverage.
SweepComparison compareSweepToMesh(const SweepRunSettings& settings, Method other, bool keepCasts = false,
                                   SweepPlacement placement = SweepPlacement::Standard);

// Single-backend measurement: no mesh reference, no pairing, no comparison. Exactly
// one world is built and streamed for the requested backend; only its sweeps are
// timed and tallied, so a caller can profile one scheme in isolation.
struct SweepProfile {
    Method backend{Method::Grid};
    SweepPlacement placement{SweepPlacement::Standard};
    TerrainPreset terrain{TerrainPreset::Classic};
    bool global{};  // true: global adaptive streaming, false: 3D clipmap
    double density{1};
    int invokers{}, shapesPerInvoker{}, frames{}, castsPerFrame{};
    std::uint32_t lod0Cells{defaultLod0Cells};
    int streamEvery{}, terrainUpdates{};
    int buildPrepareCalls{};
    double buildPrepareMs{};  // accumulated streaming build and prepare time
    std::size_t builtChunks{};  // accumulated chunks the streaming updates built
    SweepStorage storage;
    std::size_t proxies{};  // physics terrain collider proxies (FieldShape / mesh chunk)

    // Refined streaming-update budget, accumulated over every scheduled update.
    // Shared baseline (window select/planning + SDF sampling) is listed separately
    // and is NOT part of the backend-specific total. The render-triangle Marching
    // Cubes segment is deliberately excluded from the total and not recorded here.
    int updUpdates{};
    double updSelectMs{}, updSampleMs{}, updStorageMs{}, updPhysicsMs{}, updWallMs{};
    std::size_t updBuilt{}, updRemoved{}, updAddedTris{}, updRemovedTris{};
    // Quant/TileQuant only: unique palette bricks vs. build-time references, and
    // what the same chunks would cost as plain int16 samples without band storage.
    std::size_t quantBricks{}, quantReferences{}, denseInt16Bytes{};
    double buildMs{};
    WorldStats stats;       // per-phase build budget of the single world
    double microseconds{};  // total time of the measured sweeps
    int contact{}, miss{}, unresolved{};
    int contactByKind[3]{}, missByKind[3]{}, unresolvedByKind[3]{};
    int scenarioCasts[3]{}, scenarioContact[3]{}, scenarioMiss[3]{}, scenarioUnresolved[3]{};
    std::vector<SweepCastSample> casts;  // filled when keepCasts is set; only field is valid
};

SweepProfile measureSweep(const SweepRunSettings& settings, Method backend, bool keepCasts = false,
                          SweepPlacement placement = SweepPlacement::Standard);

// Text report for a single-backend measurement.
void printSweepProfile(const SweepProfile& profile, std::ostream& out);

// Text report in the same shape the command line has always printed.
void printSweepComparison(const SweepComparison& comparison, std::ostream& out);

// Per-cast CSV exporters shared by the command line and viewer sweep tests.
void writeSweepCsv(const SweepComparison& comparison, std::ostream& out);
void writeSweepCsv(const SweepProfile& profile, std::ostream& out);
void writeSweepSummaryCsv(const SweepProfile& profile, std::ostream& out);

// Names of the capsule stress scenarios, in the order they are cycled.
extern const char* const sweepScenarioNames[3];

}  // namespace voxel
