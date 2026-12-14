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

#include "world.hpp"

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <vector>

namespace voxel {

// Which cast list a comparison issues. Standard mixes the three kinds at random
// sizes and tilts; CapsuleStress narrows to big, strongly tilted capsules and cycles
// the five boundary scenarios (tilted dive, grazing, cross-chunk, clear miss,
// initial overlap) so the fragile cases are always covered.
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
    double density{1};
    int invokers{}, shapesPerInvoker{}, frames{}, castsPerFrame{};
    int streamEvery{}, terrainUpdates{};
    int meshBuildPrepareCalls{}, otherBuildPrepareCalls{};
    double meshBuildPrepareMs{}, otherBuildPrepareMs{};  // accumulated streaming build and prepare time
    std::size_t meshLod0Built{}, otherLod0Built{};
    std::size_t meshVoxelStorageBytes{}, otherVoxelStorageBytes{};
    std::size_t meshTriangleBytes{}, otherTriangleBytes{};  // mesh backend only; field backends report 0
    double meshBuildMs{}, otherBuildMs{};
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
    double density{1};
    int invokers{}, shapesPerInvoker{}, frames{}, castsPerFrame{};
    int streamEvery{}, terrainUpdates{};
    int buildPrepareCalls{};
    double buildPrepareMs{};  // accumulated streaming build and prepare time
    std::size_t lod0Built{};  // accumulated newly built LOD0 chunks
    std::size_t voxelStorageBytes{};
    // Quant only: unique palette bricks vs. build-time references, and what the
    // same chunks would cost as plain int16 samples without band storage.
    std::size_t quantBricks{}, quantReferences{}, denseInt16Bytes{};
    std::size_t triangleBytes{};  // mesh backend: triangle soup + BVH; 0 for field backends
    // Terrain mesh the chunks generated for rendering, independent of backend:
    // the triangle soup (or vertices plus indices) is what a renderer would hold.
    std::size_t meshGeometryBytes{}, meshTriangles{};
    double buildMs{};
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

// Names of the capsule stress scenarios, in the order they are cycled.
extern const char* const sweepScenarioNames[3];

}  // namespace voxel
