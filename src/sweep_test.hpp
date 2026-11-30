#pragma once

// Side-by-side sweep comparison between the mesh backend and one field backend.
//
// The same cast list is issued on both worlds, so three things can be compared:
// the speed ratio, the hit-state mismatches (contact / miss / unresolved) and the
// distance between the two reported contact points. The editor and the command
// line both drive this module: main.cpp prints the report, viewer.cpp draws the
// start pose, the end pose and the two contact points of every cast.

#include "world.hpp"

#include <cstdint>
#include <iosfwd>
#include <vector>

namespace voxel {

// One measured sweep: the identical shape and placement was issued on both
// backends, so a caller can replay it or draw it without regenerating the list.
struct SweepCastSample {
    int frame{};       // frame index the cast belongs to
    int index{};       // cast index inside that frame
    Shape shape{};     // shape at the start pose (axes and size of the cast)
    Vec from{}, to{};  // shape centres at the two ends of the path
    Hit mesh{};        // mesh backend answer
    Hit field{};       // field backend answer
};

struct SweepComparison {
    Method other{Method::Grid};
    double density{1};
    int invokers{}, shapesPerInvoker{}, frames{};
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
};

// Builds a mesh world and one field world over the same invokers, issues the same
// cast list on both (timed pass + untimed validation pass) and returns the tally.
// density is the LOD0 spacing in metres; the placement margins scale with it, so
// the casts stay inside the local clipmap coverage.
SweepComparison compareSweepToMesh(const Planet& planet, Method other, double density = 1,
                                   int invokers = 2, int shapesPerInvoker = 21, int frames = 24,
                                   int warmup = 3, bool keepCasts = false);

// Text report in the same shape the command line has always printed.
void printSweepComparison(const SweepComparison& comparison, std::ostream& out);

}  // namespace voxel
