#include "sweep_test.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <ostream>
#include <random>
#include <iostream>

namespace voxel {
namespace {

double percentile(std::vector<double>& sorted, double percent) {
    if (sorted.empty()) return 0;
    return sorted[std::max<std::size_t>(1, std::size_t(std::ceil(sorted.size() * percent))) - 1];
}

bool pointInInvokerLod0(const World& world, std::size_t invoker, Vec point) {
    const auto& windows = world.clipmapWindows();
    return std::any_of(windows.begin(), windows.end(), [&](const ClipmapWindow& window) {
        return window.enabled && window.invoker == invoker && window.lod == 0 && window.box.contains(point);
    });
}

std::size_t castInvoker(std::size_t castIndex, std::size_t castCount, std::size_t invokerCount) {
    if (invokerCount == 0 || castCount == 0) return 0;
    const std::size_t castsPerInvoker = castCount / invokerCount;
    return std::min(invokerCount - 1, castsPerInvoker == 0 ? 0 : castIndex / castsPerInvoker);
}

const char* csvKindName(ShapeKind kind) {
    return kind == ShapeKind::Sphere ? "sphere" : kind == ShapeKind::Capsule ? "capsule" : "box";
}

const char* csvStateName(Hit::State state) {
    return state == Hit::State::Contact ? "contact" : state == Hit::State::Miss ? "miss" : "unresolved";
}

constexpr const char* kindNames[] = {"sphere", "capsule", "box"};

// How far each invoker glides along its great circle per frame. Matches the
// viewer's default cruise speed over one frame at 60 Hz being far slower, so the
// sweep uses a speed that still visits new terrain within a run while staying a
// small fraction of a base chunk: the motion reads as a continuous orbit, and the
// per-frame clipmap update only touches the slabs entering and leaving the window.
constexpr double invokerMetersPerFrame = 1.5;

struct Cast {
    Shape shape;
    Vec from, to;
    int scenario{-1};
};

// Same replay camera run() uses, so the streamed clipmaps are centred the way the
// streaming benchmark centres them.
Vec replayCamera(Vec target, int frame) {
    const Vec up = unit(target);
    return target + up * 1450 + frameAt(up)[0] * (1100 + 850 * std::sin(0.06 * frame));
}

// Casts are regenerated from a (frame, salt) seeded generator around the invokers
// of that frame, so every frame sweeps a fresh patch of terrain near where the
// invokers currently are.
void fillFrame(const std::vector<Vec>& anchors, const Planet& planet, double scale, int shapesPerInvoker,
               int frame, std::uint64_t salt, SweepPlacement placement, std::vector<Cast>& casts) {
    std::mt19937_64 rng(salt ^ (0x9e3779b97f4a7c15ULL * std::uint64_t(frame + 1)));
    auto random = [&] { return (rng() >> 11) * 0x1p-53; };
    casts.clear();
    if (placement == SweepPlacement::CapsuleStress) {
        // Three boundary scenarios per invoker, every frame. The capsule is the shape
        // that stresses support mapping, shallow contacts and multi-chunk traversal at
        // the same time, so it is isolated here at deliberately awkward sizes. All
        // distances are expressed in voxel steps (scale) so the same list still fits
        // the local clipmap at 1 m, 0.5 m or 0.125 m spacing.
        for (std::size_t i = 0; i < anchors.size(); ++i) {
            const Vec up = unit(anchors[i]);
            const auto axes = frameAt(up);
            for (int scenario = 0; scenario < 3; ++scenario) {
                const double azimuth = 6.283185307179586 * random();
                const Vec side = axes[0] * std::cos(azimuth) + axes[1] * std::sin(azimuth);
                const Vec dir = unit(up * planetRadius + side * (55.0 * scale * (random() - 0.5)));
                const Vec surface = planet.surface(dir);
                const auto basis = frameAt(dir);
                const Vec along = unit(basis[0] * std::cos(azimuth) + basis[1] * std::sin(azimuth));
                const double tilt = (0.14 + 1.40 * random()) * ((i + std::size_t(scenario)) % 2 == 0 ? 1 : -1);
                const Vec axis = unit(dir * std::cos(tilt) + along * std::sin(tilt));
                Shape shape{ShapeKind::Capsule, {0, 0, 0}, frameAt(axis)};
                shape.size = Vec{1.5 + 3.5 * random(), 0, 2.0 + 8.0 * random()} * scale;
                const double height = shape.size.x + std::abs(dot(axis, dir)) * shape.size.z;
                const Vec tangent = along * (45.0 * scale * random());
                Vec from, to;
                switch (scenario) {
                    case 0:  // tilted dive: enters from above and ends well underground
                        from = surface + dir * (height + 55.0 * scale) - tangent;
                        to = surface - dir * (height * 0.35 + 40.0 * scale) + tangent;
                        break;
                    case 1:  // grazing: rides the surface, second endpoint a step under
                        from = surface + dir * (height + 5.0 * scale) - along * (45.0 * scale);
                        to = surface + dir * (height - 1.0 * scale) + along * (46.0 * scale);
                        break;
                    case 2:  // cross-chunk: the path is longer than a base chunk diagonal
                        from = surface + dir * (height + 75.0 * scale) - along * (55.0 * scale);
                        to = surface - dir * (height + 25.0 * scale) + along * (55.0 * scale);
                        break;
                }
                casts.push_back({shape, from, to, scenario});
            }
        }
        return;
    }
    for (std::size_t i = 0; i < anchors.size(); ++i) {
        const Vec up = unit(anchors[i]);
        const auto axes = frameAt(up);
        // "Forward" is the direction this invoker is walking: one metre further along
        // its own great circle, flattened into the local tangent plane.
        const Vec ahead = planet.surface(
            planet.invokerOrbitDirection(int(i), frame + 1.0 / invokerMetersPerFrame, invokerMetersPerFrame));
        const Vec travel = ahead - anchors[i];
        const Vec tangent = travel - up * dot(travel, up);
        const Vec forward = length(tangent) > 1e-6 ? unit(tangent) : axes[0];
        const Vec ground = planet.surface(up);
        for (int k = 0; k < shapesPerInvoker; ++k) {
            // Two sweep directions alternate: even k casts ahead along the path, odd k
            // casts straight down towards the planet centre, so with the default two
            // shapes every invoker issues exactly one of each.
            const bool towardsCenter = (k % 2) != 0;
            const Vec dir = towardsCenter ? up * -1 : forward;
            // Capsule stays the shape that stresses support mapping; its axis follows
            // the cast, tilted by up to ~0.2 rad in a random azimuth, and the size is
            // scaled 0.7x..1.5x.
            const double azimuth = 6.283185307179586 * random();
            const double tilt = 0.45 * (random() - 0.5);
            const auto basis = frameAt(dir);
            const Vec axis = unit(dir + (basis[0] * std::cos(azimuth) + basis[1] * std::sin(azimuth)) * tilt);
            Shape shape = sampleShape(2, axis);  // 1 sphere, 2 capsule, 3 box
            shape.size = shape.size * (0.7 + 0.8 * random());
            // Support along the cast's own direction; every margin scales with the voxel
            // step, so the same list still fits the local clipmap at 1 m, 0.5 m or
            // 0.125 m spacing.
            const double support = dot(abs(axis), shape.extents());
            if (towardsCenter) {
                // Starts well above the surface and ends buried, crossing the whole
                // local terrain slab on the way in.
                casts.push_back({shape, ground + up * (support + 60.0 * scale),
                                        ground - up * (support + 45.0 * scale)});
            } else {
                // Rides one step above the ground under the invoker and reaches ~100 m
                // out in front, so the sweep meets the terrain ahead of the invoker and
                // does not start already embedded in it.
                const Vec from = ground + up * (support + 1.0 * scale);
                casts.push_back({shape, from, from + forward * (80.0 * scale)});
            }
        }
    }
}

// Walks the invokers along their great circles and refreshes the clipmaps every
// streamEvery frames, the same cadence run() uses. At 1.5 m/frame six frames move
// the invoker only 9 m, far below the LOD0 window, so the terrain under the casts
// is still at the invoker's position for all practical purposes. Both worlds are
// stepped together so they always see the same terrain for the same cast. Frame 0
// is left to the caller, which has already performed the initial build with those
// invokers.
struct FrameStepper {
    const Planet& planet;
    const SweepRunSettings& settings;
    std::vector<World*> worlds;
    std::vector<Vec> anchors;
    Vec camera{};
    int updates{};
    std::vector<int> buildPrepareCalls;
    std::vector<double> buildPrepareMs;
    std::vector<std::size_t> builtChunks;

    // Refined per-update accumulator per world: shared baseline segments
    // (select/planning + SDF sample), backend-specific segments (storage encoding,
    // physics collider registration), the wall clock, and build counters. The
    // render-triangle Marching Cubes segment is intentionally not accumulated.
    struct UpdateAccum {
        double selectMs{}, sampleMs{}, storageMs{}, physicsMs{}, wallMs{};
        std::size_t built{}, removed{}, addedTris{}, removedTris{};
    };
    std::vector<UpdateAccum> accum;

    void step(int frame) {
        anchors = invokerOrbitPositions(planet, settings.invokers, double(frame), invokerMetersPerFrame);
        camera = replayCamera(anchors.front(), frame);
        const bool scheduled = frame > 0 && settings.streamEvery > 0 && frame % settings.streamEvery == 0;
        if (!scheduled) return;
        if (buildPrepareCalls.size() != worlds.size()) {
            buildPrepareCalls.resize(worlds.size());
            buildPrepareMs.resize(worlds.size());
            builtChunks.resize(worlds.size());
            accum.resize(worlds.size());
        }
        for (std::size_t i = 0; i < worlds.size(); ++i) {
            const auto stats = worlds[i]->update(anchors, settings.global, camera);
            buildPrepareMs[i] += stats.buildMs + stats.prepareMs;
            builtChunks[i] += std::size_t(stats.build.built);
            UpdateAccum& a = accum[i];
            a.selectMs += stats.selectMs;
            a.sampleMs += stats.build.sampleMs;
            a.storageMs += stats.build.storageMs;
            a.physicsMs += stats.physicsLoadMs;
            a.wallMs += stats.updateMs;
            a.built += std::size_t(stats.build.built);
            a.removed += std::size_t(stats.build.removed);
            a.addedTris += stats.build.addedTriangles;
            a.removedTris += stats.build.removedTriangles;
            ++buildPrepareCalls[i];
        }
        ++updates;
    }
};

int perFrameCasts(const SweepRunSettings& settings, std::size_t anchors, SweepPlacement placement) {
    return int(anchors) * (placement == SweepPlacement::CapsuleStress ? 3 : settings.shapesPerInvoker);
}

// Per-cast metadata kept when the caller does not want the full samples: only the
// kind and the stress scenario are needed for the tallies.
struct CastTag {
    std::uint8_t kind;
    std::int8_t scenario;
};

}  // namespace

const char* const sweepScenarioNames[3] = {"tilted", "grazing", "cross_chunk"};

SweepStorage measureSweepStorage(const World& world) {
    SweepStorage storage;
    storage.chunks = world.chunks.size();
    if (const TerrainDag* dag = world.terrainDag()) {
        // DAG payloads and branches are content shared: count them once, not once
        // per chunk that aliases them. This is the memory benchmark's rule.
        storage.chunkFieldBytes = dag->fieldBytes();
        storage.dagIndexBytes = dag->indexBytes();
        storage.payloads = dag->fieldCount();
        storage.references = dag->fieldReferences();
        for (const auto& entry : world.chunks)
            if (entry.second->lod == 0) ++storage.lod0Chunks;
    } else {
        for (const auto& entry : world.chunks) {
            const Chunk& chunk = *entry.second;
            if (chunk.field) storage.chunkFieldBytes += chunk.field->bytes();
            if (chunk.lod == 0) ++storage.lod0Chunks;
        }
        storage.payloads = world.sharedFieldBricks();
        storage.references = world.sharedFieldReferences();
    }
    for (const auto& entry : world.chunks) {
        const Chunk& chunk = *entry.second;
        // Narrow-band row mask: counted per chunk, never shared, so it lands in
        // neither the field bytes nor the palette.
        storage.rowBytes += chunk.rows.capacity() * sizeof(CellRow);
        storage.meshBytes += chunk.meshMemoryBytes();
        storage.triangles += chunk.triangleCount();
    }
    storage.sharedFieldBytes = world.sharedFieldBytes();
    storage.sharedFieldIndexBytes = world.sharedFieldIndexBytes();
    storage.triangleBytes = world.physics.terrainBytes();
    storage.lodChunks = world.lodCounts();
    return storage;
}

SweepProfile measureSweep(const SweepRunSettings& settings, Method backend, bool keepCasts, SweepPlacement placement) {
    constexpr std::uint64_t measuredSalt = 0x51ed270b1a6c3f27ULL;
    constexpr std::uint64_t warmupSalt = 0x2545f4914f6cdd1dULL;

    SweepProfile profile;
    profile.backend = backend;
    profile.placement = placement;
    profile.terrain = settings.terrain;
    profile.global = settings.global;
    profile.density = settings.density;
    profile.lod0Cells = settings.lod0Cells;
    profile.invokers = settings.invokers;
    profile.shapesPerInvoker = settings.shapesPerInvoker;
    profile.frames = settings.frames;
    profile.streamEvery = settings.streamEvery;

    Planet planet(settings.seed, settings.terrain);
    // Only this backend is built; no mesh world exists in this path at all.
    World world(planet, backend, settings.morton, settings.density);
    world.setLod0Cells(settings.lod0Cells);
    const auto anchors = invokerOrbitPositions(planet, settings.invokers, 0.0, invokerMetersPerFrame);
    const Vec camera = replayCamera(anchors.front(), 0);
    profile.castsPerFrame = perFrameCasts(settings, anchors.size(), placement);
    profile.invokers = int(anchors.size());
    profile.stats = world.update(anchors, settings.global, camera);
    profile.buildMs = profile.stats.updateMs;
    // A base chunk is always chunkSize cells wide, so 2^shift metres in world units;
    // the local clipmap coverage and every placement margin scale with it.
    const double scale = std::pow(2.0, double(voxelDensityShift(settings.density)));
    const auto generate = [&](const std::vector<Vec>& moving, int frame, std::uint64_t salt, std::vector<Cast>& casts) {
        fillFrame(moving, planet, scale, settings.shapesPerInvoker, frame, salt, placement, casts);
    };

    FrameStepper stepper{planet, settings, {&world}};
    std::vector<Cast> casts;
    for (int i = 0; i < settings.warmup; ++i) {
        stepper.step(i);
        generate(stepper.anchors, i, warmupSalt, casts);
        for (const Cast& cast : casts) world.physics.sweep(cast.shape, cast.from, cast.to);
    }

    // Timed pass: the clock sits outside the frame's cast loop, so only the sweeps
    // are counted; the answers are written into preallocated storage so the tally
    // does not need to stream the world a second time.
    const std::size_t total = std::size_t(settings.frames) * std::size_t(profile.castsPerFrame);
    std::vector<Hit> hits(total);
    std::vector<CastTag> tags(total);
    std::vector<Cast> frameCasts;
    frameCasts.reserve(std::size_t(profile.castsPerFrame));
    if (keepCasts) profile.casts.reserve(total);
    double micro = 0.0;
    for (int i = 0; i < settings.frames; ++i) {
        const int frame = settings.warmup + i;
        stepper.step(frame);
        generate(stepper.anchors, frame, measuredSalt, frameCasts);
        const std::size_t base = std::size_t(i) * std::size_t(profile.castsPerFrame);
        const auto start = Clock::now();
        for (std::size_t j = 0; j < frameCasts.size(); ++j)
            hits[base + j] = world.physics.sweep(frameCasts[j].shape, frameCasts[j].from, frameCasts[j].to);
        micro += milliseconds(start) * 1000;
        for (std::size_t j = 0; j < frameCasts.size(); ++j) {
            tags[base + j] = {std::uint8_t(frameCasts[j].shape.kind), std::int8_t(frameCasts[j].scenario)};
            if (keepCasts) {
                const std::size_t invoker = castInvoker(j, frameCasts.size(), stepper.anchors.size());
                const Hit& hit = hits[base + j];
                profile.casts.push_back({frame, int(j), frameCasts[j].shape, frameCasts[j].from, frameCasts[j].to, Hit{},
                                         hit, frameCasts[j].scenario, invoker, false,
                                         hit.state == Hit::State::Contact && pointInInvokerLod0(world, invoker, hit.position)});
            }
        }
    }
    profile.microseconds = micro;
    profile.terrainUpdates = stepper.updates;
    profile.buildPrepareCalls = stepper.buildPrepareCalls.empty() ? 0 : stepper.buildPrepareCalls[0];
    profile.buildPrepareMs = stepper.buildPrepareMs.empty() ? 0.0 : stepper.buildPrepareMs[0];
    profile.builtChunks = stepper.builtChunks.empty() ? 0 : stepper.builtChunks[0];
    if (!stepper.accum.empty()) {
        const auto& a = stepper.accum[0];
        profile.updUpdates = stepper.updates;
        profile.updSelectMs = a.selectMs;
        profile.updSampleMs = a.sampleMs;
        profile.updStorageMs = a.storageMs;
        profile.updPhysicsMs = a.physicsMs;
        profile.updWallMs = a.wallMs;
        profile.updBuilt = a.built;
        profile.updRemoved = a.removed;
        profile.updAddedTris = a.addedTris;
        profile.updRemovedTris = a.removedTris;
    }

    for (std::size_t i = 0; i < total; ++i) {
        const int kind = tags[i].kind;
        const int scenario = tags[i].scenario;
        const Hit& hit = hits[i];
        const bool contact = hit.state == Hit::State::Contact;
        const bool miss = hit.state == Hit::State::Miss;
        const bool unresolved = hit.state == Hit::State::Unresolved;
        profile.contact += contact;
        profile.miss += miss;
        profile.unresolved += unresolved;
        profile.contactByKind[kind] += contact;
        profile.missByKind[kind] += miss;
        profile.unresolvedByKind[kind] += unresolved;
        if (scenario >= 0) {
            ++profile.scenarioCasts[scenario];
            profile.scenarioContact[scenario] += contact;
            profile.scenarioMiss[scenario] += miss;
            profile.scenarioUnresolved[scenario] += unresolved;
        }
    }
    profile.storage = measureSweepStorage(world);
    profile.proxies = world.physics.terrainChunkCount();
    if (backend == Method::Quant || backend == Method::TileQuant) {
        profile.quantBricks = world.sharedFieldBricks();
        profile.quantReferences = world.sharedFieldReferences();
        // Baseline for "just store int16": every sample of every chunk, no band
        // compression and no sharing. Constant chunks are included, because a
        // dense int16 backend would have to store them in full too.
        for (const auto& entry : world.chunks) {
            if (!entry.second->field) continue;
            const std::size_t edge = std::size_t(entry.second->cells) + 1;
            profile.denseInt16Bytes += edge * edge * edge * sizeof(std::int16_t);
        }
    }
    return profile;
}

SweepComparison compareSweepToMesh(const SweepRunSettings& settings, Method other, bool keepCasts,
                                   SweepPlacement placement) {
    constexpr std::uint64_t measuredSalt = 0x51ed270b1a6c3f27ULL;
    constexpr std::uint64_t warmupSalt = 0x2545f4914f6cdd1dULL;

    SweepComparison comparison;
    comparison.other = other;
    comparison.placement = placement;
    comparison.terrain = settings.terrain;
    comparison.global = settings.global;
    comparison.density = settings.density;
    comparison.invokers = settings.invokers;
    comparison.shapesPerInvoker = settings.shapesPerInvoker;
    comparison.frames = settings.frames;
    comparison.streamEvery = settings.streamEvery;

    Planet planet(settings.seed, settings.terrain);
    World meshWorld(planet, Method::Mesh, settings.morton, settings.density);
    World otherWorld(planet, other, settings.morton, settings.density);
    meshWorld.setLod0Cells(settings.lod0Cells);
    otherWorld.setLod0Cells(settings.lod0Cells);
    const auto anchors = invokerOrbitPositions(planet, settings.invokers, 0.0, invokerMetersPerFrame);
    const Vec camera = replayCamera(anchors.front(), 0);
    comparison.castsPerFrame = perFrameCasts(settings, anchors.size(), placement);
    comparison.invokers = int(anchors.size());
    comparison.meshStats = meshWorld.update(anchors, settings.global, camera);
    comparison.otherStats = otherWorld.update(anchors, settings.global, camera);
    comparison.meshBuildMs = comparison.meshStats.updateMs;
    comparison.otherBuildMs = comparison.otherStats.updateMs;

    // A base chunk is always chunkSize cells wide, so 2^shift metres in world units;
    // the local clipmap coverage and every placement margin scale with it.
    const double scale = std::pow(2.0, double(voxelDensityShift(settings.density)));
    const auto generate = [&](const std::vector<Vec>& moving, int frame, std::uint64_t salt, std::vector<Cast>& casts) {
        fillFrame(moving, planet, scale, settings.shapesPerInvoker, frame, salt, placement, casts);
    };

    // Both worlds are streamed together, so they always agree on what terrain is
    // loaded when a cast is issued.
    FrameStepper stepper{planet, settings, {&meshWorld, &otherWorld}};
    std::vector<Cast> casts;
    for (int i = 0; i < settings.warmup; ++i) {
        stepper.step(i);
        generate(stepper.anchors, i, warmupSalt, casts);
        for (const Cast& cast : casts) meshWorld.physics.sweep(cast.shape, cast.from, cast.to);
        for (const Cast& cast : casts) otherWorld.physics.sweep(cast.shape, cast.from, cast.to);
    }

    // One timed pass per frame: both backends answer the same casts on the same
    // terrain, the answers are recorded into preallocated storage and the two
    // backends swap timing order every frame so neither side always runs first.
    const std::size_t total = std::size_t(settings.frames) * std::size_t(comparison.castsPerFrame);
    std::vector<Hit> meshHits(total), fieldHits(total);
    std::vector<CastTag> tags(total);
    std::vector<double> spans(total, 0.0);
    std::vector<Cast> frameCasts;
    frameCasts.reserve(std::size_t(comparison.castsPerFrame));
    if (keepCasts) comparison.casts.reserve(total);
    double meshMicro = 0.0, otherMicro = 0.0;
    for (int i = 0; i < settings.frames; ++i) {
        const int frame = settings.warmup + i;
        stepper.step(frame);
        generate(stepper.anchors, frame, measuredSalt, frameCasts);
        const std::size_t base = std::size_t(i) * std::size_t(comparison.castsPerFrame);
        const auto timeWorld = [&](World& world, std::vector<Hit>& hits) {
            const auto start = Clock::now();
            for (std::size_t j = 0; j < frameCasts.size(); ++j)
                hits[base + j] = world.physics.sweep(frameCasts[j].shape, frameCasts[j].from, frameCasts[j].to);
            return milliseconds(start) * 1000;
        };
        if (i % 2 == 0) {
            meshMicro += timeWorld(meshWorld, meshHits);
            otherMicro += timeWorld(otherWorld, fieldHits);
        } else {
            otherMicro += timeWorld(otherWorld, fieldHits);
            meshMicro += timeWorld(meshWorld, meshHits);
        }
        for (std::size_t j = 0; j < frameCasts.size(); ++j) {
            tags[base + j] = {std::uint8_t(frameCasts[j].shape.kind), std::int8_t(frameCasts[j].scenario)};
            spans[base + j] = length(frameCasts[j].to - frameCasts[j].from);
            if (keepCasts) {
                const std::size_t invoker = castInvoker(j, frameCasts.size(), stepper.anchors.size());
                const bool meshInLod0 = meshHits[base + j].state == Hit::State::Contact &&
                                        pointInInvokerLod0(meshWorld, invoker, meshHits[base + j].position);
                const bool fieldInLod0 = fieldHits[base + j].state == Hit::State::Contact &&
                                         pointInInvokerLod0(otherWorld, invoker, fieldHits[base + j].position);
                comparison.casts.push_back({frame, int(j), frameCasts[j].shape, frameCasts[j].from, frameCasts[j].to,
                                            meshHits[base + j], fieldHits[base + j], frameCasts[j].scenario, invoker,
                                            meshInLod0, fieldInLod0});
            }
        }
    }
    comparison.meshMicroseconds = meshMicro;
    comparison.otherMicroseconds = otherMicro;
    comparison.terrainUpdates = stepper.updates;
    comparison.meshBuildPrepareCalls = stepper.buildPrepareCalls.size() > 0 ? stepper.buildPrepareCalls[0] : 0;
    comparison.otherBuildPrepareCalls = stepper.buildPrepareCalls.size() > 1 ? stepper.buildPrepareCalls[1] : 0;
    comparison.meshBuildPrepareMs = stepper.buildPrepareMs.size() > 0 ? stepper.buildPrepareMs[0] : 0.0;
    comparison.otherBuildPrepareMs = stepper.buildPrepareMs.size() > 1 ? stepper.buildPrepareMs[1] : 0.0;
    comparison.meshBuiltChunks = stepper.builtChunks.size() > 0 ? stepper.builtChunks[0] : 0;
    comparison.otherBuiltChunks = stepper.builtChunks.size() > 1 ? stepper.builtChunks[1] : 0;

    // Tally states, mismatches and paired contact distances from the recorded answers.
    for (std::size_t i = 0; i < total; ++i) {
        const int kind = tags[i].kind;
        const int scenario = tags[i].scenario;
        const Hit& mesh = meshHits[i];
        const Hit& field = fieldHits[i];
        comparison.meshContact += mesh.state == Hit::State::Contact;
        comparison.meshMiss += mesh.state == Hit::State::Miss;
        comparison.meshUnresolved += mesh.state == Hit::State::Unresolved;
        comparison.otherContact += field.state == Hit::State::Contact;
        comparison.otherMiss += field.state == Hit::State::Miss;
        comparison.otherUnresolved += field.state == Hit::State::Unresolved;
        if (mesh.state != field.state) {
            ++comparison.mismatchByKind[kind];
            ++comparison.mismatch;
            if (mesh.state == Hit::State::Unresolved || field.state == Hit::State::Unresolved) {
                ++comparison.refusalByKind[kind];
                ++comparison.refusal;
            }
        }
        if (scenario >= 0) {
            ++comparison.scenarioCasts[scenario];
            comparison.scenarioMeshContact[scenario] += mesh.state == Hit::State::Contact;
            comparison.scenarioOtherContact[scenario] += field.state == Hit::State::Contact;
            comparison.scenarioMismatch[scenario] += mesh.state != field.state;
        }
        if (mesh.state == Hit::State::Contact && field.state == Hit::State::Contact) {
            ++comparison.paired;
            comparison.pointDistances.push_back(length(field.position - mesh.position));
            comparison.pathDistances.push_back(std::abs(mesh.fraction - field.fraction) * spans[i]);
        }
    }

    std::sort(comparison.pointDistances.begin(), comparison.pointDistances.end());
    std::sort(comparison.pathDistances.begin(), comparison.pathDistances.end());
    comparison.p95PathDistance = percentile(comparison.pathDistances, 0.95);
    if (!comparison.pointDistances.empty()) {
        comparison.meanPointDistance =
            std::accumulate(comparison.pointDistances.begin(), comparison.pointDistances.end(), 0.0) /
            double(comparison.pointDistances.size());
        comparison.p95PointDistance = percentile(comparison.pointDistances, 0.95);
        comparison.maxPointDistance = comparison.pointDistances.back();
    }
    comparison.meshStorage = measureSweepStorage(meshWorld);
    comparison.otherStorage = measureSweepStorage(otherWorld);
    return comparison;
}

namespace {

// One storage block in the memory benchmark's terms: voxel = payloads + palette +
// DAG index; rows, render triangles and collision triangles counted separately, the
// render + collision geometry on its own line and the sum of all four as "all".
void printStorage(std::ostream& out, const char* label, const SweepStorage& storage) {
    out << "    voxel storage " << label << ' ' << double(storage.voxelBytes()) / 1048576.0 << " MiB (chunk "
        << double(storage.chunkFieldBytes) / 1048576.0 << " + shared "
        << double(storage.sharedFieldBytes) / 1048576.0 << " [palette index "
        << double(storage.sharedFieldIndexBytes) / 1048576.0 << "] + dag index "
        << double(storage.dagIndexBytes) / 1048576.0 << "), rows " << std::fixed << std::setprecision(3)
        << double(storage.rowBytes) / 1048576.0 << " MiB\n"
        << "    chunks " << label << ' ' << storage.chunks << " (" << storage.lod0Chunks << " LOD0), by LOD:";
    // Only levels that actually hold chunks: a 3D clipmap never opens the deep
    // global levels, so printing 26 zeros would bury the interesting numbers.
    int lastLod = 0;
    for (int lod = 0; lod < lodCount; ++lod)
        if (storage.lodChunks[std::size_t(lod)] > 0) lastLod = lod;
    for (int lod = 0; lod <= lastLod; ++lod)
        out << ' ' << lod << '=' << storage.lodChunks[std::size_t(lod)];
    out << '\n'
        << "    render triangles " << label << ' ' << double(storage.renderTriangleBytes()) / 1048576.0 << " MiB ("
        << storage.meshBytes << " bytes), " << storage.triangles << " triangles, "
        << (storage.triangles ? double(storage.meshBytes) / double(storage.triangles) : 0.0)
        << " B per triangle\n"
        << "    collision triangles " << label << ' ' << double(storage.collisionTriangleBytes()) / 1048576.0
        << " MiB (" << storage.triangleBytes << " bytes) | render + collision "
        << double(storage.geometryBytes()) / 1048576.0 << " MiB\n"
        << "    all " << label << ' ' << double(storage.allBytes()) / 1048576.0
        << " MiB (voxel + rows + render + collision)\n";
    // The mesh backend has no voxel field at all, so its voxel number is 0 by
    // construction, not a measurement; say so instead of leaving it ambiguous.
    if (!storage.voxelBytes() && storage.meshBytes)
        out << "    " << label << " is mesh only: no voxel field, its cost is render + collision triangles\n";
    if (storage.references)
        out << "    payloads " << storage.payloads << " unique from " << storage.references << " references ("
            << std::fixed << std::setprecision(2)
            << double(storage.references) / double(std::max<std::size_t>(1, storage.payloads)) << "x reuse, "
            << std::setprecision(1) << storage.payloadDedupPercent() << "% dedup)\n";
}

// Where a build's milliseconds went, straight from World::update's own clocks.
// sample/storage/mesh are summed per worker, so they can exceed the wall-clock
// updateMs when several threads overlap; physics is the activation window, which is
// where the collider work lands (a Bullet triangle mesh + BVH for the mesh backend,
// a field shape for every other one). This is the line that shows why a mesh build
// and a voxel build of the same terrain cost almost the same wall time.
void printBuildPhases(std::ostream& out, const char* label, const WorldStats& stats) {
    out << "    build phases " << label << ": sample " << stats.build.sampleMs << " ms, storage "
        << stats.build.storageMs << " ms, mesh " << stats.build.meshMs << " ms, physics " << stats.physicsLoadMs
        << " ms (worker sums; wall " << stats.updateMs << " ms, " << stats.build.built << " chunks)\n";
}

}  // namespace

void printSweepProfile(const SweepProfile& profile, std::ostream& out) {
    const double sweeps = double(profile.frames) * profile.castsPerFrame;
    out << std::fixed << std::setprecision(3) << "  sweep " << name(profile.backend) << " only";
    if (profile.placement == SweepPlacement::CapsuleStress) out << " [capsule stress]";
    out << ": " << profile.invokers << " invokers x " << profile.castsPerFrame / std::max(1, profile.invokers)
        << " casts x " << profile.frames << " frames, terrain " << name(profile.terrain) << ", spacing "
        << profile.density << " m, layout "
        << sweepLayoutName(profile.global) << ", invokers orbit " << invokerMetersPerFrame
        << " m/frame, terrain refreshed every " << profile.streamEvery << " frames (" << profile.terrainUpdates
        << " updates) = " << std::size_t(sweeps) << " sweeps\n"
        << "    build " << name(profile.backend) << ' ' << profile.buildMs << " ms\n";
    printBuildPhases(out, name(profile.backend), profile.stats);
    out << "    " << name(profile.backend) << " streaming build+prepare " << profile.buildPrepareCalls
         << " calls, total " << profile.buildPrepareMs << " ms, mean "
         << (profile.buildPrepareCalls > 0 ? profile.buildPrepareMs / profile.buildPrepareCalls : 0.0)
         << " ms per call, chunks built " << profile.builtChunks << " total, mean "
         << (profile.buildPrepareCalls > 0 ? double(profile.builtChunks) / profile.buildPrepareCalls : 0.0)
         << " per call\n";
    printStorage(out, name(profile.backend), profile.storage);
    if (profile.quantBricks) {
        const double merged = profile.quantReferences
            ? 100.0 * double(profile.quantReferences - profile.quantBricks) / double(profile.quantReferences) : 0.0;
        out << "    palette " << profile.quantBricks << " unique bricks for " << profile.quantReferences
            << " references (" << std::fixed << std::setprecision(2) << merged << "% merged), dense int16 would be "
            << std::setprecision(3) << double(profile.denseInt16Bytes) / 1048576.0 << " MiB\n";
    }
    if (profile.backend == Method::TileQuant) {
        const TileBrickReport report = tileBrickReport();
        if (report.bricks) {
            const double average = double(report.distinctSum) / double(report.bricks);
            // report.packedBytes holds the bytes the tables actually occupy, i.e.
            // the per-class layout choice, so the mean is the real cost per brick.
            const double perBrick = double(report.packedBytes) / double(report.bricks);
            const double vsNow = 100.0 * (perBrick / (64.0 * 2.0) - 1.0);
            out << "    brick tables " << report.bricks << " bricks, " << std::setprecision(1) << average
                << " distinct tiles each; class2:" << report.bucket4 << " class3:" << report.bucket8
                << " class4:" << report.bucket16 << " wide:" << report.bucketMore
                << ", layout mean " << std::setprecision(2) << perBrick << " B/brick (" << std::setprecision(1)
                << vsNow << "% vs the 128 B 16-bit table)\n";
        }
    }
    out << std::fixed << std::setprecision(3)
        << "    total " << profile.microseconds / 1000 << " ms, mean "
        << (sweeps > 0 ? profile.microseconds / sweeps : 0.0) << " us per sweep\n"
        << "    states " << profile.contact << '/' << profile.miss << '/' << profile.unresolved
        << " (contact/miss/unresolved)\n";
    for (int kind = 0; kind < 3; ++kind)
        out << "    " << kindNames[kind] << ": contact " << profile.contactByKind[kind] << ", miss "
            << profile.missByKind[kind] << ", unresolved " << profile.unresolvedByKind[kind] << '\n';
    if (profile.placement == SweepPlacement::CapsuleStress) {
        for (int scenario = 0; scenario < 3; ++scenario)
            out << "    scenario " << sweepScenarioNames[scenario] << ": " << profile.scenarioCasts[scenario]
                << " casts, contact " << profile.scenarioContact[scenario] << ", miss "
                << profile.scenarioMiss[scenario] << ", unresolved " << profile.scenarioUnresolved[scenario] << '\n';
    }
}

void printSweepComparison(const SweepComparison& comparison, std::ostream& out) {
    const double sweeps = double(comparison.frames) * comparison.castsPerFrame;
    out << std::fixed << std::setprecision(3) << "  sweep " << name(comparison.other) << " vs mesh";
    if (comparison.placement == SweepPlacement::CapsuleStress) out << " [capsule stress]";
    out << ": " << comparison.invokers << " invokers x "
        << comparison.castsPerFrame / std::max(1, comparison.invokers) << " casts x " << comparison.frames
        << " frames, terrain " << name(comparison.terrain) << ", spacing " << comparison.density << " m, layout "
        << sweepLayoutName(comparison.global)
        << ", invokers orbit " << invokerMetersPerFrame << " m/frame, terrain refreshed every "
        << comparison.streamEvery << " frames (" << comparison.terrainUpdates << " updates) = "
        << std::size_t(sweeps) << " sweeps per backend\n"
        << "    build mesh " << comparison.meshBuildMs << " ms, " << name(comparison.other) << ' '
        << comparison.otherBuildMs << " ms\n";
    printBuildPhases(out, "mesh", comparison.meshStats);
    printBuildPhases(out, name(comparison.other), comparison.otherStats);
    out << "    streaming build+prepare mesh " << comparison.meshBuildPrepareCalls << " calls, total "
        << comparison.meshBuildPrepareMs << " ms, mean "
        << (comparison.meshBuildPrepareCalls > 0 ? comparison.meshBuildPrepareMs / comparison.meshBuildPrepareCalls : 0.0)
         << " ms per call, chunks built " << comparison.meshBuiltChunks << " total; " << name(comparison.other) << ' '
        << comparison.otherBuildPrepareCalls
          << " calls, total " << comparison.otherBuildPrepareMs << " ms, mean "
          << (comparison.otherBuildPrepareCalls > 0 ? comparison.otherBuildPrepareMs / comparison.otherBuildPrepareCalls : 0.0)
         << " ms per call, chunks built " << comparison.otherBuiltChunks << " total\n";
    printStorage(out, "mesh", comparison.meshStorage);
    printStorage(out, name(comparison.other), comparison.otherStorage);
    out << std::fixed << std::setprecision(3)
        << "    mesh " << comparison.meshMicroseconds / 1000 << " ms, " << name(comparison.other) << ' '
        << comparison.otherMicroseconds / 1000 << " ms, mean " << comparison.meshMicroseconds / sweeps << " / "
        << comparison.otherMicroseconds / sweeps << " us, ratio "
        << (comparison.meshMicroseconds > 0 ? comparison.otherMicroseconds / comparison.meshMicroseconds : 0.0)
        << "x\n"
        << "    states mesh " << comparison.meshContact << '/' << comparison.meshMiss << '/'
        << comparison.meshUnresolved << ", " << name(comparison.other) << ' ' << comparison.otherContact << '/'
        << comparison.otherMiss << '/' << comparison.otherUnresolved << " (contact/miss/unresolved)\n"
        << "    mismatches " << comparison.mismatch << ", of which unresolved " << comparison.refusal << '\n';
    for (int kind = 0; kind < 3; ++kind)
        out << "    " << kindNames[kind] << ": mismatch " << comparison.mismatchByKind[kind] << ", unresolved "
            << comparison.refusalByKind[kind] << '\n';
    if (comparison.placement == SweepPlacement::CapsuleStress) {
        for (int scenario = 0; scenario < 3; ++scenario)
            out << "    scenario " << sweepScenarioNames[scenario] << ": " << comparison.scenarioCasts[scenario]
                << " casts, mesh contact " << comparison.scenarioMeshContact[scenario] << ", "
                << name(comparison.other) << " contact " << comparison.scenarioOtherContact[scenario]
                << ", mismatch " << comparison.scenarioMismatch[scenario] << '\n';
    }
    if (comparison.paired > 0)
        out << "    paired contacts " << comparison.paired << ", contact point gap mean "
            << comparison.meanPointDistance << " m, p95 " << comparison.p95PointDistance << " m, max "
            << comparison.maxPointDistance << " m, TOI p95 difference " << comparison.p95PathDistance << " m\n";
}

void writeSweepCsv(const SweepComparison& comparison, std::ostream& out) {
    out << std::fixed << std::setprecision(3)
        << "frame,index,invoker,scenario,kind,span_m,mesh_state,mesh_toi_m,mx,my,mz,field_state,field_toi_m,fx,fy,fz,"
           "point_delta_m,path_delta_m,normal_gap_m,mesh_in_invoker_lod0,field_in_invoker_lod0\n";
    for (const SweepCastSample& cast : comparison.casts) {
        const double span = length(cast.to - cast.from);
        const bool paired = cast.mesh.state == Hit::State::Contact && cast.field.state == Hit::State::Contact;
        out << cast.frame << ',' << cast.index << ',' << cast.invoker << ','
            << (cast.scenario >= 0 ? sweepScenarioNames[cast.scenario] : "-") << ','
            << csvKindName(cast.shape.kind) << ',' << span << ',' << csvStateName(cast.mesh.state) << ','
            << cast.mesh.fraction * span << ',' << cast.mesh.position.x << ',' << cast.mesh.position.y << ','
            << cast.mesh.position.z << ',' << csvStateName(cast.field.state) << ',' << cast.field.fraction * span << ','
            << cast.field.position.x << ',' << cast.field.position.y << ',' << cast.field.position.z << ',';
        if (paired) {
            const Vec delta = cast.field.position - cast.mesh.position;
            out << length(delta) << ',' << std::abs(cast.mesh.fraction - cast.field.fraction) * span << ','
                << dot(delta, cast.mesh.normal);
        } else {
            out << ",,";
        }
        out << ',';
        if (cast.mesh.state == Hit::State::Contact) out << (cast.meshInInvokerLod0 ? 1 : 0);
        out << ',';
        if (cast.field.state == Hit::State::Contact) out << (cast.fieldInInvokerLod0 ? 1 : 0);
        out << '\n';
    }
}

void writeSweepCsv(const SweepProfile& profile, std::ostream& out) {
    out << std::fixed << std::setprecision(3)
        << "backend,frame,index,invoker,scenario,kind,span_m,state,toi_m,x,y,z,contact_in_invoker_lod0\n";
    for (const SweepCastSample& cast : profile.casts) {
        const Hit& hit = cast.field;
        const double span = length(cast.to - cast.from);
        out << name(profile.backend) << ',' << cast.frame << ',' << cast.index << ',' << cast.invoker << ','
            << (cast.scenario >= 0 ? sweepScenarioNames[cast.scenario] : "-") << ','
            << csvKindName(cast.shape.kind) << ',' << span << ',' << csvStateName(hit.state) << ','
            << hit.fraction * span << ',' << hit.position.x << ',' << hit.position.y << ',' << hit.position.z << ',';
        if (hit.state == Hit::State::Contact) out << (cast.fieldInInvokerLod0 ? 1 : 0);
        out << '\n';
    }
}

// One-row aggregate summary for a finished sweep run: resident memory by budget,
// chunks per LOD, and the refined update budget. The shared baseline (select +
// sample) is listed separately; the backend-specific total is storage + physics
// only, and the render-triangle Marching Cubes segment is deliberately omitted.
void writeSweepSummaryCsv(const SweepProfile& profile, std::ostream& out) {
    const SweepStorage& s = profile.storage;
    const double mib = 1048576.0;
    const double refinedMs = profile.updStorageMs + profile.updPhysicsMs;
    const double refinedAvg = profile.updUpdates ? refinedMs / profile.updUpdates : 0.0;
    const double wallAvg = profile.updUpdates ? profile.updWallMs / profile.updUpdates : 0.0;
    std::string chunkHist;
    for (int lod = 0; lod < lodCount; ++lod) {
        if (lod) chunkHist += ':';
        chunkHist += std::to_string(s.lodChunks[std::size_t(lod)]);
    }
    out << std::fixed << std::setprecision(3)
        << "backend,terrain,layout,density_m,lod0_cells,invokers,shapes_per_invoker,frames,stream_every,updates,"
           "chunks,lod0_chunks,lod_chunks,render_tris,proxies,"
            "resident_terrain_MiB,voxel_MiB,palette_index_MiB,render_mesh_MiB,collision_MiB,"
           "baseline_select_ms,baseline_sample_ms,storage_ms,physics_ms,"
           "refined_total_ms,refined_avg_ms,wall_total_ms,wall_avg_ms,"
           "built_chunks,removed_chunks,added_tris,removed_tris\n";
    out << name(profile.backend) << ',' << name(profile.terrain) << ','
        << (profile.global ? "global" : "clipmap") << ',' << std::fixed << std::setprecision(6) << profile.density
        << std::setprecision(3) << ',' << profile.lod0Cells << ','
        << profile.invokers << ',' << profile.shapesPerInvoker << ',' << profile.frames << ','
        << profile.streamEvery << ',' << profile.updUpdates << ','
        << s.chunks << ',' << s.lod0Chunks << ',' << chunkHist << ',' << s.triangles << ',' << profile.proxies << ','
        << double(s.allBytes()) / mib << ',' << double(s.voxelBytes()) / mib << ','
        << double(s.sharedFieldIndexBytes) / mib << ','
        << double(s.renderTriangleBytes()) / mib << ',' << double(s.collisionTriangleBytes()) / mib << ','
        << profile.updSelectMs << ',' << profile.updSampleMs << ',' << profile.updStorageMs << ','
        << profile.updPhysicsMs << ',' << refinedMs << ',' << refinedAvg << ',' << profile.updWallMs << ','
        << wallAvg << ',' << profile.updBuilt << ',' << profile.updRemoved << ',' << profile.updAddedTris << ','
        << profile.updRemovedTris << '\n';
}

}  // namespace voxel
