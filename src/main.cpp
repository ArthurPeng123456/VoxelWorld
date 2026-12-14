#include "world.hpp"
#include "free_camera.hpp"
#include "shadow_cascades.hpp"
#include "post_process.hpp"
#include "invoker_navigation.hpp"
#include "sweep_test.hpp"
#include "collision_test.hpp"

#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
// windows.h still ships the legacy min/max and near/far macros; the benchmark
// code uses those as ordinary identifiers.
#undef near
#undef far
#undef small
#undef IN
#undef OUT
#endif

namespace voxel {
namespace {

namespace fs = std::filesystem;

struct Options {
    std::vector<Method> methods{Method::Mesh, Method::Grid, Method::Dag, Method::Vdb, Method::Brick};
    std::uint64_t seed{42};
    int frames{90};
    int warmup{6};
    int invokers{2};
    int queries{12};
    int bodies{48};
    int shapesPerInvoker{21};
    int settle{180};
    int streamEvery{6};
    double voxelDensity{1};
    std::uint32_t lod0Cells{defaultLod0Cells};
    TerrainPreset terrain{TerrainPreset::Classic};
    bool morton{}, global{}, obj{}, selfTest{}, selfTestGlobal{}, help{}, capsuleStress{}, sweepTest{}, sweepStress{};
    bool collisionTest{}, collisionTrajectory{};
    // --memory-test: measure one backend at one invoker count, voxel storage or
    // triangle meshes.
    bool memoryTest{};
    int memoryInvokers{};   // 0 = fall back to --invokers, then to 32
    int memoryKind{2};      // 0 voxel, 1 mesh, 2 both
    bool invokersGiven{}, shapesGiven{}, schemeGiven{};
    bool terrainGiven{}, densityGiven{}, framesGiven{};
    double collisionSpacing{0};  // 0 = fit the spawn grid inside the loaded area
    double collisionSpeed{0.2};  // trajectory invoker orbit speed, meters per frame
    int sweepBackend{-1};  // -1 = all field backends; 0..3 = mesh/grid/dag/vdb only
    int collisionBackend{-1};  // same convention as sweepBackend
    // Stage 3 page file: empty path keeps everything analytic.
    std::string volume;
    double volumeStep{1.0};
    double carveRadius{0};
    bool volumeGc{};
    fs::path output{"results"};
};

void help() {
    std::cout << "voxel_world [--scheme all|mesh|grid|dag|vdb|brick|quant|tilequant] [--seed N] [--frames N]\n"
              << "  [--invokers N] [--queries N] [--bodies N] [--warmup N] [--stream-every N]\n"
              << "  [--morton] [--global] [--obj] [--out DIRECTORY] [--capsule-stress]\n"
              << "  [--self-test] [--self-test-global] (full-planet integration tests)\n"
              << "  [--sweep-test] (sweep speed/mismatch/unresolved of each field backend vs mesh;\n"
              << "                    uses --invokers/--frames/--warmup/--stream-every/--voxel-density/--lod0-range,\n"
              << "                    invokers orbit a great circle at 1.5 m/frame;\n"
              << "                    defaults: --terrain volcanic --voxel-density 0.5 --invokers 500\n"
              << "                              --shapes-per-invoker 2 --frames 1)\n"
              << "  [--sweep-backend mesh|grid|dag|vdb|brick|quant|tilequant] (with --sweep-test: measure that backend alone)\n"
              << "  [--sweep-stress] (with --sweep-test: big tilted capsules over tilted/grazing/cross-chunk/\n"
              << "                    clear-miss/initial-overlap scenarios)\n"
              << "  [--memory-test] (build one clipmap for one backend at one invoker count and report\n"
              << "                    only its memory: voxel sample storage or Marching Cubes meshes;\n"
              << "                    writes memory-test.csv; use --scheme to pick the backend,\n"
              << "                    defaults: --terrain volcanic --voxel-density 0.5, all field backends, 32 invokers)\n"
              << "  [--memory-kind voxel|mesh|both] (with --memory-test: what to measure; default both)\n"
              << "  [--memory-invokers N] (with --memory-test: invoker count for every requested backend)\n"
              << "  [--collision-test] (drop 21 shapes around each invoker and compare terrain manifolds,\n"
              << "                    buried bodies and surface error of every field backend against mesh;\n"
              << "                    writes collision-<backend>.csv; default 6 invokers x 21 shapes)\n"
              << "  [--collision-trajectory] (with --collision-test: stream terrain and keep spawning,\n"
              << "                    writes trajectory-*.csv instead of comparing against mesh)\n"
              << "  [--collision-backend mesh|grid|dag|vdb|brick|quant|tilequant] (with --collision-test: that backend alone)\n"
              << "  [--shapes-per-invoker N] (bodies per invoker in the collision drop; default 21)\n"
              << "  [--settle N] (free-fall steps before collision measurement; default 180)\n"
              << "  [--collision-spacing M] (spawn grid spacing; 0 = fit inside the loaded LOD0 half extent)\n"
              << "  [--collision-speed M] (trajectory invoker orbit speed, meters per frame; default 0.2)\n"
              << "  [--voxel-density 0.125|0.25|0.5|1|2] (LOD0 spacing in meters; default 1m)\n"
              << "  [--lod0-range N] (global clipmap cells per edge; power of two >=32; default 128)\n"
              << "  [--terrain classic|mars|volcanic]\n"
              << "  [--volume PATH] [--volume-step M] [--carve R] [--volume-gc] (Stage 3 page file:\n"
              << "                    build from the voxel volume instead of the analytic field;\n"
              << "                    --carve digs one sphere at the first invoker, --volume-gc compacts)\n"
              << "Defaults: 90 frames, 6 warmup, 2 moving invokers plus a camera, 12 queries per type per frame,\n"
              << "48 bodies and a terrain update every 6 frames. Units are meters.\n";
}

Options options(int argc, char** argv) {
    Options opts;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&] {
            if (++i == argc) throw std::invalid_argument("Missing value for " + arg);
            return std::string(argv[i]);
        };
        auto number = [&] {
            const auto value = next();
            std::size_t count = 0;
            if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos) {
                throw std::invalid_argument("Expected a nonnegative integer for " + arg);
            }
            const auto result = std::stoull(value, &count);
            if (count != value.size()) throw std::invalid_argument("Invalid integer for " + arg);
            return result;
        };
        auto bounded = [&](int lo, int hi) {
            const auto value = number();
            if (value < std::uint64_t(lo) || value > std::uint64_t(hi)) {
                throw std::invalid_argument("Out of range for " + arg + " (" + std::to_string(lo) + ".." + std::to_string(hi) + ")");
            }
            return int(value);
        };
        if (arg == "--scheme") {
            const auto method = next();
            opts.schemeGiven = true;
            if (method == "all") opts.methods = {Method::Mesh, Method::Grid, Method::Dag, Method::Vdb, Method::Brick, Method::Quant, Method::TileQuant};
            else if (method == "mesh" || method == "1") opts.methods = {Method::Mesh};
            else if (method == "grid" || method == "2") opts.methods = {Method::Grid};
            else if (method == "dag" || method == "3") opts.methods = {Method::Dag};
            else if (method == "vdb" || method == "4") opts.methods = {Method::Vdb};
            else if (method == "brick" || method == "5") opts.methods = {Method::Brick};
            else if (method == "quant" || method == "6") opts.methods = {Method::Quant};
            else if (method == "tilequant" || method == "7") opts.methods = {Method::TileQuant};
            else throw std::invalid_argument("Invalid scheme: " + method);
        } else if (arg == "--seed") opts.seed = number();
        else if (arg == "--terrain") { opts.terrain = parseTerrainPreset(next()); opts.terrainGiven = true; }
        else if (arg == "--frames") { opts.frames = bounded(1, 100000); opts.framesGiven = true; }
        else if (arg == "--warmup") opts.warmup = bounded(0, 10000);
        else if (arg == "--invokers") { opts.invokers = parseInvokerCount(next()); opts.invokersGiven = true; }
        else if (arg == "--shapes-per-invoker") { opts.shapesPerInvoker = bounded(1, 1000); opts.shapesGiven = true; }
        else if (arg == "--queries") opts.queries = bounded(1, 10000);
        else if (arg == "--bodies") opts.bodies = bounded(0, 100000);
        else if (arg == "--stream-every") opts.streamEvery = bounded(1, 10000);
        else if (arg == "--out") opts.output = next();
        else if (arg == "--morton") opts.morton = true;
        else if (arg == "--global") opts.global = true;
        else if (arg == "--voxel-density" || arg == "--density") { opts.voxelDensity = parseVoxelDensity(next()); opts.densityGiven = true; }
        else if (arg == "--lod0-range") opts.lod0Cells = parseLod0Cells(next());
        else if (arg == "--obj") opts.obj = true;
        else if (arg == "--self-test") opts.selfTest = true;
        else if (arg == "--volume") opts.volume = next();
        else if (arg == "--volume-step") opts.volumeStep = std::stod(next());
        else if (arg == "--carve") opts.carveRadius = std::stod(next());
        else if (arg == "--volume-gc") opts.volumeGc = true;
        else if (arg == "--self-test-global") opts.selfTestGlobal = true;
        else if (arg == "--capsule-stress") opts.capsuleStress = true;
        else if (arg == "--sweep-test") opts.sweepTest = true;
        else if (arg == "--collision-test") opts.collisionTest = true;
        else if (arg == "--collision-trajectory") { opts.collisionTrajectory = true; opts.collisionTest = true; }
        else if (arg == "--settle") opts.settle = bounded(0, 10000);
        else if (arg == "--collision-spacing") opts.collisionSpacing = std::stod(next());
        else if (arg == "--collision-speed") opts.collisionSpeed = std::stod(next());
        else if (arg == "--collision-backend") {
            const std::string value = next();
            if (value == "mesh" || value == "1") opts.collisionBackend = 0;
            else if (value == "grid" || value == "2") opts.collisionBackend = 1;
            else if (value == "dag" || value == "3") opts.collisionBackend = 2;
            else if (value == "vdb" || value == "4") opts.collisionBackend = 3;
            else if (value == "brick" || value == "5") opts.collisionBackend = 4;
            else if (value == "quant" || value == "6") opts.collisionBackend = 5;
            else if (value == "tilequant" || value == "7") opts.collisionBackend = 6;
            else throw std::invalid_argument("--collision-backend requires mesh, grid, dag, vdb, brick, quant or tilequant");
            opts.collisionTest = true;
        }
        else if (arg == "--sweep-stress") { opts.sweepStress = true; opts.sweepTest = true; }
        else if (arg == "--memory-test") opts.memoryTest = true;
        else if (arg == "--memory-kind") {
            const std::string value = next();
            if (value == "voxel" || value == "field") opts.memoryKind = 0;
            else if (value == "mesh" || value == "triangle" || value == "triangles") opts.memoryKind = 1;
            else if (value == "both" || value == "all") opts.memoryKind = 2;
            else throw std::invalid_argument("--memory-kind requires voxel, mesh or both");
            opts.memoryTest = true;
        }
        else if (arg == "--memory-invokers") {
            // One count, shared by every requested backend; naming it implies the test.
            opts.memoryInvokers = parseInvokerCount(next());
            opts.memoryTest = true;
        }
        else if (arg == "--sweep-backend") {
            const std::string value = next();
            if (value == "mesh" || value == "1") opts.sweepBackend = 0;
            else if (value == "grid" || value == "2") opts.sweepBackend = 1;
            else if (value == "dag" || value == "3") opts.sweepBackend = 2;
            else if (value == "vdb" || value == "4") opts.sweepBackend = 3;
            else if (value == "brick" || value == "5") opts.sweepBackend = 4;
            else if (value == "quant" || value == "6") opts.sweepBackend = 5;
            else if (value == "tilequant" || value == "7") opts.sweepBackend = 6;
            else throw std::invalid_argument("--sweep-backend requires mesh, grid, dag, vdb, brick, quant or tilequant");
            opts.sweepTest = true;
        }
        else if (arg == "--help" || arg == "-h") opts.help = true;
        else throw std::invalid_argument("Unknown argument: " + arg);
    }
    if (std::int64_t(opts.frames) * opts.queries > 1'000'000) throw std::invalid_argument("frames * queries must be at most 1000000");
    return opts;
}

struct Query { int kind; Vec from, to; Shape shape; int scenario{-1}; };

constexpr const char* capsuleCases[] = {"tilted", "grazing", "cross_chunk", "clear_miss", "initial_overlap"};

std::vector<Query> queries(const Planet& planet, const std::vector<Vec>& invokers, int count, int frame,
                           std::uint64_t seed, bool capsuleStress) {
    std::mt19937_64 rng(seed ^ (0xb65944d0259327d3ULL * std::uint64_t(frame + 1)));
    auto random = [&] { return (rng() >> 11) * 0x1p-53; };
    std::vector<Query> list;
    list.reserve(std::size_t(count) * 4);
    for (int i = 0; i < count; ++i) {
        const Vec up = unit(invokers[std::size_t(i) % invokers.size()]);
        const auto axes = frameAt(up);
        const Vec direction = unit(up * planetRadius + axes[0] * (1100 * (random() - 0.5))
                                                    + axes[1] * (1100 * (random() - 0.5)));
        const Vec surface = planet.surface(direction);
        const Vec tangent = frameAt(direction)[0] * (20 + 125 * random());
        if (capsuleStress) {
            const Vec along = unit(tangent);
            const double tilt = (0.14 + 1.40 * random()) * (i % 2 == 0 ? 1 : -1);
            const Vec axis = unit(direction * std::cos(tilt) + along * std::sin(tilt));
            const Shape shape{ShapeKind::Capsule, {6 + 16 * random(), 0, 8 + 41 * random()}, frameAt(axis)};
            const double height = shape.size.x + std::abs(dot(axis, direction)) * shape.size.z;
            const int scenario = (i + frame) % int(std::size(capsuleCases));
            Vec from, to;
            switch (scenario) {
                case 0:
                    from = surface + direction * (height + 85) - tangent;
                    to = surface - direction * 65 + tangent;
                    break;
                case 1:
                    from = surface + direction * (height + 5.0) - along * 175;
                    to = surface + direction * (height - 1.0) + along * 180;
                    break;
                case 2:
                    // The path is longer than a chunk's diagonal.
                    from = surface + direction * 460 - along * 1550;
                    to = surface - direction * 115 + along * 1550;
                    break;
                case 3:
                    from = surface + direction * 240 - tangent;
                    to = surface + direction * 235 + tangent;
                    break;
                default:
                    from = surface + direction * (height * 0.40);
                    to = surface + direction * 150;
                    break;
            }
            list.push_back({2, from, to, shape, scenario});
            continue;
        }
        const double height = i % 5 == 0 ? 750 : 130;
        const Vec from = surface + direction * height;
        const Vec to = (i + frame) % 4 == 0 ? from + tangent * 3 : surface - direction * 85 + tangent;
        for (int kind = 0; kind < 4; ++kind) list.push_back({kind, from, to, sampleShape(kind, direction)});
    }
    return list;
}

void spawn(World& world, const Planet& planet, int count, const std::vector<Vec>& invokers) {
    for (int i = 0; i < count; ++i) {
        const auto group = std::size_t(i) / invokers.size();
        const auto invoker = invokers[std::size_t(i) % invokers.size()];
        const auto axes = frameAt(unit(invoker));
        const double angle = group * 2.39996322972865;
        const double radius = 3 * std::sqrt(double(group));
        const Vec up = unit(invoker + (axes[0] * std::cos(angle) + axes[1] * std::sin(angle)) * radius);
        const int kind = i % 3 + 1;
        const Shape shape = sampleShape(kind, up);
        const double support = kind == 1 ? shape.size.x : kind == 2 ? shape.size.x + shape.size.z : shape.size.z;
        world.physics.addBody(shape, planet.surface(up) + up * (support + 1.5 + 0.35 * (i % 9)), up * -1.5);
    }
}

double percentile(std::vector<double>& sorted, double percent) {
    if (sorted.empty()) return 0;
    return sorted[std::max<std::size_t>(1, std::size_t(std::ceil(sorted.size() * percent))) - 1];
}

struct QueryMetrics {
    std::vector<double> durations;
    struct Outcome { Hit::State state; double pathPosition; bool initial; };
    std::vector<Outcome> results;
    int hits{}, unresolved{}, initial{};
};

struct Agreement {
    int mismatch{}, paired{};
    double p95Distance{};
};

Agreement agreement(const QueryMetrics& mesh, const QueryMetrics& other) {
    Agreement result;
    std::vector<double> errors;
    for (std::size_t j = 0; j < other.results.size(); ++j) {
        const auto a = mesh.results[j], b = other.results[j];
        if (b.state == Hit::State::Unresolved) continue;
        result.mismatch += a.state != b.state;
        if (a.state == Hit::State::Contact && b.state == Hit::State::Contact) {
            errors.push_back(std::abs(a.pathPosition - b.pathPosition));
        }
    }
    std::sort(errors.begin(), errors.end());
    result.paired = int(errors.size());
    result.p95Distance = percentile(errors, 0.95);
    return result;
}

std::ofstream createFile(const fs::path& path) {
    std::ofstream stream(path);
    if (!stream) throw std::runtime_error("Could not create " + path.string());
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream << std::fixed << std::setprecision(6);
    return stream;
}

void exportMesh(const fs::path& path, const World& world, const std::vector<Vec>& invokers, Vec camera) {
    auto out = createFile(path);
    out << "# VoxelWorld Marching Cubes, world coordinates in meters\n";
    out << "# voxel_density " << world.voxelDensity() << '\n';
    out << "# finest_spacing_m " << world.voxelDensity() << '\n';
    out << "# lod0_cells_per_edge " << world.lod0Cells() << '\n';
    for (const Vec p : invokers) out << "# invoker " << p.x << ' ' << p.y << ' ' << p.z << '\n';
    out << "# camera_invoker " << camera.x << ' ' << camera.y << ' ' << camera.z << '\n';
    for (const auto& window : world.clipmapWindows()) {
        const auto& b = window.box;
        out << "# clipmap " << window.invoker << ' ' << window.lod << ' '
            << b.lo.x << ' ' << b.lo.y << ' ' << b.lo.z << ' ' << b.hi.x << ' ' << b.hi.y << ' ' << b.hi.z << '\n';
    }
    std::size_t index = 1;
    for (const auto& entry : world.chunks) {
        const auto& chunk = *entry.second;
        if (chunk.meshEmpty()) continue;
        out << "o chunk_" << chunk.key.x << '_' << chunk.key.y << '_' << chunk.key.z << "_S" << chunk.key.level << "_LOD" << chunk.lod << '\n';
        for (const auto& triangle : chunk.triangles()) {
            for (Vec p : triangle.vertices) out << "v " << p.x << ' ' << p.y << ' ' << p.z << '\n';
            out << "f " << index << ' ' << index + 1 << ' ' << index + 2 << '\n';
            index += 3;
        }
    }
}

void logBuild(std::ostream& out, Method method, int frame, const WorldStats& stats, const std::array<int, lodCount>& lodCounts,
              const TerrainMemory& memory, double stepMs, int contacts, bool scheduled) {
    out << name(method) << ',' << frame << ',' << stats.updateMs << ',' << stats.selectMs << ','
        << stats.build.sampleMs << ',' << stats.build.storageMs << ',' << stats.build.meshMs << ','
        << stats.physicsLoadMs << ',' << stats.build.built << ',' << stats.build.removed;
    for (int count : lodCounts) out << ',' << count;
    out << ',' << memory.fields << ',' << memory.physics << ',' << memory.meshes << ',' << stepMs << ',' << contacts
        << ',' << scheduled << ',' << stats.windowVisits << ',' << stats.changedOwners << ',' << memory.metadata
        << ',' << memory.total() << ',' << stats.stagingBytes << '\n';
}

Vec replayCamera(Vec target, int frame) {
    const Vec up = unit(target);
    return target + up * 1450 + frameAt(up)[0] * (1100 + 850 * std::sin(0.06 * frame));
}

struct QueryResults {
    std::array<QueryMetrics, 4> types;
    std::array<QueryMetrics, std::size(capsuleCases)> capsules;
};

QueryResults run(const Options& opts, Method method, std::ostream& frames, std::ostream& summary, std::ostream& streaming,
                 const QueryResults* meshReference, const QueryResults* fieldReference, std::ostream* capsuleReport) {
    Planet planet(opts.seed, opts.terrain);
    World world(planet, method, opts.morton, opts.voxelDensity);
    world.setLod0Cells(opts.lod0Cells);
    auto invokers = invokerPositions(planet, opts.invokers, 0);
    // Stage 3: attach the sparse page file before any build, optionally carve
    // once so the run demonstrates that builds read the volume, not the CSG.
    std::shared_ptr<VoxelVolume> volume;
    if (!opts.volume.empty()) {
        volume = std::make_shared<VoxelVolume>(opts.volumeStep, opts.volume);
        volume->load();
        planet.attachVolume(volume);
        const auto loaded = volume->stats();
        summary << "volume " << opts.volume << ": " << loaded.pages << " pages, " << loaded.fileBytes
                << " B file, band " << volume->band() << " m\n";
        if (opts.carveRadius > 0) {
            planet.carve(planet.surface(unit(invokers.front())), opts.carveRadius);
            summary << "volume carve: r=" << opts.carveRadius << " m, " << volume->stats().pages << " pages after rasterise\n";
        }
    }
    Vec camera = replayCamera(invokers.front(), 0);
    const WorldStats initial = world.update(invokers, opts.global, camera);
    auto memory = world.terrainMemory();
    auto lodCounts = world.lodCounts();
    logBuild(frames, method, -1, initial, lodCounts, memory, 0, 0, true);
    spawn(world, planet, opts.bodies, invokers);
    for (int i = 0; i < opts.warmup; ++i) {
        for (const Query& q : queries(planet, invokers, opts.queries, i, opts.seed, opts.capsuleStress)) {
            if (q.kind == 0) world.physics.ray(q.from, q.to);
            else world.physics.sweep(q.shape, q.from, q.to);
        }
        world.physics.step(1.0 / 60, true);
    }

    QueryResults metrics;
    std::vector<double> steps, updates, changedUpdates, stationaryUpdates, changedSelect;
    int totalBuilt = 0, totalRemoved = 0, maxContacts = 0;
    std::size_t peakCollision = memory.fields + memory.physics;
    std::size_t peakResident = memory.total(), peakOverlap = memory.total();
    std::size_t peakStaged = initial.stagingBytes, peakFields = memory.fields, peakMeshes = memory.meshes;
    std::size_t visited = 0, changedOwners = 0;
    for (int frame = 0; frame < opts.frames; ++frame) {
        WorldStats stats;
        const auto moving = invokerPositions(planet, opts.invokers, frame);
        const bool scheduled = frame > 0 && frame % opts.streamEvery == 0;
        if (scheduled) {
            camera = replayCamera(moving.front(), frame);
            stats = world.update(moving, opts.global, camera);
            if (stats.build.built || stats.build.removed) {
                changedUpdates.push_back(stats.updateMs);
                changedSelect.push_back(stats.selectMs);
            } else stationaryUpdates.push_back(stats.updateMs);
            updates.push_back(stats.updateMs);
            totalBuilt += stats.build.built;
            totalRemoved += stats.build.removed;
            visited += stats.windowVisits;
            changedOwners += stats.changedOwners;
            peakOverlap = std::max(peakOverlap, memory.total() + stats.stagingBytes);
            memory = world.terrainMemory();
            lodCounts = world.lodCounts();
            peakResident = std::max(peakResident, memory.total());
            peakOverlap = std::max(peakOverlap, memory.total());
            peakStaged = std::max(peakStaged, stats.stagingBytes);
            peakCollision = std::max(peakCollision, memory.fields + memory.physics);
            peakFields = std::max(peakFields, memory.fields);
            peakMeshes = std::max(peakMeshes, memory.meshes);
        }
        const auto workload = queries(planet, moving, opts.queries, frame, opts.seed, opts.capsuleStress);
        for (const auto& q : workload) {
            const auto timer = Clock::now();
            const Hit result = q.kind == 0 ? world.physics.ray(q.from, q.to) : world.physics.sweep(q.shape, q.from, q.to);
            const auto elapsed = milliseconds(timer) * 1000;
            const QueryMetrics::Outcome outcome{result.state, result.fraction * length(q.to - q.from), result.initial};
            auto& m = metrics.types[q.kind];
            m.durations.push_back(elapsed);
            m.results.push_back(outcome);
            m.hits += result.state == Hit::State::Contact;
            m.unresolved += result.state == Hit::State::Unresolved;
            m.initial += result.initial;
            if (q.scenario >= 0) {
                auto& c = metrics.capsules[q.scenario];
                c.durations.push_back(elapsed);
                c.results.push_back(outcome);
                c.hits += result.state == Hit::State::Contact;
                c.unresolved += result.state == Hit::State::Unresolved;
                c.initial += result.initial;
            }
        }
        const auto timer = Clock::now();
        world.physics.step(1.0 / 60, true);
        const auto elapsed = milliseconds(timer);
        const int contacts = world.physics.terrainContacts();
        maxContacts = std::max(maxContacts, contacts);
        steps.push_back(elapsed);
        logBuild(frames, method, frame, stats, lodCounts, memory, elapsed, contacts, scheduled);
    }
    if (opts.obj) {
        exportMesh(opts.output / (std::string(name(method)) + ".obj"), world,
                   invokerPositions(planet, opts.invokers, (opts.frames - 1) / opts.streamEvery * opts.streamEvery), camera);
    }

    int below = 0;
    for (int i = 0; i < opts.bodies; ++i) below += planet.sdf(world.physics.bodyPosition(i)) < -1;
    std::sort(steps.begin(), steps.end());
    std::sort(updates.begin(), updates.end());
    std::sort(changedUpdates.begin(), changedUpdates.end());
    std::sort(stationaryUpdates.begin(), stationaryUpdates.end());
    std::sort(changedSelect.begin(), changedSelect.end());
    streaming << name(method) << ',' << opts.seed << ',' << opts.invokers << ",1," << opts.global
              << ',' << initial.updateMs << ',' << updates.size() << ',' << changedUpdates.size()
              << ',' << percentile(changedUpdates, 0.50) << ',' << percentile(changedUpdates, 0.95)
              << ',' << percentile(changedUpdates, 1.0) << ',' << percentile(changedSelect, 0.95)
              << ',' << percentile(stationaryUpdates, 0.95) << ',' << totalBuilt << ',' << totalRemoved
              << ',' << visited << ',' << changedOwners << ',' << peakResident << ',' << peakOverlap << ',' << peakStaged
              << ',' << peakFields << ',' << peakMeshes << ',' << peakCollision << '\n';
    std::cout << name(method) << " initial " << initial.updateMs << " ms, step P95 " << percentile(steps, 0.95)
              << " ms, peak collision " << (double(peakCollision) / 1048576) << " MiB, max contacts "
              << maxContacts << ", below analytic surface " << below << '\n';
    constexpr const char* labels[] = {"ray", "sphere", "capsule", "box"};
    for (int i = 0; i < 4; ++i) {
        auto& m = metrics.types[i];
        if (m.durations.empty()) continue;
        std::sort(m.durations.begin(), m.durations.end());
        const Agreement comparison = meshReference ? agreement(meshReference->types[i], m) : Agreement{};
        summary << name(method) << ',' << labels[i] << ',' << (method == Method::Grid && opts.morton ? "morton" : "default")
                << ',' << opts.seed << ',' << opts.frames << ',' << opts.invokers << ',' << opts.bodies << ',' << opts.global
                << ',' << opts.warmup << ',' << opts.streamEvery << ',' << m.results.size() << ',' << m.hits << ','
                << m.initial << ',' << m.unresolved << ',';
        if (meshReference) summary << comparison.mismatch << ',' << comparison.paired << ',' << comparison.p95Distance;
        else summary << ",,";
        summary << ',' << percentile(m.durations, 0.50) << ',' << percentile(m.durations, 0.95) << ','
                << percentile(m.durations, 0.99) << ','
                << (m.durations.size() * 1e6 / std::accumulate(m.durations.begin(), m.durations.end(), 0.0))
                << ',' << initial.updateMs << ',' << percentile(updates, 0.95)
                << ',' << percentile(steps, 0.50) << ',' << percentile(steps, 0.95) << ',' << percentile(steps, 0.99)
                << ',' << peakCollision << ',' << totalBuilt << ',' << totalRemoved << ',' << maxContacts << ',' << below << ',';
        if (fieldReference) {
            const auto& reference = fieldReference->types[i].results;
            const auto different = std::inner_product(reference.begin(), reference.end(), m.results.begin(), 0,
                std::plus<int>{}, [](const QueryMetrics::Outcome& a, const QueryMetrics::Outcome& b) {
                    return a.state != b.state || a.initial != b.initial || std::abs(a.pathPosition - b.pathPosition) > 1e-8;
                });
            summary << different;
        }
        summary << '\n';
        std::cout << "  " << labels[i] << " P95 " << percentile(m.durations, 0.95) << " us, hits "
                  << m.hits << ", unresolved " << m.unresolved;
        if (meshReference) std::cout << ", mismatches " << comparison.mismatch << ", paired P95 error " << comparison.p95Distance << " m";
        std::cout << '\n';
    }
    if (capsuleReport) {
        for (std::size_t i = 0; i < metrics.capsules.size(); ++i) {
            auto& c = metrics.capsules[i];
            std::sort(c.durations.begin(), c.durations.end());
            *capsuleReport << name(method) << ',' << capsuleCases[i] << ',' << c.durations.size() << ',' << c.hits << ','
                           << c.initial << ',' << c.unresolved << ',' << percentile(c.durations, 0.50) << ','
                           << percentile(c.durations, 0.95) << ',' << percentile(c.durations, 0.99) << ',';
            if (meshReference) {
                const auto compared = agreement(meshReference->capsules[i], c);
                *capsuleReport << compared.mismatch << ',' << compared.paired << ',' << compared.p95Distance;
            } else *capsuleReport << ",,";
            *capsuleReport << '\n';
        }
    }
    // Stage 3: the page file outlives the run, so a later process sees the same
    // edited geometry even though the brush stack was never serialised.
    if (volume) {
        if (opts.volumeGc) {
            const auto freed = volume->collect();
            summary << "volume gc: " << freed << " slots reclaimed\n";
            std::cout << "volume gc: " << freed << " slots reclaimed\n";
        }
        volume->flush();
        const auto stats = volume->stats();
        summary << "volume flush: " << stats.slotWrites << " slot writes, " << stats.fileBytes << " B file, "
                << stats.pages << " pages, " << stats.coWrites << " copy-on-write clones\n";
        std::cout << "volume flush: " << stats.slotWrites << " slot writes, " << stats.fileBytes << " B file, "
                  << stats.pages << " pages, " << stats.coWrites << " copy-on-write clones\n";
    }
    return metrics;
}

void check(bool condition, const std::string& description) {
    if (!condition) throw std::runtime_error(std::string("Self-test failed: ") + description);
}

std::unique_ptr<Chunk> fixture(Method method, bool morton, bool saddle = false, Key key = {0, 0, 0, 6}) {
    const int n = saddle ? 1 : 32;
    const auto box = bounds(key);
    auto chunk = std::make_unique<Chunk>(Chunk{key, key.level, n, box, (box.hi.x - box.lo.x) / n, {}, {}, {}, {}, {}});
    std::vector<float> sample;
    for (int z = 0; z <= n; ++z) for (int y = 0; y <= n; ++y) {
        for (int x = 0; x <= n; ++x) {
            sample.push_back(saddle ? float((x - 0.3) * (y - 0.7)) : float(z * chunk->spacing - 797));
        }
    }
    chunk->field = makeStorage(method, n + 1, sample, morton, chunk->spacing, chunk->box.lo);
    meshChunk(*chunk);
    return chunk;
}

WorldStats waitForPublication(World& world) {
    // Correctness tests wait for completion. CTest supplies the process timeout.
    for (;;) {
        if (auto published = world.pollUpdate()) return *published;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void verifyLodRangePublication() {
    const Planet planet(42);
    const auto invokers = invokerPositions(planet, 1, 0);
    const Vec point = invokers.front(), up = unit(point);
    const Vec camera = point + up * 100000;
    World world(planet, Method::Grid, false);
    world.setLod0Cells(64);
    world.update(invokers, true, camera);
    const auto before = world.lodCounts();
    Vec farther;
    for (int distance = 1; distance < 512; ++distance) {
        farther = planet.surface(unit(point + frameAt(up)[0] * distance));
        if (!world.hasFinestLod(farther)) break;
    }
    check(world.requestUpdate(invokers, true, camera, true), "current range can already have an update in flight");
    world.setLod0Cells(128);
    check(!world.requestUpdate(invokers, true, camera, true), "new range waits for the existing update");
    waitForPublication(world);
    check(world.lod0Cells() == 64 && world.lodCounts() == before,
          "old in-flight batch cannot publish the newly requested range prematurely");
    check(world.requestUpdate(invokers, true, camera, true), "stationary range change starts a background build");
    check(world.lod0Cells() == 64 && world.lodCounts() == before,
          "pending range retains the published cell count and block counts");
    const auto expanded = waitForPublication(world);
    const auto after = world.lodCounts();
    std::array<int, lodCount> actual{};
    for (const auto& item : world.chunks) ++actual[item.second->lod];
    check(world.lod0Cells() == 128 && after[0] > before[0] && after == actual && world.hasFinestLod(farther),
          "larger cell count publishes expanded fine data and matching LOD statistics without movement");
    world.setLod0Cells(64);
    check(world.requestUpdate(invokers, true, camera, true), "stationary range reduction starts a background build");
    waitForPublication(world);
    check(world.lod0Cells() == 64 && world.lodCounts() == before && !world.hasFinestLod(farther),
          "restoring the cell count restores the original stationary layout and statistics");
    std::cout << "LOD range 64 -> 128 -> 64 cells/edge: LOD0 blocks " << before[0] << " -> " << after[0]
              << " -> " << world.lodCounts()[0] << "; expanded update " << expanded.updateMs << " ms.\n";
}

void verifyDensitySwitch(World& world, const std::vector<Vec>& invokers, bool global, Vec point) {
    const Vec up = unit(point);
    const Key oldKey = keyAt(point), newKey = keyAt(point, voxelDensityShift(0.125));
    const auto body = world.physics.addBody(sampleShape(1, up), point + up * 100, up * -10);
    const Vec before = world.physics.bodyPosition(body);
    world.setVoxelDensity(0.125);
    check(world.requestUpdate(invokers, global, point), "runtime density switch starts a background build");
    check(world.voxelDensity() == 1 && world.chunks.count(oldKey) != 0 && world.chunks.count(newKey) == 0,
          "runtime density switch preserves the published field until activation");
    const auto published = waitForPublication(world);
    const auto fine = world.chunks.find(newKey);
    check(published.build.built > 0 && published.build.removed > 0 && world.voxelDensity() == 0.125 &&
          world.chunks.count(oldKey) == 0 && fine != world.chunks.end() &&
          fine->second->spacing == 0.125 && fine->second->field && !fine->second->meshEmpty(),
          "runtime density switch publishes the new field and meshes");
    check(world.physics.ray(point + up * 500, point - up * 500).state == Hit::State::Contact,
          "density replacement publishes queryable terrain");
    check(length(world.physics.bodyPosition(body) - before) == 0, "density replacement retains body transforms");
    world.physics.step(1.0 / 60, true);
    check(world.physics.bodySpeed(body) > 9, "density replacement retains body velocity");
}

void selfTestGlobalTerrain() {
    const Planet planet(42);
    const auto first = invokerPositions(planet, 1, 0);
    {
        check(defaultLod0Cells == 128 && validLod0Cells(32) && validLod0Cells(4096) &&
              !validLod0Cells(0) && !validLod0Cells(16) && !validLod0Cells(500),
              "LOD0 range is a power-of-two cell count per edge, default 128, at least one brick");
        check(parseLod0Cells(std::string("4096")) == 4096 && parseLod0Cells(std::wstring(L"128")) == defaultLod0Cells,
              "CLI and viewer parse the same cell count");
        for (const auto* text : {"", "16", "500", "-32", "4096m", "8388608", "4294967296", "18446744073709551615"}) {
            bool rejected = false;
            try { parseLod0Cells(std::string(text)); } catch (const std::invalid_argument&) { rejected = true; }
            check(rejected, "range parser rejects invalid or overflowing cell counts");
        }
        for (double density : voxelDensities) {
            const int shift = voxelDensityShift(density), count = lodWindowCount(defaultLod0Cells, shift);
            const auto cells = fieldCellsPerAxis(shift);
            check((cells & (cells - 1)) == 0 && cells * density == fieldSideLength,
                  "every spacing covers the same power-of-two planetary field");
            check(lodSideLength(4096, shift) == 4096 * density && lodSideLength(4096, shift, 1) == 8192 * density,
                  "4096 means cells per edge; spacing and nominal side length double at each LOD");
            check(lodSideLength(defaultLod0Cells, shift, count - 1) / 2 < fieldSideLength &&
                  lodSideLength(defaultLod0Cells, shift, count) / 2 >= fieldSideLength &&
                  lodWindowCount(defaultLod0Cells * 2, shift) == count - 1,
                  "the fallback reaches the entire field from off-center invokers");
            Clipmap scaled(shift, planet.elevationRange(), &planet);
            std::size_t visits = 0;
            scaled.update(first, true, visits, 64);
            const auto box = scaled.windows().front().box;
            const double step = std::min(64 * density / 4, gridChunkSize(shift));
            check(box.contains(first[0]) && box.hi.x - box.lo.x == 64 * density + 1.25 * step,
                  "published window reports nominal sample-count side plus anchor and hysteresis padding");
            for (const auto& leaf : scaled.layout())
                check(leaf.second == leaf.first.level && chunkCells(leaf.first, leaf.second) == fineCells,
                      "global LOD bricks keep 32 cells per edge while their world size doubles");
        }
        constexpr int shift = -3;
        constexpr std::uint32_t cells = 64;
        const double radius = lodSideLength(cells, shift) / 2;
        const int count = lodWindowCount(cells, shift);
        const Vec start = first[0], other = planet.surface(unit(start * -1));
        Clipmap rolling(shift, planet.elevationRange(), &planet);
        std::size_t visits = 0;
        rolling.update({start, other}, true, visits, cells);
        const auto compareFull = [&](bool checkCoarseTraversal = false) {
            Layout ideal, oracle;
            std::size_t fullVisits = 0;
            const auto windows = rolling.windows();
            updatePlanetLayout(ideal, oracle, windows, {}, shift, true, fullVisits, planet.elevationRange(), &planet);
            check(rolling.layout() == oracle, "incremental global LOD equals a full rebuild including sparse classification and 2:1 balance");
            if (checkCoarseTraversal) {
                const auto half = splat(fieldSideLength / 2);
                std::size_t coarseVisits = 0;
                const auto changes = updatePlanetLayout(ideal, oracle, windows, {{{half * -1, half}, count - 1}},
                                                        shift, false, coarseVisits, planet.elevationRange(), &planet);
                check(changes.empty() && coarseVisits < fullVisits / 8,
                      "a coarse slab skips fine subtrees even when it spans the field");
            }
        };
        compareFull(true);
        const Vec axes = frameAt(unit(start))[0];
        for (double distance : {radius * 0.1, radius * 0.2, radius * 0.8, radius * 4, -radius * 3, 0.0}) {
            const Vec live = planet.surface(unit(start + axes * distance));
            rolling.update({live, other}, true, visits, cells);
            compareFull();
            check(rolling.layout().at(keyAt(live, shift)) == 0, "rolling and negative movement retain real LOD0 samples");
            check(rolling.update({live, other}, true, visits, cells).empty() && visits == 0,
                  "stationary windows do not rebuild");
        }
        const auto initial = rolling.windows();
        const Vec moved = planet.surface(unit(start + axes * (radius * 5)));
        rolling.update({moved, other}, true, visits, cells, true);
        int movedWindows = 0;
        const auto next = rolling.windows();
        for (std::size_t i = 0; i < next.size(); ++i)
            movedWindows += length(next[i].box.lo - initial[i].box.lo) != 0;
        check(movedWindows == 1 && next.front().box.contains(moved) && rolling.layout().at(keyAt(moved, shift)) == 0,
              "a teleport publishes the fine window first, rolling only one window per batch");
        compareFull();
        for (int i = 0; i < 4 * count; ++i) {
            rolling.update({moved, other}, true, visits, cells, true);
            compareFull();
        }
        rolling.update({start}, true, visits, 128);
        compareFull();
        rolling.update({}, true, visits, 128);
        compareFull();
        Clipmap predicted(shift, planet.elevationRange(), &planet);
        predicted.update({start, other}, true, visits, cells);
        for (int i = 1; i <= 24; ++i) {
            const double distance = (i <= 16 ? i : 32 - i) * radius * 0.1;
            const Vec live = planet.surface(unit(start + axes * distance));
            check(predicted.windows().front().box.contains(live), "prediction preserves coverage before publication");
            predicted.update({live, other}, true, visits, cells, true,
                             {{axes * (radius * (i <= 16 ? 0.4 : -0.4)), {}}, 0});
            check(predicted.layout().at(keyAt(live, shift)) == 0, "prediction and reversal retain the fine field");
        }
    }
    for (double density : voxelDensities) {
        const int shift = voxelDensityShift(density);
        const Key key = keyAt(first[0], shift);
        const Box box = bounds(key);
        check(box.contains(first[0]) && box.hi.x - box.lo.x == chunkSize * density,
              "density scales chunk coordinates without scaling the planet");
        World scaled(planet, Method::Grid, false, density);
        scaled.update(first, true);
        check(scaled.voxelDensity() == density && scaled.chunks.at(key)->lod == 0 &&
              scaled.chunks.at(key)->spacing == density, "all five density levels produce the requested voxel spacing");
        double volume = 0;
        for (const auto& item : scaled.chunks) {
            check(item.first.densityShift == shift, "published field uses one coherent density");
            volume += std::ldexp(density * density * density, 3 * item.first.level);
        }
        check(volume == std::ldexp(8.0, 3 * rootLevel), "density settings preserve full planetary coverage");
        const Vec up = unit(first[0]);
        const auto ray = scaled.physics.ray(first[0] + up * 500, first[0] - up * 500);
        check(ray.state == Hit::State::Contact && std::abs(ray.fraction - 0.5) < 0.02,
              "density-aware field rays hit the local surface");
        const Vec opposite = first[0] * -1, away = unit(opposite);
        check(scaled.physics.ray(opposite + away * 100000, opposite - away * 100000).state == Hit::State::Contact,
              "density settings preserve distant hemisphere queries");
        if (density == 1) verifyDensitySwitch(scaled, first, true, first[0]);
    }

    // Global LOD must retain real field values and meshes away from every invoker.
    for (Method method : {Method::Grid, Method::Dag, Method::Vdb, Method::Brick, Method::Mesh}) {
        World globe(planet, method, false);
        globe.update(first, true);
        for (int i = 0; i < 32; ++i) {
            const double z = -0.97 + 1.94 * i / 31;
            const double angle = i * 2.399963229728653;
            const Vec up{std::sqrt(1 - z * z) * std::cos(angle), std::sqrt(1 - z * z) * std::sin(angle), z};
            const Vec center = planet.surface(up);
            const auto ray = globe.physics.ray(center + up * 100000, center - up * 100000);
            check(ray.state == Hit::State::Contact && ray.fraction > 0.4 && ray.fraction < 0.6,
                  "global voxel/mesh ray hits distant terrain across all hemispheres");
        }
        if (method != Method::Mesh)
            check(globe.physics.ray({}, {planetRadius + 100000,0,0}).initial, "constant interior leaves preserve solid queries");
        if (method == Method::Grid) {
            int interfaces = 0;
            Layout layout;
            for (const auto& c : globe.chunks) layout.emplace(c.first, c.second->lod);
            for (const auto& item : globe.chunks) {
                const Chunk& fine = *item.second;
                if (fine.meshEmpty()) continue;
                for (Key key : intersectingLeaves(layout, fine.box.expanded(splat(1e-4)))) {
                    const Chunk& coarse = *globe.chunks.at(key);
                    if (coarse.lod <= fine.lod || coarse.meshEmpty()) continue;
                    for (int axis = 0; axis < 3; ++axis) {
                        if (std::abs(fine.box.hi[axis] - coarse.box.lo[axis]) > 1e-5 &&
                            std::abs(fine.box.lo[axis] - coarse.box.hi[axis]) > 1e-5) continue;
                        const Vec lo = max(fine.box.lo, coarse.box.lo), hi = min(fine.box.hi, coarse.box.hi);
                        const int u = (axis + 1) % 3, v = (axis + 2) % 3;
                        if (hi[u] - lo[u] < 1e-4 || hi[v] - lo[v] < 1e-4) continue;
                        for (double a : {0.25,0.75}) for (double b : {0.25,0.75}) {
                            Vec p = lo; p[u] += (hi[u] - lo[u]) * a; p[v] += (hi[v] - lo[v]) * b;
                            const double x = fine.cellAt(p).value(p), y = coarse.cellAt(p).value(p);
                            check(std::abs(x - y) < coarse.spacing * 2e-6 + 0.001,
                                  "different-sized LOD leaves share a continuous boundary field");
                        }
                        ++interfaces;
                    }
                }
            }
            check(interfaces > 50, "global test exercises many multiscale boundaries");
            const Vec opposite = first[0] * -1;
            globe.setLod0Cells(256);
            check(globe.requestUpdate({}, true, opposite), "global camera teleport starts a background build");
            check(globe.lod0Cells() == defaultLod0Cells, "pending LOD range keeps the previous terrain active");
            const Vec oldUp = unit(first[0]);
            check(globe.physics.ray(first[0] + oldUp * 100000, first[0] - oldUp * 100000).state == Hit::State::Contact,
                  "old global coverage remains queryable while new LOD leaves are built");
            waitForPublication(globe);
            check(globe.chunks.at(keyAt(opposite))->lod == 0, "camera refines the opposite hemisphere");
            check(globe.lod0Cells() == 256 && globe.hasFinestLod(opposite), "LOD range publishes with its refined chunks");
            const auto prior = leafAt(layout, first[0]);
            check(prior.has_value(), "previous invoker was covered");
            const Vec up = unit(first[0]);
            check(globe.physics.ray(first[0] + up * 100000, first[0] - up * 100000).state == Hit::State::Contact,
                  "moving away coarsens terrain without removing global coverage");
        }
    }

    std::cout << "Global terrain self-tests passed.\n";
}

void verifyInvokerNavigation() {
    constexpr double pi = 3.14159265358979323846;
    std::array<int, 8> octants{};
    std::set<std::tuple<int, int, int>> directions;
    Vec mean{};
    for (int i = 0; i < 10000; ++i) {
        const Vec direction = initialInvokerDirection(std::size_t(i), 42);
        check(std::abs(length(direction) - 1) < 1e-12, "Invoker seeds are on the reference sphere");
        ++octants[(direction.x > 0 ? 1 : 0) | (direction.y > 0 ? 2 : 0) | (direction.z > 0 ? 4 : 0)];
        directions.emplace(int(direction.x * 1e8), int(direction.y * 1e8), int(direction.z * 1e8));
        mean = mean + direction;
    }
    check(directions.size() == 10000 && length(mean) < 1e-9 &&
          *std::min_element(octants.begin(), octants.end()) > 1000,
          "10000 unique Invoker seeds cover every planetary octant without repeated crater centers");
    check(length(initialInvokerDirection(0, 42) - initialInvokerDirection(0, 43)) > 0.1,
          "Invoker distribution is deterministic and varies with the world seed");
    {
        Chunks terrain;
        InvokerGround ground;
        Vec point = unit(Vec{4, 4, planetRadius}) * planetRadius;
        const Vec seed = point;
        check(!groundInvoker(point, terrain, elevationRange(TerrainPreset::Mars), ground) && length(point - seed) == 0,
              "grounding waits for published geometry without moving a pending Invoker into the core");
        const double height = planetRadius + 500;
        const Key key = keyAt({1, 1, height});
        auto chunk = std::make_unique<Chunk>();
        chunk->key = key;
        chunk->box = bounds(key);
        chunk->revision = 1;
        chunk->mesh = {{{Vec{0,0,height}, Vec{16,0,height}, Vec{16,16,height}}},
                       {{Vec{0,0,height}, Vec{16,16,height}, Vec{0,16,height}}}};
        terrain.emplace(key, std::move(chunk));
        check(groundInvoker(point, terrain, elevationRange(TerrainPreset::Mars), ground) &&
              std::abs(point.z - height - invokerGroundClearance) < 1e-6,
              "published mesh height replaces the reference radius and keeps the marker above the visible surface");
        const Vec before = point;
        for (auto& triangle : terrain.at(key)->mesh) for (auto& vertex : triangle.vertices) vertex.z += 2;
        ++terrain.at(key)->revision;
        check(groundInvoker(point, terrain, elevationRange(TerrainPreset::Mars), ground) &&
              std::abs(point.z - before.z - 2) < 1e-6,
              "replacing a chunk invalidates the cached supporting triangle and updates ground height");
        point = unit(Vec{20,20,planetRadius}) * planetRadius;
        check(!groundInvoker(point, terrain, elevationRange(TerrainPreset::Mars), ground) && !ground.ready,
              "moving beyond a supporting triangle never reuses a stale ground height");
    }
    const Vec origin = unit(Vec{0.21, -0.48, 0.85});
    InvokerSettings settings;
    settings.patrolRadius = 40;
    settings.cruiseSpeed = 2;
    check(validInvokerSettings(settings), "default Invoker settings are valid");
    auto maximum = settings;
    maximum.count = 10000;
    check(validInvokerSettings(maximum) && parseInvokerCount(std::string("10000")) == 10000 &&
          parseInvokerCount(std::wstring(L"17")) == 17 && parseInvokerCount(std::wstring(L"1")) == 1,
          "manual Invoker count accepts the full 1..10000 range in both CLI and dialog text");
    for (const auto* text : {"", "0", "-1", "1.5", "1e4", "10001", "999999999999999999999", "ten"}) {
        bool rejected = false;
        try { parseInvokerCount(std::string(text)); } catch (const std::invalid_argument&) { rejected = true; }
        check(rejected, "manual Invoker count rejects nonintegers and overflowing values");
    }
    for (int field = 0; field < 7; ++field) {
        auto invalid = settings;
        if (field == 0) invalid.count = 0;
        if (field == 1) invalid.count = maxInvokerCount + 1;
        if (field == 2) invalid.mode = InvokerCruiseMode(7);
        if (field == 3) invalid.patrolRadius = 0;
        if (field == 4) invalid.cruiseSpeed = std::numeric_limits<double>::quiet_NaN();
        if (field == 5) invalid.returnSpeed = -1;
        if (field == 6) invalid.controlSpeed = std::numeric_limits<double>::infinity();
        check(!validInvokerSettings(invalid), "Invoker settings reject invalid counts, modes, sizes and speeds");
    }
    const auto arc = [](Vec a, Vec b) {
        return planetRadius * std::atan2(length(cross(unit(a), unit(b))), dot(unit(a), unit(b)));
    };
    InvokerRoute area;
    area.reset(origin * planetRadius, 0);
    double farthest = 0;
    for (int i = 0; i < 1200; ++i) {
        const Vec before = area.direction(settings);
        area.advance(0.25, settings);
        const Vec after = area.direction(settings);
        farthest = std::max(farthest, arc(origin, after));
        check(arc(origin, after) <= settings.patrolRadius + 1e-6 &&
              arc(before, after) <= settings.cruiseSpeed * 0.25 + 1e-6,
              "area patrol stays within its radius and configured speed across turnarounds");
    }
    check(farthest > 39.9, "area patrol actually visits the edge of its range");
    settings.mode = InvokerCruiseMode::GreatCircle;
    InvokerRoute circle;
    circle.reset(origin * planetRadius, 1);
    const Vec heading = circle.heading(settings), normal = unit(cross(origin, heading));
    const double quarterTime = pi * planetRadius / (2 * settings.cruiseSpeed);
    circle.advance(quarterTime, settings);
    check(length(circle.direction(settings) - heading) < 1e-12,
          "great-circle cruise reaches a quarter-turn along its initial heading");
    circle.advance(quarterTime, settings);
    check(length(circle.direction(settings) + origin) < 1e-12,
          "great-circle cruise reaches the opposite hemisphere");
    circle.advance(2 * quarterTime, settings);
    check(length(circle.direction(settings) - origin) < 1e-12,
          "great-circle cruise wraps a full orbit without accumulated drift");
    for (int i = 0; i < 600; ++i) {
        circle.advance(12345, settings);
        check(std::abs(dot(normal, circle.direction(settings))) < 1e-12,
              "great-circle cruise remains in one plane across longitude and hemisphere boundaries");
    }
    const Vec held = circle.direction(settings);
    settings.cruiseSpeed = 0;
    circle.advance(100, settings);
    check(length(circle.direction(settings) - held) == 0, "zero cruise speed pauses the route");
    circle.reset(held * planetRadius, 1, circle.heading(settings));
    check(length(circle.direction(settings) - held) < 1e-12, "route rebasing preserves its current position");
    for (auto preset : terrainPresets) {
        const Planet planet(42, preset);
        const Vec start = planet.surface(origin);
        const Vec target = planet.surface(unit(origin + heading * (30 / planetRadius)));
        const auto paused = advanceInvokerOnSurface(planet, start, target, 0);
        check(length(paused.position - start) == 0 && !paused.arrived, "zero return speed preserves position");
        const auto step = advanceInvokerOnSurface(planet, start, target, 0.05);
        check(!step.arrived && arc(start, step.position) < 0.051 && std::abs(planet.sdf(step.position)) < 1e-6,
              "returning advances a bounded step and follows the selected terrain");
        const auto arrival = advanceInvokerOnSurface(planet, step.position, target, 40);
        check(arrival.arrived && length(arrival.position - target) == 0, "returning finishes exactly at its frozen route point");
    }
    check(adjustedInvokerControlSpeed(1000, true) == 1000 && adjustedInvokerControlSpeed(0.1, false) == 0.1 &&
          std::abs(adjustedInvokerControlSpeed(adjustedInvokerControlSpeed(4.5, true), false) - 4.5) < 1e-12,
          "Numpad speed changes are reversible and clamp at the supported bounds");
    std::cout << "Invoker navigation: bounded area patrol, great circles, surface return and speed controls passed.\n";
}

// Standalone sweep benchmark entry (--sweep-test), a sibling of --self-test.
// It reuses the streaming benchmark's own knobs (seed, terrain, voxel spacing,
// LOD0 range, Morton order, global clipmaps, invokers, frames, warmup, streaming
// interval): the invokers walk their replay path, the clipmaps refresh on the
// same schedule as run(), and every frame issues casts around where the invokers
// are at that moment. Only the speed ratio, the state mismatches and the
// unresolved count are reported; none of the invariance checks selfTest runs.
void sweepTest(const Options& opts, bool stress, int backend, const fs::path& outputDir) {
    SweepRunSettings settings;
    settings.seed = opts.seed;
    settings.terrain = opts.terrain;
    settings.density = opts.voxelDensity;
    settings.lod0Cells = opts.lod0Cells;
    settings.morton = opts.morton;
    settings.global = opts.global;
    settings.invokers = opts.invokers;
    settings.shapesPerInvoker = opts.shapesPerInvoker;
    settings.frames = opts.frames;
    settings.warmup = opts.warmup;
    settings.streamEvery = opts.streamEvery;

    const auto placement = stress ? SweepPlacement::CapsuleStress : SweepPlacement::Standard;
    fs::create_directories(outputDir);
    const std::string prefix = stress ? "sweep-stress-" : "sweep-test-";
    std::cout << "Sweep backends against mesh (LOD0 spacing " << opts.voxelDensity << " m"
              << (stress ? ", capsule stress scenarios" : "") << ", " << opts.invokers
              << " invokers orbiting at 1.5 m/frame, " << opts.frames << " frames, terrain refreshed every "
              << opts.streamEvery << " frames):\n";
    // A single requested backend runs alone through measureSweep: one world is built,
    // no mesh reference and no pairing, so only that scheme's sweeps are timed.
    if (backend >= 0 && backend < 7) {
        const auto profile = measureSweep(settings, static_cast<Method>(backend), true, placement);
        printSweepProfile(profile, std::cout);
        const fs::path csvPath = outputDir / (prefix + std::string(name(profile.backend)) + ".csv");
        std::ofstream csv(csvPath, std::ios::trunc);
        if (!csv) throw std::runtime_error("Unable to write sweep CSV: " + csvPath.string());
        writeSweepCsv(profile, csv);
        std::cout << "CSV: " << csvPath.string() << '\n';
        std::cout.flush();
        std::cout << "Sweep measurement finished.\n";
        return;
    }
    for (Method method : {Method::Grid, Method::Dag, Method::Vdb, Method::Brick, Method::Quant, Method::TileQuant}) {
        const auto comparison = compareSweepToMesh(settings, method, true, placement);
        printSweepComparison(comparison, std::cout);
        const fs::path csvPath = outputDir / (prefix + std::string(name(method)) + ".csv");
        std::ofstream csv(csvPath, std::ios::trunc);
        if (!csv) throw std::runtime_error("Unable to write sweep CSV: " + csvPath.string());
        writeSweepCsv(comparison, csv);
        std::cout << "CSV: " << csvPath.string() << '\n';
        std::cout.flush();
    }
    std::cout << "Sweep comparison finished.\n";
}

// Memory benchmark entry (--memory-test), a sibling of --sweep-test.
//
// One backend, one invoker count: build the clipmap once from a fresh planet and
// report what the terrain occupies. Two independent quantities, selected with
// --memory-kind:
//   voxel  the sample storage only: sum of every chunk's field->bytes(), plus the
//          world-wide Quant/TileQuant palette exactly once. No colliders, no
//          meshes, no chunk table. This is the number that compares backends.
//   mesh   the Marching Cubes output only: sum of every chunk's meshMemoryBytes()
//          (indexed vertices + indices), with triangle and vertex counts so the
//          bytes per triangle can be checked. Backend independent by
//          construction, so a mesh run only needs one backend.
// What the OS says the process holds, next to what the terrain accounts for. The
// gap is transient build memory (per-chunk float volumes, Marching Cubes scratch,
// worker threads) plus allocator retention, and it is the number a task manager
// shows, so both belong in the report.
struct ProcessMemory { std::size_t workingSet{}, peakWorkingSet{}, privateBytes{}; };

ProcessMemory processMemory() {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS_EX counters{};
    if (K32GetProcessMemoryInfo(GetCurrentProcess(),
                                reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&counters), sizeof(counters)))
        return {std::size_t(counters.WorkingSetSize), std::size_t(counters.PeakWorkingSetSize),
                std::size_t(counters.PrivateUsage)};
#endif
    return {};
}

struct MemoryRow {
    Method method{};
    int invokers{};
    std::size_t chunks{}, lod0Chunks{};
    std::size_t chunkFieldBytes{}, sharedFieldBytes{};
    std::size_t meshBytes{}, triangles{}, vertices{};
    std::size_t sharedBricks{}, sharedReferences{};
    double buildMs{};
    ProcessMemory process;

    std::size_t voxelBytes() const { return chunkFieldBytes + sharedFieldBytes; }
};

MemoryRow measureMemory(const Options& opts, Method method, int invokers) {
    Planet planet(opts.seed, opts.terrain);
    World world(planet, method, opts.morton, opts.voxelDensity);
    world.setLod0Cells(opts.lod0Cells);
    const auto sources = invokerPositions(planet, invokers, 0);
    const Vec camera = replayCamera(sources.front(), 0);

    MemoryRow row;
    row.method = method;
    row.invokers = invokers;
    const auto timer = Clock::now();
    world.update(sources, opts.global, camera);
    row.buildMs = milliseconds(timer);

    for (const auto& entry : world.chunks) {
        const Chunk& chunk = *entry.second;
        if (chunk.field) row.chunkFieldBytes += chunk.field->bytes();
        row.meshBytes += chunk.meshMemoryBytes();
        row.triangles += chunk.triangleCount();
        row.vertices += chunk.meshVertices.empty() ? chunk.triangleCount() * 3 : chunk.meshVertices.size();
        if (chunk.lod == 0) ++row.lod0Chunks;
    }
    row.chunks = world.chunks.size();
    row.sharedFieldBytes = world.sharedFieldBytes();
    row.sharedBricks = world.sharedFieldBricks();
    row.sharedReferences = world.sharedFieldReferences();
    row.process = processMemory();
    return row;
}

void memoryTest(const Options& opts, const fs::path& outputDir, int kind) {
    // One invoker count for every requested backend: --memory-invokers, else
    // --invokers, else the count the benchmark scenes use.
    const int invokers = opts.memoryInvokers > 0
        ? opts.memoryInvokers
        : (opts.invokersGiven ? opts.invokers : 32);
    const bool wantVoxel = kind != 1, wantMesh = kind != 0;

    fs::create_directories(outputDir);
    const fs::path csvPath = outputDir / "memory-test.csv";
    std::ofstream csv(csvPath, std::ios::trunc);
    if (!csv) throw std::runtime_error("Unable to write memory CSV: " + csvPath.string());
    csv << "scheme,invokers,terrain,seed,global,voxel_density,lod0_cells,chunks,lod0_chunks,"
           "voxel_chunk_bytes,voxel_shared_bytes,voxel_bytes,voxel_bytes_per_chunk,"
           "shared_bricks,shared_references,"
           "mesh_bytes,triangles,vertices,mesh_bytes_per_triangle,build_ms,"
           "process_working_set_bytes,process_peak_working_set_bytes,process_private_bytes\n";

    std::cout << "Memory per backend (terrain " << name(opts.terrain) << ", LOD0 spacing " << opts.voxelDensity
              << " m, range " << opts.lod0Cells << " cells/edge, " << invokers << " invokers, seed " << opts.seed
              << (opts.global ? ", global clipmaps" : "") << ", measuring "
              << (wantVoxel && wantMesh ? "voxel + mesh" : wantVoxel ? "voxel only" : "mesh only") << "):\n";
    std::cout << std::left << std::setw(10) << "scheme" << std::right << std::setw(9) << "invokers"
              << std::setw(8) << "chunks" << std::setw(6) << "lod0";
    if (wantVoxel) std::cout << std::setw(11) << "voxel_MiB" << std::setw(12) << "chunk_MiB" << std::setw(10) << "shared";
    if (wantMesh) std::cout << std::setw(11) << "mesh_MiB" << std::setw(11) << "triangles" << std::setw(10) << "B/tri";
    std::cout << std::setw(10) << "build_ms" << '\n';

    for (Method method : opts.methods) {
        const MemoryRow row = measureMemory(opts, method, invokers);
        const double voxelMib = double(row.voxelBytes()) / 1048576.0;
        const double meshMib = double(row.meshBytes) / 1048576.0;
        const double perChunk = row.chunks ? double(row.voxelBytes()) / 1024.0 / double(row.chunks) : 0.0;
        const double perTriangle = row.triangles ? double(row.meshBytes) / double(row.triangles) : 0.0;

        csv << name(method) << ',' << invokers << ',' << name(opts.terrain) << ',' << opts.seed << ','
            << (opts.global ? 1 : 0) << ',' << opts.voxelDensity << ',' << opts.lod0Cells << ','
            << row.chunks << ',' << row.lod0Chunks << ','
            << row.chunkFieldBytes << ',' << row.sharedFieldBytes << ',' << row.voxelBytes() << ',' << perChunk << ','
            << row.sharedBricks << ',' << row.sharedReferences << ','
            << row.meshBytes << ',' << row.triangles << ',' << row.vertices << ',' << perTriangle << ','
            << row.buildMs << ',' << row.process.workingSet << ',' << row.process.peakWorkingSet << ','
            << row.process.privateBytes << '\n';

        std::cout << std::left << std::setw(10) << name(method) << std::right << std::setw(9) << invokers
                  << std::setw(8) << row.chunks << std::setw(6) << row.lod0Chunks << std::fixed;
        if (wantVoxel) {
            std::cout << std::setw(11) << std::setprecision(2) << voxelMib
                      << std::setw(12) << double(row.chunkFieldBytes) / 1048576.0
                      << std::setw(10) << double(row.sharedFieldBytes) / 1048576.0;
        }
        if (wantMesh) {
            std::cout << std::setw(11) << std::setprecision(2) << meshMib << std::setw(11) << row.triangles
                      << std::setw(10) << std::setprecision(1) << perTriangle;
        }
        std::cout << std::setw(10) << std::setprecision(1) << row.buildMs << '\n';
        if (wantVoxel && row.sharedReferences > 0)
            std::cout << "           shared palette: " << row.sharedBricks << " bricks from "
                      << row.sharedReferences << " build references, "
                      << std::setprecision(2) << double(row.sharedReferences) / double(std::max<std::size_t>(1, row.sharedBricks))
                      << "x reuse\n";
        std::cout << "           process working set " << std::setprecision(1)
                  << double(row.process.workingSet) / 1048576.0 << " MiB (peak "
                  << double(row.process.peakWorkingSet) / 1048576.0 << " MiB, private "
                  << double(row.process.privateBytes) / 1048576.0 << " MiB); terrain accounts for "
                  << std::setprecision(2) << double(row.voxelBytes() + row.meshBytes) / 1048576.0 << " MiB\n";
        std::cout.flush();
    }
    csv.close();
    std::cout << "voxel = chunk field bytes + palette once.  mesh = indexed Marching Cubes output, backend independent.\n"
              << "CSV: " << csvPath.string() << '\n' << "Memory measurement finished.\n";
}

// Brick storage must agree with the dense grid on everything a query can see:
// the sign of every sample, and the exact corner values of every cell that
// carries a zero crossing. Far samples only keep their sign and their band
// bound, which is what meshing, ray stepping and contact tests consume.
void verifyBrickStorage() {
    constexpr int side = 33;
    std::vector<float> values(std::size_t(side) * side * side);
    for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const double sx = x - 16.0, sy = y - 16.0, sz = z - 16.0;
        values[(std::size_t(z) * side + y) * side + x] =
            float(sz * 0.55 + 0.7 * std::sin(sx * 0.21) * std::cos(sy * 0.17) + 0.2 * std::sin(sy + sz * 0.3));
    }
    const auto dense = makeStorage(Method::Grid, side, values, false, 1.0, {});
    const auto brick = makeStorage(Method::Brick, side, values, false, 1.0, {});
    std::cout << "brick storage " << brick->bytes() << " bytes vs dense " << dense->bytes() << " bytes\n";
    check(brick->bytes() < dense->bytes(), "brick storage is smaller than the dense grid");
    std::size_t signMismatches = 0, exactMismatches = 0, crossingCells = 0, crossingMismatches = 0;
    for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const float a = dense->get(x, y, z), b = brick->get(x, y, z);
        if ((a < 0 && b > 0) || (a > 0 && b < 0)) ++signMismatches;
        if (std::abs(a) <= 2.0f && a != b) ++exactMismatches;  // inside the band nothing may change
    }
    for (int z = 0; z + 1 < side; ++z) for (int y = 0; y + 1 < side; ++y) for (int x = 0; x + 1 < side; ++x) {
        const auto a = dense->corners({x, y, z}), b = brick->corners({x, y, z});
        const auto range = std::minmax_element(a.begin(), a.end());
        if (*range.first > 0 || *range.second < 0) continue;
        ++crossingCells;
        for (int i = 0; i < 8; ++i) if (a[i] != b[i]) { ++crossingMismatches; break; }
    }
    check(signMismatches == 0, "brick storage preserves every sample sign");
    check(exactMismatches == 0, "brick storage keeps in-band samples exact");
    check(crossingCells > 100 && crossingMismatches == 0,
          "brick storage is bit-exact on cells that carry the surface");
}

// The content-addressed DAG backend trades exact floats for a narrow band of
// int16 magnitudes plus sign tags, so everything a query can observe has to
// survive: every sample keeps its sign, in-band samples stay within one
// quantization step, corner reads agree with point reads, and cells that carry
// the surface stay inside that step so Marching Cubes keeps its crossings.
// Far samples only keep their sign, exactly like the Brick backend.
void verifyQuantStorage() {
    constexpr int side = 33;
    std::vector<float> values(std::size_t(side) * side * side);
    for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const double sx = x - 16.0, sy = y - 16.0, sz = z - 16.0;
        values[(std::size_t(z) * side + y) * side + x] =
            float(sz * 0.55 + 0.7 * std::sin(sx * 0.21) * std::cos(sy * 0.17) + 0.2 * std::sin(sy + sz * 0.3));
    }
    const auto dense = makeStorage(Method::Grid, side, values, false, 1.0, {});
    const auto dag = makeStorage(Method::Quant, side, values, false, 1.0, {});
    std::cout << "quant storage " << dag->bytes() << " bytes vs dense " << dense->bytes() << " bytes\n";
    check(dag->bytes() < dense->bytes(), "quant storage is smaller than the dense grid");
    // One palette serves every chunk. Two identical chunks must land on the
    // same slots, and a chunk built earlier must keep answering through its own
    // captured palette View while the palette grows underneath it: that is the
    // contract fieldRay/fieldSweep and the raycast path rely on, because they
    // read the payload of an already-published chunk while background builds
    // keep appending bricks.
    auto palette = std::make_shared<QuantPalette>();
    auto sharedFirst = makeStorage(Method::Quant, side, values, false, 1.0, {}, palette);
    const auto paletteBytesAfterFirst = palette->bytes();
    const auto slotCountAfterFirst = palette->blockCount();
    const auto viewBeforeGrowth = palette->view();
    const auto indexOf = [side](int x, int y, int z) {
        return std::size_t((std::size_t(z) * side + y) * side + x);
    };
    std::vector<float> snapshot(values.size(), 0.0f);
    for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        snapshot[indexOf(x, y, z)] = sharedFirst->get(x, y, z);
    }
    auto sharedSecond = makeStorage(Method::Quant, side, values, false, 1.0, {}, palette);
    check(sharedFirst && sharedSecond, "shared Quant chunks are constructed");
    check(palette->blockCount() == slotCountAfterFirst && slotCountAfterFirst != 0,
          "identical Quant chunks add no duplicate palette slots");
    check(palette->bytes() == paletteBytesAfterFirst,
          "identical Quant chunks reuse shared palette payloads");
    check(palette->dedupHits() >= slotCountAfterFirst,
          "the palette resolves repeated bricks to existing slots");
    check(slotCountAfterFirst != 0 && viewBeforeGrowth.block(0) == palette->view().block(0),
          "palette slots keep their address while the palette grows");
    {
        // Push the palette past its first slab with unrelated content; the
        // resident chunk must not drift.
        std::vector<float> other(values.size());
        for (std::size_t i = 0; i < values.size(); ++i) {
            other[i] = values[i] * 0.37f + 0.11f * float(i % 13) - 0.9f;
        }
        for (int i = 0; i < 48; ++i) {
            for (std::size_t j = 0; j < other.size(); ++j) other[j] += 1e-3f;
            makeStorage(Method::Quant, side, other, false, 1.0, {}, palette);
        }
    }
    check(palette->blockCount() > slotCountAfterFirst, "the palette accepts unrelated bricks");
    {
        std::size_t drift = 0, cornerDrift = 0;
        for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
            if (sharedFirst->get(x, y, z) != snapshot[indexOf(x, y, z)]) ++drift;
        }
        for (int z = 0; z + 1 < side; ++z) for (int y = 0; y + 1 < side; ++y) for (int x = 0; x + 1 < side; ++x) {
            const auto corners = sharedFirst->corners({x, y, z});
            for (int i = 0; i < 8; ++i) {
                if (corners[i] != snapshot[indexOf(x + (i & 1), y + ((i >> 1) & 1), z + (i >> 2))]) ++cornerDrift;
            }
        }
        check(drift == 0, "resident Quant samples survive palette growth");
        check(cornerDrift == 0, "resident Quant corner reads survive palette growth");
    }
    // Unit spacing puts the band at 2 m, so one int16 step is 2 / 32767.
    constexpr double step = 2.0 / 32767.0;
    std::size_t signMismatches = 0, pointMismatches = 0, surfaceMismatches = 0, crossingCells = 0;
    double worst = 0;
    for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const float a = dense->get(x, y, z), b = dag->get(x, y, z);
        if ((a < 0 && b >= 0) || (a > 0 && b <= 0)) ++signMismatches;
        if (std::abs(a) <= 2.0f) worst = std::max(worst, double(std::abs(a - b)));
    }
    for (int z = 0; z + 1 < side; ++z) for (int y = 0; y + 1 < side; ++y) for (int x = 0; x + 1 < side; ++x) {
        const auto a = dense->corners({x, y, z}), b = dag->corners({x, y, z});
        // The block-local fast path must return exactly what point reads return.
        for (int i = 0; i < 8; ++i) {
            const float point = dag->get(x + (i & 1), y + ((i >> 1) & 1), z + (i >> 2));
            if (b[i] != point) ++pointMismatches;
        }
        const auto range = std::minmax_element(a.begin(), a.end());
        if (*range.first > 0 || *range.second < 0) continue;
        ++crossingCells;
        for (int i = 0; i < 8; ++i) if (std::abs(a[i] - b[i]) > step) { ++surfaceMismatches; break; }
    }
    check(signMismatches == 0, "quant storage preserves every sample sign");
    check(worst <= step, "quant storage keeps in-band samples within one quantization step");
    check(pointMismatches == 0, "quant storage corner reads match point reads");
    check(crossingCells > 100 && surfaceMismatches == 0,
          "quant storage keeps surface cells inside one quantization step");
}
// TileQuant keeps the same band and quantization as Quant; only the interning
// unit changes from one 8^3 brick to a 2^3 tile plus inline uniform folding. So
// every query-visible guarantee of Quant must still hold, and repeated chunks
// must resolve to existing tile slots instead of growing the palette.
void verifyTileQuantStorage() {
    constexpr int side = 33;
    std::vector<float> values(std::size_t(side) * side * side);
    for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const double sx = x - 16.0, sy = y - 16.0, sz = z - 16.0;
        values[(std::size_t(z) * side + y) * side + x] =
            float(sz * 0.55 + 0.7 * std::sin(sx * 0.21) * std::cos(sy * 0.17) + 0.2 * std::sin(sy + sz * 0.3));
    }
    const auto dense = makeStorage(Method::Grid, side, values, false, 1.0, {});
    auto tiles = std::make_shared<TilePalette>();
    const auto dag = makeStorage(Method::TileQuant, side, values, false, 1.0, {}, {}, tiles);
    const auto quant = makeStorage(Method::Quant, side, values, false, 1.0, {});
    const std::size_t tilequantBytes = dag->bytes() + tiles->bytes();
    std::cout << "tilequant storage " << tilequantBytes << " bytes (" << dag->bytes() << " chunk + "
              << tiles->bytes() << " shared) vs quant " << quant->bytes()
              << " bytes vs dense " << dense->bytes() << " bytes, " << tiles->blockCount()
              << " unique tiles for " << tiles->blockCount() + tiles->dedupHits() << " tile references\n";
    check(tilequantBytes < dense->bytes(), "tilequant storage is smaller than the dense grid");
    const auto slotCount = tiles->blockCount();
    const auto paletteBytes = tiles->bytes();
    const auto second = makeStorage(Method::TileQuant, side, values, false, 1.0, {}, {}, tiles);
    check(second && tiles->blockCount() == slotCount, "identical tilequant chunks add no duplicate tile slots");
    check(tiles->bytes() == paletteBytes, "identical tilequant chunks reuse shared tile payloads");
    // Brick tables live in the chunk here; there is no shared pattern level.
    // Unit spacing puts the band at 2 m, so one int16 step is 2 / 32767.
    constexpr double step = 2.0 / 32767.0;
    std::size_t signMismatches = 0, pointMismatches = 0, surfaceMismatches = 0, crossingCells = 0;
    double worst = 0;
    for (int z = 0; z < side; ++z) for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const float a = dense->get(x, y, z), b = dag->get(x, y, z);
        if ((a < 0 && b >= 0) || (a > 0 && b <= 0)) ++signMismatches;
        if (std::abs(a) <= 2.0f) worst = std::max(worst, double(std::abs(a - b)));
    }
    for (int z = 0; z + 1 < side; ++z) for (int y = 0; y + 1 < side; ++y) for (int x = 0; x + 1 < side; ++x) {
        const auto a = dense->corners({x, y, z}), b = dag->corners({x, y, z});
        // Corner reads must agree with point reads even when a cell straddles
        // four tiles or the brick boundary.
        for (int i = 0; i < 8; ++i) {
            const float point = dag->get(x + (i & 1), y + ((i >> 1) & 1), z + (i >> 2));
            if (b[i] != point) ++pointMismatches;
        }
        const auto range = std::minmax_element(a.begin(), a.end());
        if (*range.first > 0 || *range.second < 0) continue;
        ++crossingCells;
        for (int i = 0; i < 8; ++i) if (std::abs(a[i] - b[i]) > step) { ++surfaceMismatches; break; }
    }
    check(signMismatches == 0, "tilequant storage preserves every sample sign");
    check(worst <= step, "tilequant storage keeps in-band samples within one quantization step");
    check(pointMismatches == 0, "tilequant corner reads match point reads");
    check(crossingCells > 100 && surfaceMismatches == 0,
          "tilequant storage keeps surface cells inside one quantization step");
}

// Stage 1: the analytic edit layer has to change the surface only inside a
// brush, survive undo/redo bit for bit, and let World rebuild just the leaves
// the brush touches without inheriting their old samples.
// Stage 3: the page file has to be the authority, not a cache. These checks
// carve into a volume, throw the brush stack away, reload the file in a fresh
// planet and require the hole to still be there; the analytic field it was
// carved from no longer knows about it.
void verifyVoxelVolume() {
    std::cout << "Testing voxel volume" << std::endl;
    const fs::path file = fs::temp_directory_path() / "voxelworld-stage3.vxvl";
    std::error_code ignored;
    fs::remove(file, ignored);

    constexpr double step = 4.0;   // 128 m pages: a 24 m brush stays inside one or two
    auto volume = std::make_shared<VoxelVolume>(step, file.string());
    Planet planet(42);
    planet.attachVolume(volume);
    const Vec up = unit(invokerPositions(planet, 1, 0).front());
    const Vec ground = planet.surface(up);
    planet.carve(ground, 24.0);
    check(volume->pageCount() > 0, "a brush rasterises at least one page");
    const auto carved = volume->stats();
    check(carved.samples > 0 && carved.residentBytes > 0, "the rasteriser fills corners and reports residency");

    // Builds sample planet.field(), so proving field() reads the lattice is the
    // same as proving a chunk build does.
    check(volume->covers(ground), "the carved point is covered by a page");
    check(volume->touches(EditBrush::sphere(ground, 20.0).bounds()), "the brush box touches the page table");

    float stored = 0;
    const bool sampled = volume->sample(ground, stored);
    // Values saturate at the page band, exactly like the Brick/Quant storages:
    // the sign and the surface-crossing accuracy survive, the magnitude does not.
    const float band = float(volume->band());
    check(sampled && stored > 0.9f * band, "the lattice holds air at the brush centre");
    planet.undoEdit();
    float restored = 0;
    // Undo restores the empty page table, so nothing covers the point any more
    // and builds fall back to the analytic field.
    check(volume->pageCount() == 0 && !volume->sample(ground, restored),
          "undo drops the pages the brush created");
    planet.redoEdit();
    check(volume->sample(ground, stored) && stored > 0.9f * band, "redo restores the carved lattice exactly");

    // Persist, then rebuild the same field from a planet that never saw a brush.
    volume->flush();
    check(fs::exists(file) && fs::file_size(file) > 0, "flush writes the page file");
    auto reloaded = std::make_shared<VoxelVolume>(step, file.string());
    reloaded->load();
    Planet fresh(42);
    fresh.attachVolume(reloaded);
    check(fresh.editCount() == 0, "the reloaded planet has no brush stack");
    check(std::abs(fresh.sdf(ground)) < 1.0f, "the analytic field alone has no hole at the surface");
    check(fresh.sdf(ground - up * 10.0) < -9.0f, "the analytic field is still solid ten metres down");
    float fromFile = 0;
    check(reloaded->sample(ground, fromFile) && fromFile > 0.9f * band,
          "the page file remembers the carve without any brush");
    check(fresh.field(ground) > 0.9f * band, "chunk builds sample the page file, not the analytic field");
    // ~3.2 km above the ground: no page reaches that far, so the build must
    // read the analytic field, which the brush leaves untouched up there.
    const Vec farAway = ground * 1.0005;
    const double analyticFar = double(fresh.sdf(farAway));
    check(!reloaded->covers(farAway) &&
              std::abs(double(fresh.field(farAway)) - analyticFar) < 1e-4 * std::abs(analyticFar),
          "uncovered points still fall back to the analytic field");

    // GC rewrites the file to the live page set.
    const std::size_t before = reloaded->collect();
    (void)before;
    check(fs::file_size(file) == 64 + reloaded->pageCount() * (16 + VoxelVolume::cornerCount * 2),
          "collect compacts the file to the live slots");
    reloaded->load();
    check(reloaded->pageCount() == volume->pageCount(), "the compacted file keeps every live page");

    const auto summary = reloaded->stats();
    std::cout << "voxel volume: " << summary.pages << " pages, " << summary.residentBytes / 1024 << " KiB resident, "
              << summary.fileBytes / 1024 << " KiB file, band " << reloaded->band() << " m\n";
    fs::remove(file, ignored);
}

void verifyEditLayer() {
    std::cout << "Testing edit layer" << std::endl;
    Planet planet(42);
    const Vec up = unit(invokerPositions(planet, 1, 0).front());
    const Vec surface = planet.surface(up);
    check(!planet.edits() && planet.editCount() == 0 && planet.editExtent() == 0,
          "an unedited planet has no brush snapshot");

    std::array<Vec, 5> probes{};
    for (int i = 0; i < 5; ++i) probes[i] = surface + up * (double(i - 2) * 20.0);
    std::array<float, 5> before{};
    for (int i = 0; i < 5; ++i) before[i] = planet.sdf(probes[i]);
    check(std::abs(before[2]) < 1e-3f && before[3] > 19 && before[1] < -19,
          "the base field is a signed distance around the sampled surface point");

    planet.carve(probes[2], 30.0);
    check(planet.edits() && planet.editCount() == 1 && planet.editExtent() == 30.0,
          "carving publishes one immutable brush snapshot");
    check(planet.sdf(probes[2]) > 29.0f, "a carve turns its own centre into air");
    // Air-side samples are untouched bit for bit. On the solid side CSG clipping
    // legitimately replaces a deep distance with the distance to the new cavity
    // wall, so only the sign and the conservative magnitude are required.
    check(planet.sdf(probes[4]) == before[4], "air above the brush keeps its base distance bit for bit");
    check(planet.sdf(probes[0]) < 0 && planet.sdf(probes[0]) >= before[0],
          "solid below the brush keeps its sign and never claims more depth than the cavity allows");

    const float carved = planet.sdf(probes[2]);
    check(planet.undoEdit() && !planet.edits() && planet.sdf(probes[2]) == before[2],
          "undo restores the unedited field exactly");
    check(planet.redoEdit() && planet.sdf(probes[2]) == carved, "redo restores the carved field exactly");
    check(!planet.redoEdit() && planet.sdf(probes[2]) == carved, "redo stops at the newest snapshot");

    const Vec along = unit(cross(up, Vec{0, 0, 1}));
    const float far = planet.sdf(probes[2] + along * 100.0);
    planet.clearEdits();
    check(!planet.edits() && planet.editCount() == 0, "clearing edits drops the whole stack");
    planet.fill(probes[2] + up * 10.0, 25.0);
    check(planet.sdf(probes[2] + up * 10.0) < -24.0f && planet.sdf(probes[2] + up * 45.0) > 0,
          "a fill makes solid material above the surface without stretching to the far side");
    planet.clearEdits();
    planet.carveCapsule(probes[2] - along * 60.0, probes[2] + along * 60.0, 12.0);
    check(planet.sdf(probes[2]) > 11.5f && planet.sdf(probes[2] + along * 100.0) == far,
          "a capsule brush carves along its axis and leaves the far side alone");
    planet.clearEdits();

    {
        Planet edited(42);
        const auto invokers = invokerPositions(edited, 1, 0);
        const Vec u = unit(invokers.front());
        const Vec ground = edited.surface(u);
        World world(edited, Method::Grid, false);
        world.setLod0Cells(64);
        const auto first = world.update(invokers, false, ground + u * 40.0);
        check(first.build.built > 0 && !world.chunks.empty(), "the edit test publishes a local clipmap");

        Key target{};
        bool found = false;
        for (const auto& entry : world.chunks) {
            if (bounds(entry.first).contains(ground)) { target = entry.first; found = true; break; }
        }
        check(found, "the ground point belongs to a published leaf");
        std::map<Key, const Chunk*> published;
        for (const auto& entry : world.chunks) published.emplace(entry.first, entry.second.get());

        edited.carve(ground, 24.0);
        world.invalidate(EditBrush::sphere(ground, 24.0).bounds());
        check(world.pendingInvalidations() > 0, "the brush invalidates at least one leaf");
        const auto second = world.update(invokers, false, ground + u * 40.0);
        check(second.build.built > 0 && world.chunks.count(target), "the edited leaf is rebuilt");
        check(second.build.built < first.build.built && second.build.built <= 12,
              "an edit rebuilds a handful of leaves, not the whole clipmap");
        std::size_t surviving = 0;
        for (const auto& entry : published) {
            const auto now = world.chunks.find(entry.first);
            if (now != world.chunks.end() && now->second.get() == entry.second) ++surviving;
        }
        check(surviving > 0, "leaves outside the brush survive the edit as the same objects");
        check(world.pendingInvalidations() == 0, "the rebuild consumes its invalidation");

        const auto& chunk = *world.chunks.at(target);
        double worst = 0;
        for (int z = 1; z < chunk.cells; z += 4) for (int y = 1; y < chunk.cells; y += 4)
            for (int x = 1; x < chunk.cells; x += 4) {
                const Vec p = chunk.box.lo + Vec{double(x), double(y), double(z)} * chunk.spacing;
                worst = std::max(worst, std::abs(double(chunk.field->get(x, y, z)) - double(edited.sdf(p))));
            }
        check(worst < 1e-3, "the rebuilt chunk matches the edited analytic field");
        check(edited.sdf(ground) > 23.0f && !chunk.meshEmpty() && chunk.surfaceBounds.has_value(),
              "the carved leaf keeps the mesh of its new, open surface");
        std::cout << "edit layer: " << world.pendingInvalidations() << " pending, rebuilt " << second.build.built
                  << " leaves, worst sample error " << worst << " m\n";
    }
}

// Brick has to feed Bullet the same geometry as the dense grid: same triangle
// count, same analytic TOIs, real manifolds under resting bodies and a stable
// stack. This is the narrow-phase path (FieldShape + Newton projection), which
// the per-backend fixtures above only cover for the non-brick storages.
void verifyBrickCollision() {
    std::cout << "Testing brick collision" << std::endl;
    const Key planeKey{0, 0, 0, 6};
    Chunks chunks;
    chunks.emplace(planeKey, fixture(Method::Brick, false));
    const auto& chunk = *chunks.begin()->second;
    check(chunk.triangleCount() == 2 * 32 * 32, "brick plane keeps the Marching Cubes triangle count");
    Physics physics(Method::Brick, chunks);
    physics.addTerrain(chunk);
    const Vec origin{400, 400, 900};
    const auto hit = physics.ray(origin, {400, 400, 760});
    check(hit.state == Hit::State::Contact && std::abs(hit.position.z - 797) < 0.02 && hit.normal.z > 0.99,
          "brick ray hits the sampled plane with the analytic normal");
    check(physics.ray({400, 400, 780}, origin).initial, "brick ray starts inside the solid field");
    for (int type = 1; type <= 3; ++type) {
        const auto shape = sampleShape(type, {0, 0, 1});
        const auto sweep = physics.sweep(shape, origin, {400, 400, 750});
        check(sweep.state == Hit::State::Contact &&
              std::abs(900 - sweep.fraction * 150 - (797 + shape.extents().z)) < 0.12,
              "brick shape sweep has the analytic TOI, shape=" + std::to_string(type));
        check(physics.sweep(shape, origin, {500, 500, 900}).state == Hit::State::Miss,
              "brick shape sweep above the plane misses");
        physics.addBody(shape, {double(200 * type), 400, 797 + shape.extents().z + 2});
    }
    for (int i = 0; i < 480; ++i) physics.step(1.0 / 60, false);
    check(physics.terrainContacts() >= 3, "brick terrain manifolds exist");
    for (int type = 1; type <= 3; ++type) {
        const double z = physics.bodyPosition(std::size_t(type - 1)).z;
        Shape settled = sampleShape(type, {0, 0, 1});
        settled.axes = physics.bodyPose(std::size_t(type - 1)).axes;
        check(std::abs(z - (797 + settled.extents().z)) < 0.12,
              "brick body settles on the sampled plane, z=" + std::to_string(z));
        check(physics.bodySpeed(std::size_t(type - 1)) < 0.1, "brick body comes to rest");
    }
    const Shape stackingBox = sampleShape(3, {0, 0, 1});
    const double stackedHeight = physics.bodyPosition(2).z + 2 * stackingBox.size.z;
    physics.addBody(stackingBox, {600, 400, stackedHeight + 0.01});
    for (int i = 0; i < 240; ++i) physics.step(1.0 / 60, false);
    check(std::abs(physics.bodyPosition(3).z - stackedHeight) < 0.15, "brick boxes stack under the brick field");
}

CollisionRunSettings collisionSettings(const Options& opts) {
    CollisionRunSettings settings;
    settings.seed = opts.seed;
    settings.terrain = opts.terrain;
    settings.density = opts.voxelDensity;
    settings.lod0Cells = opts.lod0Cells;
    settings.morton = opts.morton;
    settings.global = opts.global;
    settings.invokers = opts.invokersGiven ? opts.invokers : 6;
    settings.shapesPerInvoker = opts.shapesGiven ? opts.shapesPerInvoker : 21;
    settings.frames = opts.frames;
    settings.settle = opts.settle;
    settings.streamEvery = opts.streamEvery;
    settings.spacing = opts.collisionSpacing;
    settings.metersPerFrame = opts.collisionSpeed;
    settings.spawnEvery = 10;
    return settings;
}

void collisionTest(const Options& opts, int backend, bool trajectory, const fs::path& output) {
    fs::create_directories(output);
    const CollisionRunSettings settings = collisionSettings(opts);
    std::vector<Method> backends;
    if (backend >= 1 && backend <= 6) backends.push_back(static_cast<Method>(backend));
    else backends = {Method::Grid, Method::Dag, Method::Vdb, Method::Brick, Method::Quant, Method::TileQuant};
    if (trajectory) {
        for (Method method : backends) {
            const auto profile = measureTrajectory(settings, method, true);
            printTrajectoryProfile(profile, std::cout);
            auto csv = createFile(output / (std::string("trajectory-") + name(method) + ".csv"));
            writeTrajectoryCsv(profile, csv);
        }
        std::cout << std::flush;
        return;
    }
    const auto rows = compareAllBackendsToMesh(settings, backends, true);
    printAlignmentTable(rows, std::cout);
    for (const CollisionComparison& row : rows) {
        auto csv = createFile(output / (std::string("collision-") + name(row.other) + ".csv"));
        writeCollisionCsv(row, csv);
    }
    std::cout << std::flush;
}

void selfTest() {
    verifyBrickStorage();
    verifyQuantStorage();
    verifyTileQuantStorage();
    verifyVoxelVolume();
    verifyEditLayer();
    verifyBrickCollision();
    // The viewer's Drop command (nine bodies on a golden-angle spiral around one
    // invoker) lives in collision_test.cpp now; it throws on a mismatch.
    printDropParity(dropParity(CollisionRunSettings{}, Method::Grid, Method::Brick), std::cout);
    // Every field backend answers the same sampling queries, so a 48-body drop
    // must give exactly the same contact statistics on grid and brick. Unlike
    // the printed report above this is a hard check: a sign flip or a coarse
    // band that moves the zero set shows up as a different contact peak.
    {
        CollisionRunSettings settings;
        settings.frames = 20;
        const auto grid = compareCollisionToMesh(settings, Method::Grid);
        const auto brick = compareCollisionToMesh(settings, Method::Brick);
        check(grid.otherMaxContacts == brick.otherMaxContacts,
              "48-body drop contact peak matches grid and brick (" + std::to_string(grid.otherMaxContacts) + " vs "
                  + std::to_string(brick.otherMaxContacts) + ")");
        check(grid.otherBelow == brick.otherBelow,
              "48-body drop burial matches grid and brick (" + std::to_string(grid.otherBelow) + " vs "
                  + std::to_string(brick.otherBelow) + ")");
        check(grid.otherContactsPerStep == brick.otherContactsPerStep, "48-body drop mean contacts match exactly");
    }
    verifyInvokerNavigation();
    verifyLodRangePublication();
    {
        const Vec eye{123.125,-45.5,planetRadius + 200}, right{1,0,0}, up{0,0,1}, forward{0,1,0};
        const auto csm = buildShadowCascades(eye, right, up, forward, 0.3, 10000000, 1.6, {0.45,0.25,0.86});
        check(csm.enabled, "near-surface views enable cascaded shadows");
        double previous = 0.3;
        for (const auto& cascade : csm.cascades) {
            check(cascade.farDistance > previous && cascade.texelSize > 0 && cascade.depthBias > 0,
                  "shadow cascade splits and biases are well ordered");
            for (int i = 0; i < 8; ++i) {
                const double d = i & 4 ? cascade.farDistance : previous;
                const Vec p = forward * d + right * ((i & 1 ? 1 : -1) * d * 1.6 / 1.92)
                            + up * ((i & 2 ? 1 : -1) * d / 1.92);
                const Vec projected = cascade.project(p);
                check(std::abs(projected.x) <= 1.000001 && std::abs(projected.y) <= 1.000001 &&
                      projected.z >= 0 && projected.z <= 1, "CSM projections contain each camera frustum interval");
            }
            previous = cascade.farDistance;
        }
        const Vec translation{1e12,-1e12,1e12};
        const auto translated = buildShadowCascades((eye + translation) - translation, right, up, forward,
            0.3, 10000000, 1.6, {0.45,0.25,0.86});
        for (int i = 0; i < shadowCascadeCount; ++i)
            check(length(csm.cascades[i].project({100,200,30}) - translated.cascades[i].project({100,200,30})) < 1e-10,
                  "CSM fitting is invariant under common trillion-meter translations");
        check(!buildShadowCascades(eye, right, up, forward, 300000, 10000000, 1.6, {0.45,0.25,0.86}).enabled,
              "orbital views outside the shadow range disable local cascades");
        double lastTexel = csm.cascades.front().texelSize;
        for (int edge : {2048, 4096}) {
            RenderSettings settings;
            settings.shadowResolution = edge;
            const auto finer = buildShadowCascades(eye, right, up, forward, 0.3, 10000000, 1.6, {0.45,0.25,0.86}, settings);
            check(finer.cascades.front().texelSize < lastTexel * 0.51 &&
                  finer.cascades.back().farDistance == csm.cascades.back().farDistance,
                  "higher CSM resolution shrinks texels without changing cascade coverage");
            lastTexel = finer.cascades.front().texelSize;
        }
        RenderSettings settings;
        settings.shadowDistanceKm = 4;
        settings.shadowNearDistanceM = 4096;
        settings.shadowSplitBlend = 0;
        settings.shadowDepthBias = 0;
        const auto adjusted = buildShadowCascades(eye, right, up, forward, 0.3, 10000000, 1.6, {0.45,0.25,0.86}, settings);
        check(adjusted.cascades.back().farDistance == 4000 && adjusted.cascades.front().depthBias == 0 &&
              std::abs(adjusted.cascades.front().farDistance - 1000.225) < 1e-9,
              "CSM distance cap, split weight and depth bias reach the cascade fit");
        RenderSettings close;
        close.shadowResolution = 2048;
        const auto human = buildShadowCascades(eye, right, up, forward, 0.05, 10000000, 2.4, {0.45,0.25,0.86}, close);
        close.shadowNearDistanceM = 4096; // Reproduce the old, unconstrained split distribution.
        const auto wide = buildShadowCascades(eye, right, up, forward, 0.05, 10000000, 2.4, {0.45,0.25,0.86}, close);
        check(human.cascades.front().farDistance <= 64 && human.cascades.front().texelSize < 0.1 &&
              wide.cascades.front().texelSize > human.cascades.front().texelSize * 5 &&
              human.cascades.back().farDistance == wide.cascades.back().farDistance,
              "human-scale near shadows keep sub-decimeter texels without shortening distant coverage");
        const auto previousClose = close;
        close.shadowNearDistanceM = 32;
        const auto closer = buildShadowCascades(eye, right, up, forward, 0.05, 10000000, 2.4, {0.45,0.25,0.86}, close);
        check(closer.cascades.front().texelSize < human.cascades.front().texelSize * 0.51 &&
              !sameHistorySettings(close, previousClose), "near shadow range changes fit and invalidates temporal history");
        for (double near : {0.05, 0.3, 100.0, 1500.0, 9000.0}) for (double weight : {0.0, 0.85, 1.0}) {
            close.shadowSplitBlend = weight;
            const auto fitted = buildShadowCascades(eye, right, up, forward, near, 10000000, 2.4, {0.45,0.25,0.86}, close);
            double first = near;
            for (const auto& cascade : fitted.cascades) {
                check(cascade.farDistance > first, "near range keeps strictly ordered splits at ground and aerial near planes");
                for (int corner = 0; corner < 8; ++corner) {
                    const double distance = corner & 4 ? cascade.farDistance : first;
                    const Vec p = forward * distance + right * ((corner & 1 ? 1 : -1) * distance * 2.4 / 1.92)
                                + up * ((corner & 2 ? 1 : -1) * distance / 1.92);
                    const Vec q = cascade.project(p);
                    check(std::abs(q.x) <= 1.000001 && std::abs(q.y) <= 1.000001 && q.z >= 0 && q.z <= 1,
                          "near-range cascades cover the whole view without gaps");
                }
                first = cascade.farDistance;
            }
        }
        check(toneMap(0, 0) == 0 && toneMap(4, 0) > toneMap(1, 0) && toneMap(1, 1) > toneMap(1, 0) &&
              toneMap(1000, 0) <= 1, "HDR exposure and highlight compression are monotonic and bounded");
        check(!readRenderParameter(L"nan", hdrParameters.front()) && !readRenderParameter(L"11", hdrParameters.front()) &&
              readRenderParameter(L"-1.5", hdrParameters.front()) == -1.5 && !validShadowResolution(8192),
              "render arguments validate finite values, bounds and supported shadow sizes");
        const auto referenceAir = atmosphereDimensions(settings);
        settings.atmosphereHeightKm = 300;
        const auto thickerAir = atmosphereDimensions(settings);
        check(referenceAir.thickness == 100000 && referenceAir.rayleighScale == 8000 && referenceAir.mieScale == 1200 &&
              thickerAir.thickness == 300000 && thickerAir.rayleighScale == 24000 && thickerAir.mieScale == 3600,
              "atmosphere thickness stretches both density profiles in meters");
    }
    {
        FreeCamera camera;
        const Vec eye{planetRadius + 0.125, -planetRadius, 200};
        camera.reset(eye, {0, 1, 0}, {0, 0, 1});
        camera.move(1, 0, 0, 0.5, 20);
        check(length(camera.position() - (eye + Vec{0, 10, 0})) < 1e-8, "free camera moves forward at Earth coordinates");
        camera.reset(eye, {0, 1, 0}, {0, 0, 1});
        camera.move(1, 1, 1, 1, 100);
        check(std::abs(length(camera.position() - eye) - 100) < 1e-8, "diagonal camera movement keeps constant speed");
        const Vec before = camera.position();
        camera.move(0, 0, 0, 100, 100);
        check(length(camera.position() - before) == 0, "released camera keys stop movement");
        camera.reset({}, {0, 1, 0}, {0, 0, 1});
        camera.look(1.5707963267948966, 0);
        check(length(camera.forward() - Vec{1, 0, 0}) < 1e-10, "mouse look rotates toward the camera right");
        camera.look(10000, 10000);
        check(std::abs(dot(camera.forward(), camera.right())) < 1e-10 &&
              std::abs(dot(camera.forward(), camera.up())) < 1e-10 &&
              std::abs(length(camera.forward()) - 1) < 1e-10, "camera pitch limit preserves an orthonormal frame");
        const Vec heldForward=camera.forward(),heldRight=camera.right(),heldUp=camera.up();
        camera.setPosition(eye);
        check(length(camera.position()-eye)<1e-10 && length(camera.forward()-heldForward)<1e-12 &&
              length(camera.right()-heldRight)<1e-12 && length(camera.up()-heldUp)<1e-12,
              "camera terrain position correction preserves look and roll");
        FreeCamera subdivided;
        camera.reset({}, {0, 1, 0}, {0, 0, 1});
        subdivided.reset({}, {0, 1, 0}, {0, 0, 1});
        camera.move(1, -1, 0, 1, 123);
        for (int i = 0; i < 100; ++i) subdivided.move(1, -1, 0, 0.01, 123);
        check(length(camera.position() - subdivided.position()) < 1e-9, "camera movement is independent of frame rate");
    }
    static_assert(sizeof(Vec) == 3 * sizeof(double), "World vectors must remain double precision");
    check(planetRadius == 6371000.0 && chunkSize / fineCells == 1.0, "Earth radius retains one-meter default local sampling");
    const Planet planet(42);
    const auto checkSurfaceNormal = [](const Planet& field, Vec direction) {
        const auto axes = frameAt(direction);
        constexpr double delta = 0.2 / planetRadius;
        const Vec dx = field.surface(unit(direction + axes[0] * delta)) -
                       field.surface(unit(direction - axes[0] * delta));
        const Vec dy = field.surface(unit(direction + axes[1] * delta)) -
                       field.surface(unit(direction - axes[1] * delta));
        const auto sample = field.sampleSurface(direction);
        check(std::abs(sample.elevation - field.elevation(direction)) < 1e-9 &&
              dot(sample.normal, unit(cross(dx, dy))) > 0.99999,
              "procedural terrain normal agrees with finite differences of elevation");
    };
    checkSurfaceNormal(planet, unit({-0.4, 1, 0.3}));
    for (int i = 0; i < 3; ++i) {
        const Vec center = planet.invokerDirection(i, 0);
        const Vec tangent = frameAt(center)[0];
        for (double offset : {100.0, 400.0, 900.0})
            checkSurfaceNormal(planet, unit(center + tangent * (offset / planetRadius)));
    }
    for (const auto preset : {TerrainPreset::Mars, TerrainPreset::Volcanic}) {
        const Planet field(42, preset), repeat(42, preset), otherSeed(43, preset);
        const auto range = field.elevationRange();
        const Vec center = field.invokerDirection(0, 0);
        const auto tangent = frameAt(center)[0];
        check(parseTerrainPreset(name(preset)) == preset && field.elevation(center) == repeat.elevation(center) &&
              std::abs(field.elevation(center) - otherSeed.elevation(center)) > 1,
              "terrain presets and seeds reproduce the intended field");
        for (double meters : {85.0, 350.0, 540.0, 1230.0})
            checkSurfaceNormal(field, unit(center + tangent * (meters / planetRadius)));
        double maximumRelief = 0;
        for (int i = 0; i < 960; ++i) {
            const double z = (i + 0.5) / 480 - 1;
            const double r = std::sqrt(1 - z * z), azimuth = i * 2.399963229728653;
            const Vec direction{r * std::cos(azimuth), r * std::sin(azimuth), z};
            const double height = field.elevation(direction);
            const Key surfaceKey = keyAt(field.surface(direction), -3);
            check(height >= range.lower && height <= range.upper &&
                  intersectsPlanetShell(surfaceKey, range) && field.mayContainSurface(bounds(surfaceKey)),
                  "new terrain relief fits the shell used for field and clipmap selection");
            maximumRelief = std::max(maximumRelief, std::abs(height));
        }
        check(maximumRelief > 1000, "regional geology extends beyond the original shell");
        if (preset == TerrainPreset::Mars) {
            for (const auto* globe : {&field, &otherSeed}) {
                for (double z : {-0.88, -0.53, -0.17, 0.17, 0.53, 0.88}) {
                    for (int sector = 0; sector < 4; ++sector) {
                        const double angle = sector * 1.5707963267948966 + 0.47;
                        const double radius = std::sqrt(1 - z * z);
                        const Vec direction{radius * std::cos(angle), radius * std::sin(angle), z};
                        const auto local = frameAt(direction);
                        int craterSamples = 0, smallCraterSamples = 0;
                        for (int row = -7; row <= 7; ++row) for (int col = -7; col <= 7; ++col) {
                            const Vec step = local[0] * (181 * row + 29 * col) + local[1] * (47 * row + 171 * col);
                            const Vec d = unit(direction + step / planetRadius);
                            const double fine = globe->sampleSurface(d, 6.25, false).craterMaterial;
                            const double coarse = globe->sampleSurface(d, 130, false).craterMaterial;
                            craterSamples += fine > 0.13;
                            smallCraterSamples += fine - coarse > 0.08;
                        }
                        check(craterSamples >= 12 && smallCraterSamples >= 2,
                              "remote Mars sector has local and small impacts at z=" + std::to_string(z) +
                              ", sector=" + std::to_string(sector) + ": " + std::to_string(craterSamples) +
                              " crater samples and " + std::to_string(smallCraterSamples) + " small-crater samples");
                        checkSurfaceNormal(*globe, direction);
                    }
                }
            }
        }
        const Vec point = field.surface(center);
        for (double sign : {-1.0, 1.0}) {
            const Key key = keyAt(point + center * (800 * sign), -3);
            BuildStats stats;
            const auto chunk = buildChunk(field, {{key, 2}}, key, Method::Grid, false, stats);
            const float value = chunk->field->get(0, 0, 0);
            check(intersectsPlanetShell(key, range) && !chunk->surfaceBounds && chunk->meshEmpty() &&
                  value * sign > 2 * chunk->spacing && chunk->field->get(8, 8, 8) == value,
                  "blocks safely inside or outside the terrain use constant signed storage");
        }
        for (const auto method : {Method::Mesh, Method::Grid, Method::Dag, Method::Vdb, Method::Brick}) {
            World world(field, method, false);
            world.update({point}, false);
            const Vec start = point + center * 400, end = point - center * 400;
            const auto ray = world.physics.ray(start, end);
            const auto capsule = world.physics.sweep(sampleShape(2, center), start, end);
            check(ray.state == Hit::State::Contact && capsule.state == Hit::State::Contact &&
                  std::abs(ray.fraction - 0.5) < 0.075 && capsule.fraction < ray.fraction,
                  "all backends cast against the selected terrain geometry");
        }
    }
    const auto first = invokerPositions(planet, 1, 0), both = invokerPositions(planet, 2, 0);
    for (const auto& text : {"", "0", "0.3", "nan", "inf", "0.5x", "2.0001"}) {
        bool rejected = false;
        try { parseVoxelDensity(std::string(text)); } catch (const std::invalid_argument&) { rejected = true; }
        check(rejected, "unsupported voxel density is rejected");
    }
    check(parseVoxelDensity(std::wstring(L"0.125")) == 0.125, "viewer accepts wide-character density arguments");
    Clipmap clipmap;
    std::size_t visits = 0;
    clipmap.update(first, false, visits);
    const auto one = clipmap.layout();
    check(visits == 27 + 125 + 343 + 729, "one invoker adds four clipmap windows");
    check(clipmap.update(first, false, visits).empty() && visits == 0, "stationary invoker visits no slabs");
    const Box home = bounds(keyAt(first[0]));
    Vec nearEdge = home.center();
    nearEdge.x = home.hi.x + 0.05 * chunkSize;
    check(clipmap.update({nearEdge}, false, visits).empty() && visits == 0, "anchor hysteresis retains coverage near edge");
    nearEdge.x = home.hi.x + 0.16 * chunkSize;
    clipmap.update({nearEdge}, false, visits);
    check(visits == 2 * (9 + 25 + 49 + 81), "a one-axis move touches only the entering and leaving slabs");
    const auto withOneMoved = clipmap.layout();
    check(clipmap.update({nearEdge, nearEdge}, false, visits).empty() && clipmap.layout() == withOneMoved,
          "overlapping invokers share world chunks");
    check(clipmap.update({nearEdge}, false, visits).empty() && clipmap.layout() == withOneMoved,
          "one invoker leaving does not evict shared coverage");
    clipmap.update(both, false, visits);
    auto fullWindowLayout = [&] {
        Layout expected;
        for (const auto& w : clipmap.windows()) {
            const Key lo = keyAt(w.box.lo), hi = keyAt(w.box.hi);
            for (int z = lo.z; z < hi.z; ++z) for (int y = lo.y; y < hi.y; ++y) for (int x = lo.x; x < hi.x; ++x) {
                const Key key{x, y, z};
                if (!intersectsPlanetShell(key)) continue;
                auto [it, inserted] = expected.try_emplace(key, w.lod);
                if (!inserted) it->second = std::min(it->second, w.lod);
            }
        }
        return expected;
    };
    for (int frame = 5; frame <= 165; frame += 5) {
        clipmap.update(invokerPositions(planet, 2, frame), false, visits);
        check(clipmap.layout() == fullWindowLayout(), "incremental clipmap equals full coverage for multiple moving invokers");
    }
    Clipmap fresh;
    fresh.update(both, false, visits);
    const auto two = fresh.layout();
    check(two.size() > one.size(), "two invokers load additional chunks");
    for (const auto& entry : one) check(two.at(entry.first) <= entry.second, "nearest invoker wins");
    check(two != clipmap.layout(), "moving invokers change LOD");
    fresh.update({}, true, visits);
    check(!fresh.layout().empty() && fresh.layout().size() < 50000, "global field has bounded hierarchical coverage");
    double volume = 0;
    for (const auto& leaf : fresh.layout()) volume += std::ldexp(1.0, 3 * leaf.first.level);
    check(volume == std::ldexp(8.0, 3 * rootLevel), "octree leaves cover the entire field volume");
    for (Vec p : {Vec{}, Vec{planetRadius,0,0}, Vec{-planetRadius,0,0}, Vec{0,planetRadius,0},
                  Vec{0,-planetRadius,0}, Vec{0,0,planetRadius}, Vec{0,0,-planetRadius}})
        check(leafAt(fresh.layout(), p).has_value(), "global field covers core and all six hemispheres without invokers");
    fresh.update(both, true, visits);
    check(fresh.layout().at(keyAt(both[0])) == 0 && fresh.layout().at(keyAt(both[1])) == 0,
          "multiple invokers refine a common global field");
    for (const auto& leaf : fresh.layout()) {
        for (Key neighbor : intersectingLeaves(fresh.layout(), bounds(leaf.first).expanded(splat(1e-4))))
            check(std::abs(leaf.second - fresh.layout().at(neighbor)) <= 1, "global field has 2:1 balanced sample spacings");
    }
    check(fresh.update(both, true, visits).empty() && visits == 0, "stationary global invokers do not rebuild the octree");
    fresh.update({}, false, visits);
    check(fresh.layout().empty(), "unloaded clipmap releases all owners");
    check(std::abs(planet.sdf(planet.surface(both[0] / length(both[0])))) < 1e-4, "planet surface is zero");

    bool seamTested = false;
    for (const auto& entry : two) {
        for (int axis = 0; axis < 3 && !seamTested; ++axis) {
            Key neighbor = entry.first;
            ++neighbor[axis];
            const auto found = two.find(neighbor);
            if (found == two.end() || found->second == entry.second) continue;
            BuildStats stats;
            const auto a = buildChunk(planet, two, entry.first, Method::Grid, false, stats);
            const auto b = buildChunk(planet, two, neighbor, Method::Grid, false, stats);
            if (!a->surfaceBounds || !b->surfaceBounds) continue;
            const int u = (axis + 1) % 3, v = (axis + 2) % 3;
            for (int i = 0; i <= 16; ++i) for (int j = 0; j <= 16; ++j) {
                Vec point = a->box.lo;
                point[axis] = a->box.hi[axis];
                point[u] += i * chunkSize / 16;
                point[v] += j * chunkSize / 16;
                check(std::abs(a->cellAt(point).value(point) - b->cellAt(point).value(point)) < 0.002,
                      "mixed LOD shares the field at a chunk face");
            }
            seamTested = true;
        }
        if (seamTested) break;
    }
    check(seamTested, "the test layout contains mixed LOD neighbors");

    const Vec oldPoint = first[0];
    const Vec newPoint = planet.surface(unit(oldPoint) * -1);
    for (Method method : {Method::Grid, Method::Dag, Method::Vdb, Method::Brick}) {
        World world(planet, method, false);
        const auto probe = [&](Vec target) {
            const Vec up = unit(target);
            const Vec from = target + up * 500, to = target - up * 500;
            return std::make_pair(world.physics.ray(from, to), world.physics.sweep(sampleShape(2, up), from, to));
        };
        auto before = world.update({}, false, oldPoint);
        check(before.build.built > 0 && world.chunks.count(keyAt(oldPoint)) != 0 && world.chunks.at(keyAt(oldPoint))->lod == 0,
              std::string("the camera alone can load LOD 0 (") + name(method) + ", built " +
              std::to_string(before.build.built) + ")");
        const auto a = probe(oldPoint);
        check(a.first.state == Hit::State::Contact && a.second.state == Hit::State::Contact, "camera footprint supports ray and capsule casts");
        WorldStats after;
        if (method == Method::Grid) {
            check(world.requestUpdate({}, false, newPoint), "viewer accepts an asynchronous camera move");
            check(!world.requestUpdate({}, false, oldPoint) && world.chunks.count(keyAt(oldPoint)) != 0 &&
                  world.chunks.count(keyAt(newPoint)) == 0 && world.clipmapWindows()[0].box.contains(oldPoint),
                  "queries and debug windows retain the published world while replacements are built");
            bool awaitingUpload = false;
            while (!awaitingUpload) {
                check(!world.pollUpdate([&] { awaitingUpload = true; return false; }),
                      "the prepared field is held until its render pages are uploaded");
                if (!awaitingUpload) std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            check(!world.requestUpdate({}, false, oldPoint) && world.chunks.count(keyAt(newPoint)) == 0 &&
                  world.clipmapWindows()[0].box.contains(oldPoint) && probe(oldPoint).first.state == Hit::State::Contact,
                  "waiting for uploads retains the old collision field and clipmap windows");
            after = waitForPublication(world);
        } else after = world.update({}, false, newPoint);
        check(after.build.removed > 0 && after.build.built > 0 && world.chunks.count(keyAt(oldPoint)) == 0,
              "camera teleport publishes new chunks and removes expired chunks");
        const auto b = probe(newPoint), expired = probe(oldPoint);
        check(b.first.state == Hit::State::Contact && b.second.state == Hit::State::Contact &&
              expired.first.state == Hit::State::Miss && expired.second.state == Hit::State::Miss,
              "casts use only the published camera coverage after a teleport");
        if (method == Method::Grid) verifyDensitySwitch(world, {}, false, newPoint);
    }

    for (const auto& option : {std::make_pair(Method::Mesh, false), std::make_pair(Method::Grid, false),
                              std::make_pair(Method::Grid, true), std::make_pair(Method::Dag, false),
                              std::make_pair(Method::Vdb, false)}) {
        const auto method = option.first;
        std::cout << "Testing " << name(method) << (option.second ? " Morton" : "") << std::endl;
        constexpr int side = 17;
        std::vector<float> pattern;
        for (int i = 0; i < side * side * side; ++i) pattern.push_back(float((i * 17) % 4801 - 2400));
        const auto lookup = makeStorage(method, side, pattern, option.second, 1, {});
        for (int z = 0; z < side - 1; ++z) for (int y = 0; y < side - 1; ++y) {
            for (int x = 0; x < side - 1; ++x) {
                const auto corners = lookup->corners({x, y, z});
                for (int i = 0; i < 8; ++i) {
                    const int at = ((z + (i >> 2)) * side + y + ((i >> 1) & 1)) * side + x + (i & 1);
                    check(corners[i] == pattern[at], "bulk corner sampling matches across storage boundaries");
                }
            }
        }
        Chunks chunks;
        const Key planeKey{0, 0, 0, 6};
        chunks.emplace(planeKey, fixture(method, option.second));
        const auto& chunk = *chunks.begin()->second;
        check(chunk.triangleCount() == 2 * 32 * 32, "Marching Cubes plane triangle count");
        for (int z = 0; z <= 32; ++z) {
            check(chunk.field->get(0, 32, z) == float(z * chunk.spacing - 797), "storage sample matches original");
        }
        Physics physics(method, chunks);
        physics.addTerrain(chunk);
        const Vec origin{400, 400, 900};
        const auto hit = physics.ray(origin, {400, 400, 760});
        check(hit.state == Hit::State::Contact && std::abs(hit.position.z - 797) < 0.02 && hit.normal.z > 0.99,
              "ray hits sampled plane with correct normal");
        check(physics.ray(origin, {700, 500, 900}).state == Hit::State::Miss, "ray misses above plane");
        if (method != Method::Mesh) {
            check(physics.ray({400, 400, 780}, origin).initial, "ray starts in solid field");
            Chunks saddle;
            saddle.emplace(planeKey, fixture(method, option.second, true));
            const auto root = fieldRay(saddle, {0, 0, 400}, {2048, 2048, 400});
            check(root.state == Hit::State::Contact && std::abs(root.position.x - 614.4) < 0.1,
                  "ray detects first of two crossings in a cell");
        }
        for (int type = 1; type <= 3; ++type) {
            const auto shape = sampleShape(type, {0, 0, 1});
            const auto sweep = physics.sweep(shape, origin, {400, 400, 750});
            const double support = shape.extents().z;
            check(sweep.state == Hit::State::Contact && std::abs(900 - sweep.fraction * 150 - (797 + support)) < 0.12,
                  "shape sweep hits sampled plane, shape=" + std::to_string(type) + ", state="
                  + std::to_string(int(sweep.state)) + ", fraction=" + std::to_string(sweep.fraction));
            check(physics.sweep(shape, origin, {500, 500, 900}).state == Hit::State::Miss, "shape sweep above plane misses");
            if (method != Method::Mesh) {
                check(physics.sweep(shape, {400, 400, 795}, origin).initial, "shape sweep starts overlapped");
            }
            physics.addBody(shape, {double(200 * type), 400, 797 + support + 2});
        }
        Shape rotated = sampleShape(3, {0, 0, 1});
        rotated.axes = frameAt(unit({0, 0.3, 1}));
        const auto tilted = physics.sweep(rotated, origin, {420, 400, 750});
        check(tilted.state == Hit::State::Contact &&
              std::abs(900 - tilted.fraction * 150 - (797 + rotated.extents().z)) < 0.12, "rotated box sweep");
        const Shape capsule{ShapeKind::Capsule, {9, 0, 29}, frameAt(unit({1, 0.5, 0.8}))};
        const auto capsuleHit = physics.sweep(capsule, origin, {460, 370, 750});
        const double contactHeight = 797 + capsule.extents().z;
        check(capsuleHit.state == Hit::State::Contact && std::abs(900 - capsuleHit.fraction * 150 - contactHeight) < 0.9,
              "tilted long capsule diagonal sweep has analytic TOI");
        check(physics.sweep(capsule, {350, 350, contactHeight + 1}, {560, 430, contactHeight + 1}).state == Hit::State::Miss,
              "tilted capsule near-grazing pass stays clear");
        if (method != Method::Mesh) {
            const Vec touching{400, 400, contactHeight};
            const auto grazing = physics.sweep(capsule, touching, {580, 400, touching.z});
            check(grazing.state == Hit::State::Contact && grazing.initial, "grazing capsule starts in contact");
            const Vec overlapping{400, 400, contactHeight - 2};
            check(physics.sweep(capsule, overlapping, overlapping).initial, "stationary tilted capsule starts overlapped");
            chunks.emplace(Key{64, 0, 0, 6}, fixture(method, option.second, false, {64, 0, 0, 6}));
            const auto seam = physics.sweep(capsule, {2023, 400, contactHeight + 25}, {2073, 400, contactHeight - 25});
            check(seam.state == Hit::State::Contact && std::abs(seam.fraction - 0.5) * length(Vec{50, 0, 50}) < 0.9,
                  "tilted capsule hits across a chunk seam");
            const auto diagonal = physics.ray({-6000, -3000, 1500}, {8000, 3000, 200});
            check(diagonal.state == Hit::State::Contact && std::abs(diagonal.position.z - 797) < 0.02,
                  "long diagonal ray hits through sparse chunks");
        }
        const Shape stackingBox = sampleShape(3, {0, 0, 1});
        for (int i = 0; i < 480; ++i) physics.step(1.0 / 60, false);
        check(physics.terrainContacts() >= 3, "terrain manifolds exist");
        for (int type = 1; type <= 3; ++type) {
            const double z = physics.bodyPosition(std::size_t(type - 1)).z;
            Shape settled = sampleShape(type, {0, 0, 1});
            settled.axes = physics.bodyPose(std::size_t(type - 1)).axes;
            check(std::abs(z - (797 + settled.extents().z)) < 0.12, "human-scale body settles on sampled plane");
            check(physics.bodySpeed(std::size_t(type - 1)) < 0.1, "human-scale body comes to rest");
        }
        // Let the lower, slender box settle before placing another one on it.
        const double stackedHeight = physics.bodyPosition(2).z + 2 * stackingBox.size.z;
        physics.addBody(stackingBox, {600, 400, stackedHeight + 0.01});
        for (int i = 0; i < 240; ++i) physics.step(1.0 / 60, false);
        check(std::abs(physics.bodyPosition(3).z - stackedHeight) < 0.15,
              "human-scale boxes stack; top z=" + std::to_string(physics.bodyPosition(3).z));
        physics.removeTerrain(planeKey);
        chunks.clear();
        for (int i = 0; i < 40; ++i) physics.step(1.0 / 60, false);
        check(physics.bodyPosition(0).z < 796, "unloading terrain wakes a resting body");

        // Exercise both signs and the Earth-scale Bullet transforms, not just a plane at the origin.
        for (Key key : {Key{199040, -134976, 155008, 6}, Key{-199040, 134976, -155008, 6}}) {
            Chunks distant;
            distant.emplace(key, fixture(method, option.second, false, key));
            Physics farPhysics(method, distant);
            farPhysics.addTerrain(*distant.at(key));
            const Vec base = bounds(key).lo;
            const auto farRay = farPhysics.ray(base + Vec{400.125, 400.0625, 900}, base + Vec{400.125, 400.0625, 760});
            check(farRay.state == Hit::State::Contact && std::abs(farRay.position.z - (base.z + 797)) < 0.001,
                  "Earth-scale ray preserves millimeter precision");
            const auto farShape = sampleShape(1, {0,0,1});
            const auto farSweep = farPhysics.sweep(farShape, base + Vec{400,400,900}, base + Vec{400,400,750});
            const double expectedHeight = 797 + farShape.size.x;
            check(farSweep.state == Hit::State::Contact && std::abs(900 - farSweep.fraction * 150 - expectedHeight) < 0.12,
                  "Earth-scale sphere sweep has analytic TOI");
            farPhysics.addBody(farShape, base + Vec{400,400,expectedHeight + 2});
            for (int step = 0; step < 240; ++step) farPhysics.step(1.0 / 60, false);
            check(std::abs(farPhysics.bodyPosition(0).z - (base.z + expectedHeight)) < 0.1,
                  "Earth-scale body settles without float coordinate quantization");
        }
    }
    std::cout << "All self-tests passed.\n";
}

}  // namespace
}  // namespace voxel

namespace voxel {
// Defined in crash_trace.cpp; reports an unhandled access violation as file:line.
void installCrashTrace();
}  // namespace voxel

int main(int argc, char** argv) {
    using namespace voxel;
    installCrashTrace();
    try {
        auto opts = options(argc, argv);
        // Memory-test is dispatched first so it never drags a sweep run with it.
        // Its own defaults: volcanic terrain, 0.5 m spacing, and every field
        // backend unless --scheme named one.
        if (opts.memoryTest && !opts.help) {
            if (!opts.schemeGiven)
                opts.methods = {Method::Grid, Method::Dag, Method::Vdb, Method::Brick, Method::Quant, Method::TileQuant};
            if (!opts.terrainGiven) opts.terrain = TerrainPreset::Volcanic;
            if (!opts.densityGiven) opts.voxelDensity = 0.5;
            memoryTest(opts, opts.output, opts.memoryKind);
            return 0;
        }
        // Sweep-test defaults, selected only where the command line stayed silent:
        //   --terrain volcanic --voxel-density 0.5 --invokers 500
        //   --shapes-per-invoker 2 --frames 1
        // so a bare --sweep-test / --sweep-stress reproduces the reference benchmark,
        // while an explicit option still wins.
        if (opts.sweepTest) {
            if (!opts.terrainGiven) opts.terrain = TerrainPreset::Volcanic;
            if (!opts.densityGiven) opts.voxelDensity = 0.5;
            if (!opts.invokersGiven) opts.invokers = 500;
            if (!opts.shapesGiven) opts.shapesPerInvoker = 2;
            if (!opts.framesGiven) opts.frames = 1;
        }
        if (opts.help) { help(); return 0; }
        if (opts.selfTest || opts.selfTestGlobal || opts.sweepTest || opts.collisionTest) {
            if (opts.selfTest) selfTest();
            if (opts.selfTestGlobal) selfTestGlobalTerrain();
            if (opts.sweepTest) sweepTest(opts, opts.sweepStress, opts.sweepBackend, opts.output);
            if (opts.collisionTest) collisionTest(opts, opts.collisionBackend, opts.collisionTrajectory, opts.output);
            return 0;
        }
        fs::create_directories(opts.output);
        auto settings = createFile(opts.output / "settings.txt");
        settings << "voxel_density=" << opts.voxelDensity << '\n'
                 << "finest_spacing_m=" << chunkSize / fineCells * opts.voxelDensity << '\n'
                 << "lod0_cells_per_edge=" << opts.lod0Cells << '\n'
                 << "lod0_side_m=" << lodSideLength(opts.lod0Cells, voxelDensityShift(opts.voxelDensity)) << '\n'
                 << "lod0_half_extent_m=" << lodSideLength(opts.lod0Cells, voxelDensityShift(opts.voxelDensity)) / 2 << '\n'
                 << "planet_radius_m=" << planetRadius << '\n'
                 << "terrain=" << name(opts.terrain) << '\n';
        std::cout << "LOD0 spacing " << opts.voxelDensity << " meters; range " << opts.lod0Cells
                  << " cells/edge, nominal side " << opts.lod0Cells * opts.voxelDensity << " meters\n";
        auto frames = createFile(opts.output / "frames.csv");
        auto summary = createFile(opts.output / "summary.csv");
        auto streaming = createFile(opts.output / "streaming.csv");
        std::ofstream capsuleReport;
        if (opts.capsuleStress) {
            capsuleReport = createFile(opts.output / "capsule-cases.csv");
            capsuleReport << "scheme,scenario,queries,hits,initial,unresolved,p50_us,p95_us,p99_us,"
                             "vs_mesh_mismatch,paired_hits,vs_mesh_toi_p95_m\n";
        }
        frames << "scheme,frame,update_ms,select_ms,sample_ms,storage_ms,render_mesh_ms,register_remove_ms,built,removed,";
        for (int lod = 0; lod < voxel::lodCount; ++lod) frames << "lod" << lod << ',';
        frames << "field_bytes,physics_static_bytes,render_mesh_bytes,step_ms,terrain_contacts,"
                  "scheduled,window_visits,changed_owners,metadata_bytes,resident_terrain_bytes,staged_terrain_bytes\n";
        streaming << "scheme,seed,actor_invokers,camera_invokers,global,initial_ms,scheduled_updates,changed_updates,"
                     "changed_p50_ms,changed_p95_ms,changed_max_ms,changed_select_p95_ms,unchanged_p95_ms,"
                     "built,removed,window_visits,changed_owners,peak_resident_bytes,estimated_peak_overlap_bytes,"
                     "peak_staged_bytes,peak_field_bytes,peak_mesh_bytes,peak_collision_bytes\n";
        summary << "scheme,query,layout,seed,frames,invokers,bodies,global,warmup,stream_every,queries,hits,initial,unresolved,"
                   "vs_mesh_mismatch,paired_hits,vs_mesh_toi_p95_m,p50_us,p95_us,p99_us,queries_per_second,initial_ms,update_p95_ms,step_p50_ms,"
                   "step_p95_ms,step_p99_ms,peak_collision_bytes,stream_built,stream_removed,max_terrain_contacts,body_centers_below_analytic,"
                   "vs_first_field_different\n";
        std::optional<QueryResults> reference, fieldReference;
        std::cout << std::fixed << std::setprecision(3);
        for (Method method : opts.methods) {
            auto result = run(opts, method, frames, summary, streaming, reference ? &*reference : nullptr,
                              fieldReference ? &*fieldReference : nullptr,
                              opts.capsuleStress ? &capsuleReport : nullptr);
            if (method == Method::Mesh) reference = std::move(result);
            else if (!fieldReference) fieldReference = std::move(result);
        }
        frames.close();
        summary.close();
        streaming.close();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
