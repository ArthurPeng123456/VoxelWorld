#include "world.hpp"
#include "free_camera.hpp"
#include "shadow_cascades.hpp"
#include "post_process.hpp"
#include "invoker_navigation.hpp"
#include "voxel_navigation.hpp"
#include "sweep_test.hpp"

#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <sstream>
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

// Every backend in enum order, so --sweep-backend accepts a name or the numeric
// order --scheme also uses.
constexpr std::array methodsAll{Method::Mesh, Method::Grid, Method::Dag, Method::Vdb,
                                Method::Brick, Method::Quant, Method::TileQuant, Method::TileAdaptive};

struct Options {
    std::vector<Method> methods{Method::Mesh, Method::Grid, Method::Dag, Method::Vdb,
                                Method::Brick, Method::Quant, Method::TileQuant, Method::TileAdaptive};
    bool schemeGiven{};
    std::uint64_t seed{42};
    int frames{90};
    int warmup{6};
    int invokers{2};
    int queries{12};
    int bodies{48};
    int shapesPerInvoker{21};
    int streamEvery{6};
    double voxelDensity{1};
    std::uint32_t lod0Cells{defaultLod0Cells};
    TerrainPreset terrain{TerrainPreset::Classic};
    DagEncoding dagEncoding{DagEncoding::Svdag};
    int sdfThreads{};
    int residentDagMoves{};
    bool morton{}, global{}, obj{}, selfTest{}, selfTestGlobal{}, help{}, capsuleStress{};
    // --sweep-test / --sweep-stress: field backends against the mesh reference on a
    // shared cast list.
    bool sweepTest{}, sweepStress{};
    int sweepBackend{-1};  // -1 = every field backend; 0..7 selects one Method
    // Set only where the command line spoke, so the sweep defaults below can fill
    // the gaps without overriding an explicit option.
    bool invokersGiven{}, shapesGiven{}, framesGiven{}, terrainGiven{}, densityGiven{};
    std::optional<bool> clipmap;
    std::optional<double> castSpan;
    bool compareTerrain{}, compareMesh{}, residentCasts{}, residentDagCasts{};
    // --memory-test: one backend at one invoker count, voxel storage and/or mesh.
    bool memoryTest{};
    int memoryInvokers{};  // 0 = fall back to --invokers
    int memoryKind{2};     // 0 voxel, 1 mesh, 2 both
    fs::path output{"results"};
    fs::path modelScene;
    std::optional<Vec> navFrom, navTo;
    double navSpacing{0.75};
};

void help() {
    std::cout << "voxel_world [--scheme all|mesh|grid|dag|vdb|brick|quant|tilequant|tileadaptive[,more...]] [--seed N] [--frames N]\n"
              << "  [--invokers N] [--queries N] [--bodies N] [--warmup N] [--stream-every N]\n"
              << "  [--morton] [--global] [--obj] [--out DIRECTORY] [--capsule-stress]\n"
              << "  [--self-test] [--self-test-global] (full-planet integration tests)\n"
              << "  [--sweep-test] (sweep speed/mismatch/unresolved of each field backend vs mesh;\n"
              << "                    --scheme narrows the backend set, defaults to all field backends;\n"
              << "                    runs the 3D clipmap and the global adaptive layout separately\n"
              << "                    unless --global or --clipmap on|off picks one; CSVs end in\n"
              << "                    -clipmap/-global; reports LOD chunk histogram, render and\n"
              << "                    collision triangle memory and their total;\n"
              << "                    uses --invokers/--frames/--warmup/--stream-every/--voxel-density/--lod0-range,\n"
              << "                    invokers orbit a great circle at 1.5 m/frame;\n"
              << "                    defaults: --terrain volcanic --voxel-density 0.5 --invokers 500\n"
              << "                              --shapes-per-invoker 2 --frames 1)\n"
              << "  [--sweep-stress] (with --sweep-test: big tilted capsules over the tilted dive,\n"
              << "                    grazing and cross-chunk boundary scenarios)\n"
              << "  [--sweep-backend mesh|grid|dag|vdb|brick|quant|tilequant|tileadaptive] (with --sweep-test:\n"
              << "                    measure that backend alone, no mesh pairing)\n"
              << "  [--shapes-per-invoker N] (casts per invoker per frame; default 21, sweep default 2)\n"
              << "  [--clipmap on|off] [--compare-terrain] (Grid + Clipmap vs adaptive HashDAG)\n"
              << "                     off streams the global adaptive layout, which only dag and\n"
              << "                     tileadaptive can drive; other schemes fall back to dag\n"
              << "  [--compare-casts] (Mesh BVH and Grid + Clipmap vs adaptive HashDAG on the same inputs)\n"
              << "                     combine with --scheme dag,brick,quant,tilequant to compare other sets\n"
              << "  [--resident-casts] (freeze viewer spawn points and measure casts after full LOD publication)\n"
              << "  [--dag-encoding svdag|ssvdag|scomdag] (HashDAG encoding, SCom uses bounded SDF quantization)\n"
              << "  [--sdf-threads N] (parallel terrain build limit, 0 = auto)\n"
              << "  [--resident-dag-moves N] (measure N deterministic cruise updates after a fully resident DAG snapshot)\n"
              << "  [--resident-dag-casts] (time --queries per cast type after each published move)\n"
              << "  [--cast-span M] (near-cast workload scale in meters; defaults to the LOD0 side)\n"
              << "  [--voxel-density 0.0625|0.125|0.25|0.5|1|2] (LOD0 spacing in meters; default 1m)\n"
              << "  [--lod0-range N] (global LOD0 cells per edge; power of two >=32; default 128)\n"
              << "  [--terrain classic|mars|volcanic|ecology]\n"
              << "  [--memory-test] (build one clipmap for one backend at one invoker count and report\n"
              << "                   sample storage and mesh memory; writes memory-test.csv; pick the\n"
              << "                   backend with --scheme and the count with --memory-invokers)\n"
              << "  [--memory-kind voxel|mesh|both] (with --memory-test: what to measure; default both;\n"
              << "                   voxel skips Marching Cubes and colliders so large counts fit)\n"
              << "  [--memory-invokers N] (with --memory-test: invoker count for the measured backend)\n"
              << "  [--tileadaptive-tolerance R] (coarse-leaf deviation as a fraction of the cell\n"
              << "                   spacing for --scheme tileadaptive; default 0.02, 0 stores every sample)\n"
              << "  [--model-scene FILE] [--nav-from X Y Z --nav-to X Y Z --nav-spacing M]\n"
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
            // A comma list lets comparison modes run an arbitrary set, e.g.
            // --scheme dag,brick,quant,tilequant --compare-casts.
            const auto method = next();
            opts.schemeGiven = true;
            opts.methods.clear();
            std::string token;
            std::istringstream list(method);
            while (std::getline(list, token, ',')) {
                if (token == "all") {
                    for (const auto item : {Method::Mesh, Method::Grid, Method::Dag, Method::Vdb,
                                            Method::Brick, Method::Quant, Method::TileQuant,
                                            Method::TileAdaptive}) opts.methods.push_back(item);
                } else if (token == "mesh" || token == "1") opts.methods.push_back(Method::Mesh);
                else if (token == "grid" || token == "2") opts.methods.push_back(Method::Grid);
                else if (token == "dag" || token == "3") opts.methods.push_back(Method::Dag);
                else if (token == "vdb" || token == "4") opts.methods.push_back(Method::Vdb);
                else if (token == "brick" || token == "5") opts.methods.push_back(Method::Brick);
                else if (token == "quant" || token == "6") opts.methods.push_back(Method::Quant);
                else if (token == "tilequant" || token == "7") opts.methods.push_back(Method::TileQuant);
                else if (token == "tileadaptive" || token == "8") opts.methods.push_back(Method::TileAdaptive);
                else throw std::invalid_argument("Invalid scheme: " + token);
            }
            if (opts.methods.empty()) throw std::invalid_argument("Empty scheme list: " + method);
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
        else if (arg == "--model-scene") opts.modelScene = std::filesystem::u8path(next());
        else if (arg == "--nav-from" || arg == "--nav-to") {
            const Vec point{parseInvokerNumber(next()), parseInvokerNumber(next()), parseInvokerNumber(next())};
            (arg == "--nav-from" ? opts.navFrom : opts.navTo) = point;
        }
        else if (arg == "--nav-spacing") opts.navSpacing = parseInvokerNumber(next());
        else if (arg == "--morton") opts.morton = true;
        else if (arg == "--global") opts.global = true;
        else if (arg == "--compare-terrain") opts.compareTerrain = true;
        else if (arg == "--compare-casts") { opts.compareTerrain = true; opts.compareMesh = true; }
        else if (arg == "--resident-casts") { opts.residentCasts = true; opts.global = true; }
        else if (arg == "--resident-dag-moves") opts.residentDagMoves = bounded(1, 100);
        else if (arg == "--resident-dag-casts") opts.residentDagCasts = true;
        else if (arg == "--sdf-threads") opts.sdfThreads = bounded(0, std::numeric_limits<int>::max());
        else if (arg == "--dag-encoding") {
            const auto mode = next();
            if (mode == "ssvdag") opts.dagEncoding = DagEncoding::Ssvdag;
            else if (mode == "scomdag") opts.dagEncoding = DagEncoding::Scomdag;
            else if (mode != "svdag") throw std::invalid_argument("--dag-encoding requires svdag, ssvdag or scomdag");
        }
        else if (arg == "--cast-span") {
            opts.castSpan = parseInvokerNumber(next());
            if (*opts.castSpan <= 0) throw std::invalid_argument("--cast-span requires a positive size in meters");
        }
        else if (arg == "--clipmap") {
            const auto mode = next();
            if (mode != "on" && mode != "off") throw std::invalid_argument("--clipmap requires on or off");
            opts.clipmap = mode == "on";
        }
        else if (arg == "--voxel-density" || arg == "--density") { opts.voxelDensity = parseVoxelDensity(next()); opts.densityGiven = true; }
        else if (arg == "--lod0-range") opts.lod0Cells = parseLod0Cells(next());
        else if (arg == "--obj") opts.obj = true;
        else if (arg == "--self-test") opts.selfTest = true;
        else if (arg == "--self-test-global") opts.selfTestGlobal = true;
        else if (arg == "--capsule-stress") opts.capsuleStress = true;
        else if (arg == "--sweep-test") opts.sweepTest = true;
        else if (arg == "--sweep-stress") { opts.sweepStress = true; opts.sweepTest = true; }
        else if (arg == "--sweep-backend") {
            const auto value = next();
            int index = -1;
            for (int candidate = 0; candidate < int(methodsAll.size()); ++candidate) {
                if (value == name(methodsAll[std::size_t(candidate)]) ||
                    value == std::to_string(candidate + 1)) index = candidate;
            }
            if (index < 0) throw std::invalid_argument(
                "--sweep-backend requires mesh, grid, dag, vdb, brick, quant, tilequant or tileadaptive");
            opts.sweepBackend = index;
            opts.sweepTest = true;
        }
        else if (arg == "--memory-test") opts.memoryTest = true;
        else if (arg == "--memory-kind") {
            const auto value = next();
            if (value == "voxel" || value == "field") opts.memoryKind = 0;
            else if (value == "mesh" || value == "triangle" || value == "triangles") opts.memoryKind = 1;
            else if (value == "both" || value == "all") opts.memoryKind = 2;
            else throw std::invalid_argument("--memory-kind requires voxel, mesh or both");
            opts.memoryTest = true;
        }
        else if (arg == "--memory-invokers") {
            opts.memoryInvokers = parseInvokerCount(next());
            opts.memoryTest = true;
        }
        else if (arg == "--tileadaptive-tolerance") {
            tileAdaptiveToleranceRatio = std::stod(next());
            if (!(tileAdaptiveToleranceRatio >= 0.0)) throw std::invalid_argument("--tileadaptive-tolerance must be non-negative");
        }
        else if (arg == "--help" || arg == "-h") opts.help = true;
        else throw std::invalid_argument("Unknown argument: " + arg);
    }
    if (opts.navFrom.has_value() != opts.navTo.has_value()) throw std::invalid_argument("Provide both navigation endpoints");
    if (std::int64_t(opts.frames) * opts.queries > 1'000'000) throw std::invalid_argument("frames * queries must be at most 1000000");
    if (opts.residentDagCasts && !opts.residentDagMoves)
        throw std::invalid_argument("--resident-dag-casts requires --resident-dag-moves");
    if (opts.residentDagMoves) {
        if (opts.compareTerrain || opts.residentCasts || opts.clipmap.value_or(false))
            throw std::invalid_argument("--resident-dag-moves requires the adaptive HashDAG");
        opts.clipmap = false;
    }
    if (opts.compareTerrain) {
        if (opts.clipmap.has_value()) throw std::invalid_argument("Comparison modes select their own clipmap settings");
        if (!opts.schemeGiven) {
            opts.methods = {Method::Grid, Method::Dag};
            if (opts.compareMesh) opts.methods.insert(opts.methods.begin(), Method::Mesh);
        }
        opts.global = true;
    } else if (!opts.clipmap.value_or(true)) {
        // The adaptive layout is the only planner without the 3D clipmap, and only
        // HashDAG and TileAdaptive build their own adaptivity. Any other requested
        // backend falls back to HashDAG, which is what this mode always measured.
        opts.methods.erase(std::remove_if(opts.methods.begin(), opts.methods.end(),
                                          [](Method method) { return clipmapMethod(method); }),
                           opts.methods.end());
        if (opts.methods.empty()) opts.methods = {Method::Dag};
        opts.global = true;
    }
    return opts;
}

struct Query { int kind; Vec from, to; Shape shape; int scenario{-1}; };
constexpr const char* queryNames[] = {"ray", "sphere", "capsule", "box"};

constexpr const char* capsuleCases[] = {"tilted", "grazing", "cross_chunk", "clear_miss", "initial_overlap"};

std::vector<Query> queries(const Planet& planet, const std::vector<Vec>& invokers, int count, int frame,
                           std::uint64_t seed, bool capsuleStress, double lod0Side = 0,
                           const std::vector<Vec>* loaded = nullptr, bool localOnly = false) {
    std::mt19937_64 rng(seed ^ (0xb65944d0259327d3ULL * std::uint64_t(frame + 1)));
    auto random = [&] { return (rng() >> 11) * 0x1p-53; };
    std::vector<Query> list;
    list.reserve(std::size_t(count) * 4);
    for (int i = 0; i < count; ++i) {
        if (loaded && !capsuleStress && (localOnly || i % 4 != 0)) {
            const Vec point = (*loaded)[std::size_t(i) % loaded->size()];
            const auto basis = frameAt(unit(point));
            const double offset = 0.18 * lod0Side;
            const Vec up = unit(point + basis[0] * (offset * (2 * random() - 1)) +
                                         basis[1] * (offset * (2 * random() - 1)));
            const Vec surface = planet.surface(up);
            const double height = std::max(1.6, 0.24 * lod0Side);
            const Vec from = surface + up * height;
            const Vec to = (i + frame) % 5 == 0 ? from + basis[0] * offset : surface - up * (0.5 * height);
            for (int kind = 0; kind < 4; ++kind) list.push_back({kind, from, to, sampleShape(kind, up)});
            continue;
        }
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
              const TerrainMemory& memory, double stepMs, int contacts, bool scheduled, bool clipmap) {
    out << name(method) << ',' << frame << ',' << stats.updateMs << ',' << stats.selectMs << ','
        << stats.build.sampleMs << ',' << stats.build.storageMs << ',' << stats.build.meshMs << ','
        << stats.physicsLoadMs << ',' << stats.build.built << ',' << stats.build.removed;
    for (int count : lodCounts) out << ',' << count;
    out << ',' << memory.fields << ',' << memory.physics << ',' << memory.meshes << ',' << stepMs << ',' << contacts
        << ',' << scheduled << ',' << stats.windowVisits << ',' << stats.changedOwners << ',' << memory.metadata
        << ',' << memory.total() << ',' << stats.stagingBytes << ',' << clipmap << ',' << stats.dagIndexMs
        << ',' << stats.build.reusedLodSamples << ',' << memory.meshAabb << '\n';
}

Vec replayCamera(Vec target, int frame) {
    const Vec up = unit(target);
    return target + up * 1450 + frameAt(up)[0] * (1100 + 850 * std::sin(0.06 * frame));
}

void runResidentDagMoves(const Options& opts) {
    const Planet planet(opts.seed, opts.terrain);
    World world(planet, Method::Dag, opts.morton, opts.voxelDensity, {}, opts.dagEncoding, opts.sdfThreads);
    world.setClipmapEnabled(false);
    world.setLod0Cells(opts.lod0Cells);
    if (!opts.modelScene.empty()) world.setModelInstances(loadModelScene(opts.modelScene));
    std::vector<Vec> invokers(opts.invokers);
    std::vector<InvokerRoute> routes(invokers.size());
    for (std::size_t i = 0; i < invokers.size(); ++i) {
        const Vec direction = initialInvokerDirection(i, opts.seed);
        invokers[i] = planet.surface(direction);
        routes[i].reset(direction * planetRadius, int(i));
    }
    const InvokerSettings movement;
    const Vec camera = replayCamera(invokers.front(), 0);
    constexpr double moveSeconds = 4;
    const double castSpan = opts.castSpan.value_or(opts.lod0Cells * opts.voxelDensity);
    const auto sdf = world.sdfThreadStatus();
    std::cout << "SDF build threads: limit=" << sdf.limit << ", requested=" << sdf.requested
              << " (0 = auto), available=" << sdf.available << std::endl;
    std::ofstream casts;
    if (opts.residentDagCasts) {
        casts = createFile(opts.output / "resident-dag-casts.csv");
        casts << "move,case,query,elapsed_us,state,initial,hit_distance_m\n" << std::setprecision(12);
    }
    auto out = createFile(opts.output / "resident-dag-moves.csv");
    out << "encoding,move,simulated_s,update_ms,select_ms,sample_cpu_ms,storage_cpu_ms,mesh_cpu_ms,dag_index_ms,"
           "physics_ms,built,removed,lod0_ready,full_ranges,chunks,layout_hash,triangles,terrain_bytes,voxel_bytes,"
           "sample_dag_bytes,world_dag_bytes,world_dag_branches,mesh_bytes,physics_bytes,metadata_bytes,staged_bytes,relative_tiles,"
           "sdf_threads_limit,sdf_worker_peak\n";
    out << std::fixed << std::setprecision(6);
    for (int move = 0; move <= opts.residentDagMoves; ++move) {
        if (move) for (std::size_t i = 0; i < invokers.size(); ++i) {
            routes[i].advance(moveSeconds, movement);
            const Vec target = planet.surface(routes[i].direction(movement));
            invokers[i] = advanceInvokerOnSurface(planet, invokers[i], target, movement.cruiseSpeed * moveSeconds).position;
        }
        const auto stats = world.update(invokers, true, camera);
        const auto ranges = world.streamingStatus().fullRanges;
        const auto* dag = world.terrainDag();
        if (ranges != invokers.size()) throw std::runtime_error("Resident benchmark did not publish every full range");
        for (Vec point : invokers) {
            const Vec radial = unit(point);
            const Vec from = point + radial * 2, to = point - radial * 2;
            Key owner;
            if (!world.hasFinestLod(point) ||
                meshRay(world.chunks, from, to, nullptr, &owner, dag).state != Hit::State::Contact || owner.level != 0 ||
                world.physics.ray(from, to).state != Hit::State::Contact)
                throw std::runtime_error("Resident benchmark did not publish real LOD0 mesh and field collision");
        }
        std::uint64_t hash = 0xcbf29ce484222325ULL;
        std::size_t triangles = 0;
        for (const auto& [key, chunk] : world.chunks) {
            for (int word : {key.x, key.y, key.z, key.level, key.densityShift, chunk->lod})
                hash = (hash ^ std::uint32_t(word)) * 0x100000001b3ULL;
            triangles += chunk->triangleCount();
        }
        const auto memory = world.terrainMemory();
        out << name(opts.dagEncoding) << ',' << move << ',' << move * moveSeconds << ',' << stats.updateMs
            << ',' << stats.selectMs << ',' << stats.build.sampleMs << ',' << stats.build.storageMs << ',' << stats.build.meshMs
            << ',' << stats.dagIndexMs << ',' << stats.physicsLoadMs << ',' << stats.build.built << ',' << stats.build.removed
            << ',' << invokers.size() << ',' << ranges << ',' << world.chunks.size() << ',' << hash << ',' << triangles
            << ',' << memory.total() << ',' << memory.fields << ',' << dag->fieldBytes() << ',' << dag->indexBytes()
            << ',' << dag->branchCount() << ',' << memory.meshes << ',' << memory.physics << ',' << memory.metadata
            << ',' << stats.stagingBytes << ',' << dag->relativeTileCount() << ',' << sdf.limit << ',' << stats.sdfWorkerPeak << std::endl;
        std::cout << name(opts.dagEncoding) << " move=" << move << " LOD0/full=" << ranges << '/' << ranges
                  << " update_ms=" << stats.updateMs << std::endl;
        if (casts.is_open()) {
            if (!move) {
                for (int pass = 0; pass < opts.warmup; ++pass)
                    for (const auto& q : queries(planet, invokers, std::min(opts.queries, 128), pass, opts.seed,
                                                 false, castSpan, &invokers, true)) {
                        if (q.kind == 0) world.physics.ray(q.from, q.to);
                        else world.physics.sweep(q.shape, q.from, q.to);
                    }
                continue;
            }
            std::array<int, 4> cases{};
            const auto workload = queries(planet, invokers, opts.queries, move, opts.seed, false, castSpan, &invokers, true);
            std::vector<std::pair<Hit, double>> timings;
            timings.reserve(workload.size());
            for (const auto& q : workload) {
                const auto start = Clock::now();
                const Hit hit = q.kind == 0 ? world.physics.ray(q.from, q.to) : world.physics.sweep(q.shape, q.from, q.to);
                const double elapsed = milliseconds(start) * 1000;
                timings.emplace_back(hit, elapsed);
            }
            for (std::size_t i = 0; i < workload.size(); ++i) {
                const auto& q = workload[i];
                const auto& [hit, elapsed] = timings[i];
                casts << move << ',' << cases[q.kind]++ << ',' << queryNames[q.kind] << ',' << elapsed << ','
                      << int(hit.state) << ',' << hit.initial << ',';
                if (hit.state == Hit::State::Contact) casts << hit.fraction * length(q.to - q.from);
                casts << '\n';
            }
            casts.flush();
        }
    }
}

int runNavigation(const Options& opts) {
    const Vec start = *opts.navFrom, goal = *opts.navTo;
    const auto region = navigationRegionBetween(start, goal, opts.navSpacing);
    const Planet planet(opts.seed, opts.terrain);
    World world(planet, Method::Dag, opts.morton, opts.voxelDensity, {}, opts.dagEncoding, opts.sdfThreads);
    world.setClipmapEnabled(false);
    world.setLod0Cells(opts.lod0Cells);
    if (!opts.modelScene.empty()) world.setModelInstances(loadModelScene(opts.modelScene));

    // Request terrain along the corridor through the same source interface
    // used by invokers. A server has no rendering camera.
    std::vector<Vec> sources;
    const Vec delta = goal - start;
    const double stride = opts.lod0Cells * opts.voxelDensity / 2;
    const int sections = std::max(1, int(std::ceil(length(delta) / stride)));
    for (int i = 0; i <= sections; ++i)
        sources.push_back(planet.surface(unit(start + delta * (double(i) / sections))));
    const auto update = world.update(sources, true);
    GroundNavigation navigation(world, region);
    const auto begin = Clock::now();
    const auto path = navigation.path(start, goal);
    const char* state = path.state == NavigationPath::State::Found ? "found" :
                        path.state == NavigationPath::State::Pending ? "pending" : "no_path";
    auto result = createFile(opts.output / "navigation.txt");
    result << "state=" << state << '\n' << "points=" << path.points.size() << '\n'
           << "terrain_sources=" << sources.size() << '\n' << "terrain_update_ms=" << update.updateMs << '\n'
           << "navigation_ms=" << milliseconds(begin) << '\n' << "rebuilt_clusters=" << path.rebuiltClusters << '\n'
           << "portals_visited=" << path.portalsVisited << '\n';
    auto points = createFile(opts.output / "navigation-path.csv");
    points << "x_m,y_m,z_m\n" << std::setprecision(17);
    for (Vec point : path.points) points << point.x << ',' << point.y << ',' << point.z << '\n';
    std::cout << "Navigation " << state << ", " << path.points.size() << " points\n";
    return path.state == NavigationPath::State::Found ? 0 : path.state == NavigationPath::State::Pending ? 2 : 3;
}

struct QueryResults {
    std::array<QueryMetrics, 4> types;
    std::array<QueryMetrics, std::size(capsuleCases)> capsules;
};

QueryResults run(const Options& opts, Method method, std::ostream& frames, std::ostream& summary, std::ostream& streaming,
                 const QueryResults* meshReference, const QueryResults* fieldReference, std::ostream* capsuleReport,
                 std::ostream* bench) {
    Planet planet(opts.seed, opts.terrain);
    World world(planet, method, opts.morton, opts.voxelDensity, {}, opts.dagEncoding, opts.sdfThreads);
    const bool clipmap = opts.compareTerrain ? method != Method::Dag
                                            : opts.clipmap.value_or(true) && clipmapMethod(method);
    world.setClipmapEnabled(clipmap);
    world.setLod0Cells(opts.lod0Cells);
    if (!opts.modelScene.empty()) world.setModelInstances(loadModelScene(opts.modelScene));
    const double nearCastSpan = opts.castSpan.value_or(opts.lod0Cells * opts.voxelDensity);
    auto invokers = invokerPositions(planet, opts.invokers, 0);
    if (opts.residentCasts) for (std::size_t i = 0; i < invokers.size(); ++i)
        invokers[i] = planet.surface(initialInvokerDirection(i, opts.seed));
    Vec camera = replayCamera(invokers.front(), 0);
    const WorldStats initial = world.update(invokers, opts.global, camera);
    if (opts.residentCasts) {
        const auto status = world.streamingStatus();
        const auto fine = std::count_if(invokers.begin(), invokers.end(), [&](Vec point) { return world.hasFinestLod(point); });
        if (fine != opts.invokers || status.fullRanges != invokers.size())
            throw std::runtime_error("Resident cast benchmark requires every Invoker's LOD0 and full range");
        std::cout << name(method) << " resident snapshot LOD0 " << fine << '/' << invokers.size()
                  << ", full ranges " << status.fullRanges << '/' << invokers.size() << '\n';
    }
    auto memory = world.terrainMemory();
    auto lodCounts = world.lodCounts();
    logBuild(frames, method, -1, initial, lodCounts, memory, 0, 0, true, clipmap);
    spawn(world, planet, opts.bodies, invokers);
    const auto* nearSources = opts.compareTerrain || opts.residentCasts ? &invokers : nullptr;
    for (int i = 0; i < opts.warmup; ++i) {
        for (const Query& q : queries(planet, invokers, opts.queries, i, opts.seed, opts.capsuleStress,
                                      nearCastSpan, nearSources, opts.residentCasts)) {
            if (q.kind == 0) world.physics.ray(q.from, q.to);
            else world.physics.sweep(q.shape, q.from, q.to);
        }
        world.physics.step(1.0 / 60, true);
    }

    QueryResults metrics;
    std::vector<double> steps, updates, changedUpdates, stationaryUpdates, changedSelect, changedFieldCpu, dagIndex;
    int totalBuilt = 0, totalRemoved = 0, maxContacts = 0;
    std::size_t totalAddedTris = 0, totalRemovedTris = 0;
    double updateTotalMs = 0;
    int updateCount = 0;
    std::size_t peakCollision = memory.fields + memory.physics;
    std::size_t peakResident = memory.total(), peakOverlap = memory.total();
    std::size_t peakStaged = initial.stagingBytes, peakFields = memory.fields, peakMeshes = memory.meshes;
    std::size_t visited = 0, changedOwners = 0;
    for (int frame = 0; frame < opts.frames; ++frame) {
        WorldStats stats;
        const auto moving = opts.residentCasts ? std::vector<Vec>{} : invokerPositions(planet, opts.invokers, frame);
        const bool scheduled = !opts.residentCasts && frame > 0 && frame % opts.streamEvery == 0;
        if (scheduled) {
            camera = replayCamera(moving.front(), frame);
            stats = world.update(moving, opts.global, camera);
            invokers = moving;
            if (stats.build.built || stats.build.removed) {
                changedUpdates.push_back(stats.updateMs);
                changedSelect.push_back(stats.selectMs);
                changedFieldCpu.push_back(stats.build.sampleMs + stats.build.storageMs);
                dagIndex.push_back(stats.dagIndexMs);
            } else stationaryUpdates.push_back(stats.updateMs);
            updates.push_back(stats.updateMs);
            totalBuilt += stats.build.built;
            totalRemoved += stats.build.removed;
            totalAddedTris += stats.build.addedTriangles;
            totalRemovedTris += stats.build.removedTriangles;
            updateTotalMs += stats.updateMs;
            ++updateCount;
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
        const auto workload = queries(planet, opts.residentCasts ? invokers : moving, opts.queries, frame,
                                      opts.seed, opts.capsuleStress, nearCastSpan, nearSources, opts.residentCasts);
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
        logBuild(frames, method, frame, stats, lodCounts, memory, elapsed, contacts, scheduled, clipmap);
    }
    if (opts.obj) {
        exportMesh(opts.output / (std::string(name(method)) + ".obj"), world, invokers, camera);
    }

    int below = 0;
    for (int i = 0; i < opts.bodies; ++i) below += planet.sdf(world.physics.bodyPosition(i)) < -1;
    std::sort(steps.begin(), steps.end());
    std::sort(updates.begin(), updates.end());
    std::sort(changedUpdates.begin(), changedUpdates.end());
    std::sort(stationaryUpdates.begin(), stationaryUpdates.end());
    std::sort(changedSelect.begin(), changedSelect.end());
    std::sort(changedFieldCpu.begin(), changedFieldCpu.end());
    std::sort(dagIndex.begin(), dagIndex.end());
    streaming << name(method) << ',' << opts.seed << ',' << opts.invokers << ",1," << opts.global
              << ',' << initial.updateMs << ',' << updates.size() << ',' << changedUpdates.size()
              << ',' << percentile(changedUpdates, 0.50) << ',' << percentile(changedUpdates, 0.95)
              << ',' << percentile(changedUpdates, 1.0) << ',' << percentile(changedSelect, 0.95)
              << ',' << percentile(stationaryUpdates, 0.95) << ',' << totalBuilt << ',' << totalRemoved
              << ',' << visited << ',' << changedOwners << ',' << peakResident << ',' << peakOverlap << ',' << peakStaged
              << ',' << peakFields << ',' << peakMeshes << ',' << peakCollision << ',' << clipmap
              << ',' << percentile(changedFieldCpu, 0.95) << ',' << percentile(dagIndex, 0.95) << '\n';
    std::cout << name(method) << " initial " << initial.updateMs << " ms, step P95 " << percentile(steps, 0.95)
              << " ms, peak collision " << (double(peakCollision) / 1048576) << " MiB, max contacts "
              << maxContacts << ", below analytic surface " << below << '\n';
    for (int i = 0; i < 4; ++i) {
        auto& m = metrics.types[i];
        if (m.durations.empty()) continue;
        std::sort(m.durations.begin(), m.durations.end());
        const Agreement comparison = meshReference ? agreement(meshReference->types[i], m) : Agreement{};
        summary << name(method) << ',' << queryNames[i] << ',' << (method == Method::Grid && opts.morton ? "morton" : "default")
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
        int stateDifferent = 0, initialDifferent = 0;
        double maxPairedDistance = 0;
        if (fieldReference) {
            const auto& reference = fieldReference->types[i].results;
            int different = 0;
            for (std::size_t j = 0; j < m.results.size(); ++j) {
                const auto a = reference[j], b = m.results[j];
                const double distance = std::abs(a.pathPosition - b.pathPosition);
                stateDifferent += a.state != b.state;
                initialDifferent += a.initial != b.initial;
                different += a.state != b.state || a.initial != b.initial || distance > 1e-8;
                if (a.state == Hit::State::Contact && b.state == Hit::State::Contact)
                    maxPairedDistance = std::max(maxPairedDistance, distance);
            }
            summary << different;
        }
        summary << ',' << clipmap << ',';
        if (fieldReference) summary << stateDifferent << ',' << initialDifferent << ',' << maxPairedDistance;
        else summary << ",,";
        summary << '\n';
        std::cout << "  " << queryNames[i] << " P95 " << percentile(m.durations, 0.95) << " us, hits "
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
    if (bench) {
        const auto finalMemory = world.terrainMemory();
        const auto lodChunks = world.lodCounts();
        const auto lodTris = world.lodTriangles();
        std::size_t renderTris = 0;
        for (const auto& entry : world.chunks) renderTris += entry.second->triangleCount();
        const std::size_t proxies = world.physics.terrainChunkCount();
        std::string chunkHist, triHist;
        for (int lod = 0; lod < voxel::lodCount; ++lod) {
            if (lod) { chunkHist += ':'; triHist += ':'; }
            chunkHist += std::to_string(lodChunks[lod]);
            triHist += std::to_string(lodTris[lod]);
        }
        *bench << name(method) << ',' << opts.global << ',' << world.chunks.size() << ','
               << renderTris << ',' << proxies << ','
               << finalMemory.fields << ',' << finalMemory.physics << ',' << finalMemory.meshes << ','
               << finalMemory.total() << ',' << finalMemory.metadata << ',' << finalMemory.meshAabb << ','
               << totalBuilt << ',' << totalRemoved << ',' << totalAddedTris << ',' << totalRemovedTris << ','
               << initial.updateMs << ',' << updateCount << ',' << updateTotalMs << ','
               << (updateCount ? updateTotalMs / double(updateCount) : 0.0) << ','
               << chunkHist << ',' << triHist << '\n';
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

void verifyAdaptiveDag(const Planet& planet) {
    World world(planet, Method::Grid, false, 0.0625);
    world.setLod0Cells(32);
    auto sources = invokerPositions(planet, 2, 0);
    const Vec first = sources.front(), up = unit(first), camera = first + up * 1000;
    constexpr int shift = -4;
    constexpr std::uint32_t cells = 32;
    const int levels = lodWindowCount(cells, shift);
    const double radius = lodSideLength(cells, shift) / 2;
    const double padding = std::min(radius / 2, gridChunkSize(shift)) * 0.625;
    // Compare the compact planner to the reference full balance with the
    // same refinement volumes, including the progressive and disabled cases.
    for (bool progressive : {false, true}) {
        const std::vector<LodSource> refinement{{sources[0], 0, progressive}, {sources[1], 0, false},
                                               {camera, progressive ? levels : 0, false}};
        std::vector<ClipmapWindow> volumes;
        for (std::size_t i = 0; i < refinement.size(); ++i) {
            const auto& source = refinement[i];
            for (int lod = source.minimumLod; lod < levels; ++lod) {
                if (source.centerOnly && lod != 0 && lod != levels - 1) continue;
                const auto extent = splat(std::ldexp(radius + padding, lod));
                volumes.push_back({i, lod, {source.center - extent, source.center + extent}});
            }
        }
        std::size_t visits = 0;
        Layout ideal, reference;
        updatePlanetLayout(ideal, reference, volumes, {}, shift, true, visits, planet.elevationRange(), &planet);
        const AdaptiveLayout adaptive(planet, refinement, shift, cells, visits);
        check(adaptive.leaves() == reference, "compact adaptive balance preserves the exact reference leaves");
        for (const auto& [key, lod] : reference)
            check(adaptive.neighborhood(key) == neighborhood(reference, key), "adaptive boundary probes preserve seam LOD");
    }
    world.update(sources, true, camera);
    const auto body = world.physics.addBody(sampleShape(1, up), first + up * 30, up * -1);
    const Vec bodyPosition = world.physics.bodyPosition(body);
    const auto verifyCasts = [&](Vec point) {
        const Vec normal = unit(point), from = point + normal * 2, to = point - normal * 2;
        const auto ray = world.physics.ray(from, to);
        check(ray.state == Hit::State::Contact && length(ray.position - point) < 0.0625 &&
              ray.fraction == fieldRay(world.chunks, from, to).fraction, "DAG ray reads the published fine samples");
        for (int kind = 1; kind <= 3; ++kind) {
            const auto shape = sampleShape(kind, normal);
            const auto hit = world.physics.sweep(shape, from, to);
            const auto reference = fieldSweep(world.chunks, shape, from, to);
            check(hit.state == Hit::State::Contact && reference.state == hit.state && reference.fraction == hit.fraction,
                  "DAG sphere, capsule and box sweeps agree with the published field");
        }
    };

    world.setClipmapEnabled(false);
    check(world.requestUpdate(sources, true, camera), "adaptive DAG mode starts an asynchronous build");
    check(!world.pollUpdate([] { return false; }) && world.clipmapEnabled() && !world.clipmapWindows().empty(),
          "pending DAG retains the published clipmap and collision field");
    verifyCasts(first);
    const auto activation = waitForPublication(world);
    check(!world.clipmapEnabled() && world.clipmapWindows().empty() && activation.build.built > 0,
          "adaptive DAG replaces the clipmap at publication");
    for (const auto source : sources) {
        const auto& fine = *world.chunks.at(keyAt(source, -4));
        check(fine.lod == 0 && fine.spacing == 0.0625 && !fine.meshEmpty(), "each invoker owns a 6.25cm DAG leaf");
        verifyCasts(source);
    }
    std::set<const Storage*> uniqueFields;
    std::size_t countedFields = 0;
    for (const auto& [key, chunk] : world.chunks) {
        uniqueFields.insert(chunk->field.get());
        countedFields += chunk->field->bytes();
    }
    check(uniqueFields.size() < world.chunks.size() && countedFields > 0,
          "identical voxel fields are shared across DAG leaves");
    check(world.update(sources, false, camera).build.built == 0, "stationary invokers reuse the published DAG");
    sources = invokerPositions(planet, 2, 2);
    const auto moved = world.update(sources, false, camera);
    check(moved.build.built > 0 && moved.build.removed > 0 && moved.windowsChanged && !world.hasFinestLod(first),
          "moving invokers change the resident DAG and its debug boundaries");
    check(moved.build.reusedLodSamples > 0, "moving the DAG reuses exact interior samples across levels");
    for (const auto source : sources) {
        check(world.hasFinestLod(source), "adaptive LOD follows each moving invoker");
        verifyCasts(source);
    }
    const Vec other = planet.surface(up * -1);
    check(world.physics.ray(other - up * 100000, other + up * 100000).state == Hit::State::Contact,
          "DAG keeps coarse terrain queryable away from invokers");

    world.setClipmapEnabled(true);
    world.update(sources, true, camera);
    check(world.clipmapEnabled() && !world.clipmapWindows().empty() && world.hasFinestLod(sources.front()),
          "runtime switch restores the grid clipmap");
    check(length(world.physics.bodyPosition(body) - bodyPosition) == 0 && world.physics.bodySpeed(body) > 0,
          "terrain mode switches preserve dynamic bodies");
    verifyCasts(sources.front());
}

void selfTestGlobalTerrain() {
    const Planet planet(42);
    const auto first = invokerPositions(planet, 1, 0);
    verifyAdaptiveDag(planet);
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
              scaled.chunks.at(key)->spacing == density, "all supported density levels produce the requested voxel spacing");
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
    for (Method method : {Method::Grid, Method::Dag, Method::Vdb, Method::Mesh}) {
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

void selfTest() {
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
        for (const auto method : {Method::Mesh, Method::Grid, Method::Dag, Method::Vdb}) {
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
    for (Method method : {Method::Grid, Method::Vdb}) {
        World world(planet, method, false);
        const auto probe = [&](Vec target) {
            const Vec up = unit(target);
            const Vec from = target + up * 500, to = target - up * 500;
            return std::make_pair(world.physics.ray(from, to), world.physics.sweep(sampleShape(2, up), from, to));
        };
        auto before = world.update({}, false, oldPoint);
        check(before.build.built > 0 && world.chunks.at(keyAt(oldPoint))->lod == 0, "the camera alone can load LOD 0");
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

    // HashDAG and TileAdaptive have no clipmap windows: the camera is one more
    // anchor in the adaptive layout, and a teleport must still swap the chunk set
    // and its colliders.
    for (Method method : {Method::Dag, Method::TileAdaptive}) {
        World world(planet, method, false);
        const auto probe = [&](Vec target) {
            const Vec up = unit(target);
            const Vec from = target + up * 500, to = target - up * 500;
            return std::make_pair(world.physics.ray(from, to), world.physics.sweep(sampleShape(2, up), from, to));
        };
        auto before = world.update({}, false, oldPoint);
        check(before.build.built > 0 && world.chunks.at(keyAt(oldPoint))->lod == 0,
              "the camera alone can load LOD 0");
        check(!world.clipmapEnabled() && world.clipmapWindows().empty(),
              "adaptive layout backends never open a clipmap");
        const auto a = probe(oldPoint);
        check(a.first.state == Hit::State::Contact && a.second.state == Hit::State::Contact,
              "camera footprint supports ray and capsule casts");
        const auto after = world.update({}, false, newPoint);
        check(after.build.removed > 0 && after.build.built > 0 && world.chunks.count(keyAt(oldPoint)) == 0,
              "camera teleport publishes new chunks and removes expired chunks");
        const auto b = probe(newPoint);
        // Unlike a clipmap window the adaptive layout keeps the rest of the planet
        // answerable at coarse LOD, so the old point still resolves; what must not
        // survive the teleport is its fine coverage.
        check(b.first.state == Hit::State::Contact && b.second.state == Hit::State::Contact &&
              !world.hasFinestLod(oldPoint),
              "casts use the published fine coverage after a teleport");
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
        auto replacedTerrain = physics.removeTerrain(planeKey);
        check(physics.terrainContacts() == 0, "removing a terrain proxy clears its manifolds");
        physics.addTerrain(*chunks.at(planeKey), std::move(replacedTerrain));
        for (int i = 0; i < 180; ++i) physics.step(1.0 / 60, false);
        check(physics.terrainContacts() >= 3, "replacing terrain restores contact with already registered bodies");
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

// Standalone sweep benchmark entry (--sweep-test), a sibling of --self-test.
// It reuses the streaming benchmark's own knobs (seed, terrain, voxel spacing,
// LOD0 range, Morton order, invokers, frames, warmup, streaming interval): the
// invokers walk their replay path, the clipmaps refresh on the same schedule as
// run(), and every frame issues casts around where the invokers are at that
// moment. Only the speed ratio, the state mismatches and the unresolved count are
// reported; none of the invariance checks selfTest runs.
//
// The two streaming layouts are measured separately: the 3D clipmap (one window
// stack per invoker) and the global adaptive layout (every LOD0 window in one
// tree). --global or a --clipmap value pins one of them, otherwise both run and
// each backend writes its own CSV, so the same backend can be compared across
// layouts. HashDAG and TileAdaptive only exist in the global layout, so the
// clipmap pass skips them instead of relabelling an identical run.
void sweepTest(const Options& opts, bool stress, int backend, const fs::path& outputDir) {
    SweepRunSettings settings;
    settings.seed = opts.seed;
    settings.terrain = opts.terrain;
    settings.density = opts.voxelDensity;
    settings.lod0Cells = opts.lod0Cells;
    settings.morton = opts.morton;
    settings.invokers = opts.invokers;
    settings.shapesPerInvoker = opts.shapesPerInvoker;
    settings.frames = opts.frames;
    settings.warmup = opts.warmup;
    settings.streamEvery = opts.streamEvery;

    std::vector<bool> layouts;
    if (opts.global) layouts = {true};
    else if (opts.clipmap.has_value()) layouts = {*opts.clipmap ? false : true};
    else layouts = {false, true};

    const auto placement = stress ? SweepPlacement::CapsuleStress : SweepPlacement::Standard;
    fs::create_directories(outputDir);
    const std::string prefix = stress ? "sweep-stress-" : "sweep-test-";
    std::cout << "Sweep benchmark (LOD0 spacing " << opts.voxelDensity << " m"
              << (stress ? ", capsule stress scenarios" : "") << ", " << opts.invokers
              << " invokers orbiting at 1.5 m/frame, " << opts.frames << " frames, terrain refreshed every "
              << opts.streamEvery << " frames):\n";
    // Without an explicit backend the sweep walks every field backend, in the same
    // order --scheme lists them; --scheme narrows the set the usual way and Mesh is
    // always the reference rather than a candidate.
    std::vector<Method> backends;
    if (backend >= 0 && backend < int(methodsAll.size())) {
        backends.push_back(methodsAll[std::size_t(backend)]);
    } else {
        for (Method method : opts.schemeGiven ? opts.methods
                                              : std::vector<Method>{Method::Grid, Method::Dag, Method::Vdb,
                                                                    Method::Brick, Method::Quant, Method::TileQuant,
                                                                    Method::TileAdaptive}) {
            if (method != Method::Mesh) backends.push_back(method);
        }
    }
    if (backends.empty()) backends.push_back(Method::Grid);

    for (const bool global : layouts) {
        settings.global = global;
        const std::string suffix = global ? "-global" : "-clipmap";
        std::cout << "Layout: " << sweepLayoutName(global) << '\n';
        for (Method method : backends) {
            // The adaptive backends inseparably stream the global layout; running
            // them a second time under a clipmap label would be the same measurement.
            if (!global && !clipmapMethod(method)) {
                std::cout << "  " << name(method) << ": global-only backend, skipped in the clipmap pass\n";
                continue;
            }
            // A single requested backend runs alone through measureSweep: one world is
            // built, no mesh reference and no pairing, so only that scheme's sweeps are
            // timed.
            if (backends.size() == 1) {
                const auto profile = measureSweep(settings, method, true, placement);
                printSweepProfile(profile, std::cout);
                const fs::path csvPath =
                    outputDir / (prefix + std::string(name(method)) + suffix + ".csv");
                std::ofstream csv(csvPath, std::ios::trunc);
                if (!csv) throw std::runtime_error("Unable to write sweep CSV: " + csvPath.string());
                writeSweepCsv(profile, csv);
                const fs::path summaryPath =
                    outputDir / (prefix + "summary-" + std::string(name(method)) + suffix + ".csv");
                std::ofstream summaryCsv(summaryPath, std::ios::trunc);
                if (!summaryCsv)
                    throw std::runtime_error("Unable to write sweep summary CSV: " + summaryPath.string());
                writeSweepSummaryCsv(profile, summaryCsv);
                std::cout << "CSV: " << csvPath.string() << '\n';
                std::cout << "Summary: " << summaryPath.string() << '\n';
                continue;
            }
            const auto comparison = compareSweepToMesh(settings, method, true, placement);
            printSweepComparison(comparison, std::cout);
            const fs::path csvPath = outputDir / (prefix + std::string(name(method)) + suffix + ".csv");
            std::ofstream csv(csvPath, std::ios::trunc);
            if (!csv) throw std::runtime_error("Unable to write sweep CSV: " + csvPath.string());
            writeSweepCsv(comparison, csv);
            std::cout << "CSV: " << csvPath.string() << '\n';
        }
        std::cout.flush();
    }
    std::cout << "Sweep " << (backends.size() == 1 ? "measurement" : "comparison") << " finished.\n";
}

// Memory benchmark entry (--memory-test).
//
// One backend, one invoker count: build the clipmap once from a fresh planet and
// report what the terrain occupies. Two independent quantities, selected with
// --memory-kind:
//   voxel  the sample storage only: unique chunk field payloads plus the
//          world-wide TileQuant/TileAdaptive palettes exactly once. No colliders, no
//          meshes, no chunk table. This is the number that compares backends.
//   mesh   the Marching Cubes output only: sum of every chunk's meshMemoryBytes()
//          (indexed vertices + indices), with triangle and vertex counts so the
//          bytes per triangle can be checked. Backend independent by
//          construction, so a mesh run only needs one backend.
// Content sharing is reported next to the size: for HashDAG the unique payloads
// and branches against the references interned for them, for TileQuant the
// palette tiles against the build references. That is the dedup rate.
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
    std::size_t chunkFieldBytes{}, sharedFieldBytes{}, dagIndexBytes{};
    std::size_t rowBytes{};
    std::size_t meshBytes{}, triangles{}, vertices{};
    std::size_t sharedBricks{}, sharedReferences{};
    std::size_t dagFields{}, dagFieldReferences{}, dagBranches{}, dagBranchReferences{};
    std::size_t metadataBytes{};
    double buildMs{};
    ProcessMemory process;

    std::size_t voxelBytes() const { return chunkFieldBytes + sharedFieldBytes + dagIndexBytes; }
    // Unique payloads against the references that asked for them. A world DAG
    // interns chunk fields for every adaptive-layout backend, TileAdaptive
    // included, so its field counts are the ones that show content sharing.
    std::size_t uniquePayloads() const { return dagFields ? dagFields : sharedBricks; }
    std::size_t payloadReferences() const { return dagFields ? dagFieldReferences : sharedReferences; }
};

MemoryRow measureMemory(const Options& opts, Method method, int invokers, bool storageOnly) {
    Planet planet(opts.seed, opts.terrain);
    World world(planet, method, opts.morton, opts.voxelDensity, {}, opts.dagEncoding, opts.sdfThreads);
    world.setClipmapEnabled(clipmapMethod(method));
    world.setLod0Cells(opts.lod0Cells);
    world.setStorageOnly(storageOnly);
    // Viewer spawn points, the same distribution --resident-casts uses.
    auto sources = invokerPositions(planet, invokers, 0);
    for (std::size_t i = 0; i < sources.size(); ++i)
        sources[i] = planet.surface(initialInvokerDirection(i, opts.seed));
    const Vec camera = replayCamera(sources.front(), 0);

    MemoryRow row;
    row.method = method;
    row.invokers = invokers;
    const auto timer = Clock::now();
    world.update(sources, true, camera);
    row.buildMs = milliseconds(timer);

    if (const TerrainDag* dag = world.terrainDag()) {
        // DAG payloads and branches are content shared: count them once, not
        // once per chunk that aliases them.
        row.chunkFieldBytes = dag->fieldBytes();
        row.dagIndexBytes = dag->indexBytes();
        row.dagFields = dag->fieldCount();
        row.dagFieldReferences = dag->fieldReferences();
        row.dagBranches = dag->branchCount();
        row.dagBranchReferences = dag->branchReferences();
        row.chunks = world.chunks.size();
        for (const auto& entry : world.chunks) if (entry.second->lod == 0) ++row.lod0Chunks;
    } else {
        for (const auto& entry : world.chunks) {
            const Chunk& chunk = *entry.second;
            if (chunk.field) row.chunkFieldBytes += chunk.field->bytes();
            if (chunk.lod == 0) ++row.lod0Chunks;
        }
        row.chunks = world.chunks.size();
    }
    for (const auto& entry : world.chunks) {
        const Chunk& chunk = *entry.second;
        // Narrow-band row mask: counted per chunk, never shared, so it lands in
        // neither the field bytes nor the palette. Resident snapshots include it.
        row.rowBytes += chunk.rows.capacity() * sizeof(CellRow);
        row.meshBytes += chunk.meshMemoryBytes();
        row.triangles += chunk.triangleCount();
        row.vertices += chunk.indexedMesh ? chunk.indexedMesh->vertexCount() : chunk.triangleCount() * 3;
    }
    row.sharedFieldBytes = world.sharedFieldBytes();
    row.sharedBricks = world.sharedFieldBricks();
    row.sharedReferences = world.sharedFieldReferences();
    row.metadataBytes = world.terrainMemory().metadata;
    row.process = processMemory();
    return row;
}

void memoryTest(const Options& opts, const fs::path& outputDir, int kind) {
    const int invokers = opts.memoryInvokers > 0 ? opts.memoryInvokers : opts.invokers;
    const bool wantVoxel = kind != 1, wantMesh = kind != 0;
    const bool storageOnly = !wantMesh;

    fs::create_directories(outputDir);
    const fs::path csvPath = outputDir / "memory-test.csv";
    std::ofstream csv(csvPath, std::ios::trunc);
    if (!csv) throw std::runtime_error("Unable to write memory CSV: " + csvPath.string());
    csv << "scheme,invokers,terrain,seed,global,voxel_density,lod0_cells,chunks,lod0_chunks,"
           "voxel_chunk_bytes,voxel_shared_bytes,dag_index_bytes,row_bytes,voxel_bytes,voxel_bytes_per_chunk,"
           "unique_payloads,payload_references,payload_dedup_pct,"
           "dag_branches,dag_branch_references,dag_branch_dedup_pct,"
           "mesh_bytes,triangles,vertices,mesh_bytes_per_triangle,build_ms,"
           "process_working_set_bytes,process_peak_working_set_bytes,process_private_bytes\n";

    std::cout << "Memory per backend (terrain " << name(opts.terrain) << ", LOD0 spacing " << opts.voxelDensity
              << " m, range " << opts.lod0Cells << " cells/edge, " << invokers << " invokers, seed " << opts.seed
              << ", measuring " << (wantVoxel && wantMesh ? "voxel + mesh" : wantVoxel ? "voxel only" : "mesh only")
              << "):\n" << std::flush;
    std::cout << std::left << std::setw(10) << "scheme" << std::right << std::setw(9) << "invokers"
              << std::setw(9) << "chunks" << std::setw(7) << "lod0";
    if (wantVoxel) std::cout << std::setw(11) << "voxel_MiB" << std::setw(12) << "chunk_MiB" << std::setw(10) << "shared_MiB"
                             << std::setw(9) << "rows_MiB" << std::setw(9) << "dedup%";
    if (wantMesh) std::cout << std::setw(11) << "mesh_MiB" << std::setw(11) << "triangles" << std::setw(10) << "B/tri";
    std::cout << std::setw(11) << "build_ms" << '\n' << std::flush;

    for (Method method : opts.methods) {
        resetTileAdaptiveReport();
        const MemoryRow row = measureMemory(opts, method, invokers, storageOnly);
        const double voxelMib = double(row.voxelBytes()) / 1048576.0;
        const double meshMib = double(row.meshBytes) / 1048576.0;
        const double perChunk = row.chunks ? double(row.voxelBytes()) / 1024.0 / double(row.chunks) : 0.0;
        const double perTriangle = row.triangles ? double(row.meshBytes) / double(row.triangles) : 0.0;
        const std::size_t unique = row.uniquePayloads(), references = row.payloadReferences();
        const double payloadDedup = references ? 100.0 * (1.0 - double(unique) / double(references)) : 0.0;
        const double branchDedup = row.dagBranchReferences
            ? 100.0 * (1.0 - double(row.dagBranches) / double(row.dagBranchReferences)) : 0.0;

        csv << name(method) << ',' << invokers << ',' << name(opts.terrain) << ',' << opts.seed << ",1,"
            << opts.voxelDensity << ',' << opts.lod0Cells << ','
            << row.chunks << ',' << row.lod0Chunks << ','
            << row.chunkFieldBytes << ',' << row.sharedFieldBytes << ',' << row.dagIndexBytes << ','
            << row.rowBytes << ',' << row.voxelBytes() << ',' << perChunk << ','
            << unique << ',' << references << ',' << payloadDedup << ','
            << row.dagBranches << ',' << row.dagBranchReferences << ',' << branchDedup << ','
            << row.meshBytes << ',' << row.triangles << ',' << row.vertices << ',' << perTriangle << ','
            << row.buildMs << ',' << row.process.workingSet << ',' << row.process.peakWorkingSet << ','
            << row.process.privateBytes << '\n';
        csv.flush();

        std::cout << std::left << std::setw(10) << name(method) << std::right << std::setw(9) << invokers
                  << std::setw(9) << row.chunks << std::setw(7) << row.lod0Chunks << std::fixed;
        if (wantVoxel) {
            std::cout << std::setw(11) << std::setprecision(1) << voxelMib
                      << std::setw(12) << double(row.chunkFieldBytes) / 1048576.0
                      << std::setw(10) << double(row.sharedFieldBytes + row.dagIndexBytes) / 1048576.0
                      << std::setw(9) << double(row.rowBytes) / 1048576.0
                      << std::setw(9) << std::setprecision(2) << payloadDedup;
        }
        if (wantMesh) {
            std::cout << std::setw(11) << std::setprecision(1) << meshMib << std::setw(11) << row.triangles
                      << std::setw(10) << std::setprecision(1) << perTriangle;
        }
        std::cout << std::setw(11) << std::setprecision(0) << row.buildMs << '\n';
        if (wantVoxel && references > 0)
            std::cout << "           payloads: " << unique << " unique from " << references << " references ("
                      << std::setprecision(2) << double(references) / double(std::max<std::size_t>(1, unique))
                      << "x reuse, " << std::setprecision(1) << payloadDedup << "% dedup)\n";
        if (wantVoxel && row.dagBranchReferences > 0)
            std::cout << "           branches: " << row.dagBranches << " unique from " << row.dagBranchReferences
                      << " interned (" << std::setprecision(2)
                      << double(row.dagBranchReferences) / double(std::max<std::size_t>(1, row.dagBranches))
                      << "x reuse, " << std::setprecision(1) << branchDedup << "% dedup)\n";
        if (wantVoxel && method == Method::TileAdaptive) {
            const TileAdaptiveReport adaptive = tileAdaptiveReport();
            if (adaptive.bricks > 0) {
                const auto share = [](std::size_t n, std::size_t total) {
                    return total ? 100.0 * double(n) / double(total) : 0.0;
                };
                const std::size_t halves = adaptive.halfStride4 + adaptive.halfStride2 + adaptive.halfExact +
                                           adaptive.splitHalves;
                const std::size_t plates = adaptive.plateStride2 + adaptive.plateStride1;
                std::cout << "           adaptive: " << adaptive.bricks << " band bricks, " << adaptive.uniformBricks
                          << " folded to one constant; halves " << halves << " -> stride4 "
                          << adaptive.halfStride4 << " (" << std::setprecision(1) << share(adaptive.halfStride4, halves)
                          << "%), stride2 " << adaptive.halfStride2 << " (" << share(adaptive.halfStride2, halves)
                          << "%), exact " << adaptive.halfExact << " (" << share(adaptive.halfExact, halves)
                          << "%), split " << adaptive.splitHalves << " (" << share(adaptive.splitHalves, halves)
                          << "%); plates " << plates << " -> stride2 " << adaptive.plateStride2 << " ("
                          << share(adaptive.plateStride2, plates) << "%), stride1 " << adaptive.plateStride1 << " ("
                          << share(adaptive.plateStride1, plates) << "%); nodes " << adaptive.nodes << ", roots "
                          << adaptive.roots << ", constants " << adaptive.constants << '\n';
            }
        }
        std::cout << "           process working set " << std::setprecision(1)
                  << double(row.process.workingSet) / 1048576.0 << " MiB (peak "
                  << double(row.process.peakWorkingSet) / 1048576.0 << " MiB, private "
                  << double(row.process.privateBytes) / 1048576.0 << " MiB); terrain accounts for "
                  << std::setprecision(1) << double(row.voxelBytes() + row.meshBytes) / 1048576.0 << " MiB ("
                  << perChunk << " KiB/chunk)\n" << std::flush;
    }
    csv.close();
    std::cout << "voxel = unique chunk field bytes + world palette + HashDAG index.  mesh = indexed Marching Cubes,"
                 " backend independent.\n" << "CSV: " << csvPath.string() << '\n' << "Memory measurement finished.\n";
}

}  // namespace
}  // namespace voxel

int main(int argc, char** argv) {
    using namespace voxel;
    try {
        auto opts = options(argc, argv);
        if (opts.sweepTest) {
            // Silent options fall back to the sweep defaults; anything the command
            // line set explicitly wins. One frame and two casts per invoker per
            // frame keeps a default run short: at 21 shapes per invoker per frame one
            // frame produces 2 fast backends and is a good absolute-speed reference.
            if (!opts.terrainGiven) opts.terrain = TerrainPreset::Volcanic;
            if (!opts.densityGiven) opts.voxelDensity = 0.5;
            if (!opts.invokersGiven) opts.invokers = 500;
            if (!opts.shapesGiven) opts.shapesPerInvoker = 2;
            if (!opts.framesGiven) opts.frames = 1;
        }
        if (opts.help) { help(); return 0; }
        if (opts.selfTest || opts.selfTestGlobal || opts.sweepTest) {
            if (opts.selfTest) selfTest();
            if (opts.selfTestGlobal) selfTestGlobalTerrain();
            if (opts.sweepTest) sweepTest(opts, opts.sweepStress, opts.sweepBackend, opts.output);
            return 0;
        }
        fs::create_directories(opts.output);
        if (opts.navFrom) return runNavigation(opts);
        if (opts.memoryTest) {
            memoryTest(opts, opts.output, opts.memoryKind);
            return 0;
        }
        auto settings = createFile(opts.output / "settings.txt");
        settings << "voxel_density=" << opts.voxelDensity << '\n'
                 << "finest_spacing_m=" << chunkSize / fineCells * opts.voxelDensity << '\n'
                 << "lod0_cells_per_edge=" << opts.lod0Cells << '\n'
                 << "lod0_side_m=" << lodSideLength(opts.lod0Cells, voxelDensityShift(opts.voxelDensity)) << '\n'
                 << "lod0_half_extent_m=" << lodSideLength(opts.lod0Cells, voxelDensityShift(opts.voxelDensity)) / 2 << '\n'
                 << "planet_radius_m=" << planetRadius << '\n'
                 << "terrain=" << name(opts.terrain) << '\n'
                 << "dag_encoding=" << name(opts.dagEncoding) << '\n'
                 << "sdf_threads_requested=" << opts.sdfThreads << '\n'
                 << "resident_dag_moves=" << opts.residentDagMoves << '\n'
                 << "resident_dag_casts=" << opts.residentDagCasts << '\n'
                 << "seed=" << opts.seed << '\n'
                 << "resident_casts=" << opts.residentCasts << '\n'
                 << "near_cast_span_m=" << opts.castSpan.value_or(opts.lod0Cells * opts.voxelDensity) << '\n'
                 << "compare_mesh_bvh=" << opts.compareMesh << '\n'
                 << "clipmap=" << (opts.compareTerrain ? "compare" : opts.clipmap.value_or(true) ? "on" : "off") << '\n';
        std::cout << "LOD0 spacing " << opts.voxelDensity << " meters; range " << opts.lod0Cells
                  << " cells/edge, nominal side " << opts.lod0Cells * opts.voxelDensity << " meters\n";
        if (opts.residentDagMoves) {
            runResidentDagMoves(opts);
            return 0;
        }
        auto frames = createFile(opts.output / "frames.csv");
        auto summary = createFile(opts.output / "summary.csv");
        auto streaming = createFile(opts.output / "streaming.csv");
        auto bench = createFile(opts.output / "benchmark.csv");
        bench << "scheme,global,chunks,render_tris,collision_proxies,field_bytes,physics_bytes,mesh_bytes,"
                 "total_bytes,metadata_bytes,aabb_bytes,built_chunks,removed_chunks,added_tris,removed_tris,"
                 "initial_ms,update_count,update_total_ms,update_avg_ms,lod_chunks,lod_tris\n";
        std::ofstream capsuleReport;
        if (opts.capsuleStress) {
            capsuleReport = createFile(opts.output / "capsule-cases.csv");
            capsuleReport << "scheme,scenario,queries,hits,initial,unresolved,p50_us,p95_us,p99_us,"
                             "vs_mesh_mismatch,paired_hits,vs_mesh_toi_p95_m\n";
        }
        frames << "scheme,frame,update_ms,select_ms,sample_ms,storage_ms,render_mesh_ms,register_remove_ms,built,removed,";
        for (int lod = 0; lod < voxel::lodCount; ++lod) frames << "lod" << lod << ',';
        frames << "field_bytes,physics_static_bytes,render_mesh_bytes,step_ms,terrain_contacts,"
                  "scheduled,window_visits,changed_owners,metadata_bytes,resident_terrain_bytes,staged_terrain_bytes,clipmap,dag_index_ms,"
                  "reused_lod_samples,mesh_aabb_bytes\n";
        streaming << "scheme,seed,actor_invokers,camera_invokers,global,initial_ms,scheduled_updates,changed_updates,"
                     "changed_p50_ms,changed_p95_ms,changed_max_ms,changed_select_p95_ms,unchanged_p95_ms,"
                     "built,removed,window_visits,changed_owners,peak_resident_bytes,estimated_peak_overlap_bytes,"
                     "peak_staged_bytes,peak_field_bytes,peak_mesh_bytes,peak_collision_bytes,clipmap,"
                     "changed_sample_storage_cpu_p95_ms,changed_dag_index_p95_ms\n";
        summary << "scheme,query,layout,seed,frames,invokers,bodies,global,warmup,stream_every,queries,hits,initial,unresolved,"
                   "vs_mesh_mismatch,paired_hits,vs_mesh_toi_p95_m,p50_us,p95_us,p99_us,queries_per_second,initial_ms,update_p95_ms,step_p50_ms,"
                   "step_p95_ms,step_p99_ms,peak_collision_bytes,stream_built,stream_removed,max_terrain_contacts,body_centers_below_analytic,"
                   "vs_first_field_different,clipmap,vs_first_field_state_different,vs_first_field_initial_different,"
                   "vs_first_field_paired_toi_max_m\n";
        std::optional<QueryResults> reference, fieldReference;
        std::cout << std::fixed << std::setprecision(3);
        for (Method method : opts.methods) {
            auto result = run(opts, method, frames, summary, streaming, reference ? &*reference : nullptr,
                              fieldReference ? &*fieldReference : nullptr,
                              opts.capsuleStress ? &capsuleReport : nullptr, &bench);
            if (method == Method::Mesh) reference = std::move(result);
            else if (!fieldReference) fieldReference = std::move(result);
        }
        frames.close();
        summary.close();
        streaming.close();
        bench.close();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
