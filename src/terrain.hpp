#pragma once

#include "grid_density.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string_view>
#include <tuple>
#include <vector>

namespace voxel {

using Clock = std::chrono::steady_clock;
inline double milliseconds(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

struct Vec {
    double x{}, y{}, z{};
    double operator[](int axis) const { return axis == 0 ? x : axis == 1 ? y : z; }
    double& operator[](int axis) { return axis == 0 ? x : axis == 1 ? y : z; }
};
inline Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec operator-(Vec a, Vec b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec operator*(Vec a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec operator/(Vec a, double s) { return a * (1.0 / s); }
inline double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec cross(Vec a, Vec b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(Vec a) { return std::sqrt(dot(a, a)); }
inline Vec unit(Vec a, Vec fallback = {0, 0, 1}) {
    const double size = length(a);
    return size > 1e-10 ? a / size : fallback;
}
inline Vec min(Vec a, Vec b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
inline Vec max(Vec a, Vec b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }
inline Vec abs(Vec a) { return {std::abs(a.x), std::abs(a.y), std::abs(a.z)}; }
inline Vec splat(double a) { return {a, a, a}; }

struct Box {
    Vec lo, hi;
    bool contains(Vec v) const {
        return v.x >= lo.x && v.y >= lo.y && v.z >= lo.z && v.x <= hi.x && v.y <= hi.y && v.z <= hi.z;
    }
    Box expanded(Vec by) const { return {lo - by, hi + by}; }
    Vec center() const { return (lo + hi) * 0.5; }
    Vec clamp(Vec p) const { return max(lo, min(hi, p)); }
};
bool clip(Box box, Vec start, Vec delta, double& first, double& last);

// World distances are meters. CPU positions, directions and transforms use Vec/double.
constexpr double planetRadius = 6371000.0;
enum class TerrainPreset { Classic, Mars, Volcanic, Ecology };
constexpr std::array terrainPresets{TerrainPreset::Classic, TerrainPreset::Mars, TerrainPreset::Volcanic, TerrainPreset::Ecology};
struct TerrainElevationRange { double lower, upper; };
constexpr TerrainElevationRange elevationRange(TerrainPreset preset) {
    switch (preset) {
        case TerrainPreset::Mars: return {-4700, 3400};
        case TerrainPreset::Volcanic: return {-4000, 5200};
        case TerrainPreset::Ecology: return {-2000, 10500};
        default: return {-1000, 1000};
    }
}
const char* name(TerrainPreset preset);
TerrainPreset parseTerrainPreset(std::string_view value);
constexpr int fineCells = 32;
constexpr double chunkSize = double(fineCells); // 1x is one meter per LOD0 cell.
constexpr int fieldRootLevel() {
    int level = 0;
    double extent = chunkSize;
    while (extent < planetRadius + 1000) { extent *= 2; ++level; }
    return level;
}
constexpr int rootLevel = fieldRootLevel();
constexpr int lodCount = rootLevel + 8; // Includes the 0.0625m grid and full-field fallback windows.
constexpr double fieldSideLength = chunkSize * (1u << (rootLevel + 1));
static_assert(planetRadius + elevationRange(TerrainPreset::Ecology).upper < fieldSideLength / 2);
inline double gridChunkSize(int densityShift) { return std::ldexp(chunkSize, densityShift); }
inline double gridSpacing(int densityShift) { return std::ldexp(1.0, densityShift); }
constexpr int gridRootLevel(int densityShift) { return rootLevel - densityShift; }
constexpr std::uint32_t fieldCellsPerAxis(int densityShift) { return fineCells * (1u << (gridRootLevel(densityShift) + 1)); }
constexpr std::uint32_t defaultLod0Cells = 128;
constexpr bool validLod0Cells(std::uint32_t cells) {
    return cells >= fineCells && (cells & (cells - 1)) == 0 && cells < fieldCellsPerAxis(1);
}
template<class Text> std::uint32_t parseLod0Cells(const Text& text) {
    try {
        if (text.empty()) throw std::invalid_argument("empty range");
        for (auto c : text) if (c < '0' || c > '9') throw std::invalid_argument("noninteger range");
        const auto value = std::stoull(text);
        if (value <= UINT32_MAX && validLod0Cells(std::uint32_t(value))) return std::uint32_t(value);
    } catch (const std::exception&) {}
    throw std::invalid_argument("--lod0-range requires a power-of-two cell count per edge, at least 32 and smaller than 8388608");
}
inline double lodSideLength(std::uint32_t cells, int densityShift, int lod = 0) {
    return std::ldexp(double(cells) * gridSpacing(densityShift), lod);
}
// The fallback radius must reach the opposite edge even from an off-center invoker.
inline int lodWindowCount(std::uint32_t cells, int densityShift = 0) {
    if (!validLod0Cells(cells)) return 0;
    int count = 0;
    for (double radius = lodSideLength(cells, densityShift) / 2; radius < fieldSideLength; radius *= 2) ++count;
    return count;
}
constexpr float background = 2400.0f;

struct Key {
    int x{}, y{}, z{};
    // Lower corner in base-chunk units; side length is chunkSize * 2^level.
    int level{};
    int densityShift{};
    int operator[](int axis) const { return axis == 0 ? x : axis == 1 ? y : z; }
    int& operator[](int axis) { return axis == 0 ? x : axis == 1 ? y : z; }
    bool operator==(Key b) const { return x == b.x && y == b.y && z == b.z && level == b.level && densityShift == b.densityShift; }
    bool operator<(Key b) const { return std::tie(densityShift, level, x, y, z) < std::tie(b.densityShift, b.level, b.x, b.y, b.z); }
};
inline Vec asVec(Key key) { return {double(key.x), double(key.y), double(key.z)}; }
// Global bricks keep 32 cells per edge at every level. Local benchmark bricks
// can still hold a lower-resolution field inside a fixed base-chunk box.
inline int chunkCells(Key key, int lod) { return fineCells >> (lod - key.level); }
Key keyAt(Vec p, int densityShift = 0);
Box bounds(Key key);
bool intersectsPlanetShell(Key key, TerrainElevationRange range = elevationRange(TerrainPreset::Classic));

struct PlanetSurfaceSample { double elevation; Vec normal; double craterMaterial; };
enum class Biome { Grassland, Forest, Snow, Desert, Gobi };
constexpr std::array biomes{Biome::Grassland, Biome::Forest, Biome::Snow, Biome::Desert, Biome::Gobi};
const char* name(Biome biome);
struct EcologyClimate {
    double temperature, moisture, rock, elevation, snowline;
    Biome biome() const;
};
struct AlpineRegion {
    struct Summit {
        double x,y,across,along,relief,shear;
        double crestCos{},crestSin{},glacial{};
    };
    struct Divide {
        double x,y,dx,dy,invLengthSquared,invWidth,reliefA,reliefB,bend;
        double minX,maxX,minY,maxY;
    };
    static constexpr double reach = 29400;
    static constexpr int drainageCells = 64;
    static constexpr int incisionCells = drainageCells * 3;
    struct Incision { double depth{}, dx{}, dy{}; };
    struct RockRelief { double height{}, dx{}, dy{}; };
    Vec up, across, along;
    double phase{}, span{1}, floor{690}, bend{1350};
    std::array<Summit,14> summits{};
    unsigned summitCount{};
    std::array<Divide,12> divides{};
    unsigned divideCount{};
    std::vector<std::uint8_t> incision;
    std::vector<std::array<std::int8_t,3>> drainageFlow;
    std::vector<std::uint8_t> reliefErrors;
    Vec drainagePoint(int x, int y) const;
    using ReliefSamples = std::array<float, drainageCells * drainageCells>;
    void routeDrainage(const std::array<double, (drainageCells + 1) * (drainageCells + 1)>& heights,
                       const ReliefSamples* subcellRelief = nullptr);
    Incision sampleIncision(double x, double y, double spacing, bool gradient) const;
    Incision sampleRills(double x, double y, double spacing, bool gradient, double fieldSpacing=0) const;
    RockRelief sampleJointedRock(double x, double y, double spacing, bool gradient, double fieldSpacing=0) const;
    double reliefError(double x, double y, double radius) const;
    Vec direction(double x, double y) const;
    double canyonCenter(double y) const;
    double canyonFloor(double y) const;
};
struct VegetationElevationBands {
    double tree, shrub, grass, scree, stone;
};
VegetationElevationBands vegetationElevationBands(EcologyClimate climate, double height);

class Planet {
public:
    explicit Planet(std::uint64_t seed, TerrainPreset preset = TerrainPreset::Classic);
    TerrainPreset preset() const { return preset_; }
    std::uint64_t seed() const { return seed_; }
    TerrainElevationRange elevationRange() const { return voxel::elevationRange(preset_); }
    double elevation(Vec direction) const;
    PlanetSurfaceSample sampleSurface(Vec direction, double spacing = 0, bool sampleNormal = true) const;
    EcologyClimate climate(Vec direction, double elevation) const;
    double vegetationClustering(Vec direction) const;
    Vec ecologySite(Biome biome) const { return ecologySites_[std::size_t(biome)]; }
    const AlpineRegion& alpineRegion() const { return alpineRegions_.at(alpineLookout_); }
    const std::vector<AlpineRegion>& alpineRegions() const { return alpineRegions_; }
    const AlpineRegion* alpineRegionNear(Vec direction, double range, bool withinProvince = false) const;
    double alpineDetail(Vec center, double radius) const;
    double sdfVariation(Vec center, double radius) const;
    float sdf(Vec p,double fieldSpacing=0) const;
    bool mayContainSurface(Box box) const;
    Vec surface(Vec direction) const { return direction * (planetRadius + elevation(direction)); }
    Vec invokerDirection(int index, double frame) const;
private:
    struct Crater { Vec axis; double width, depth, rim; };
    struct Impact { Vec axis, along; double width, depth, rim, peak; };
    template<bool withGradient> double sampleElevation(Vec direction, Vec& gradient) const;
    template<bool withGradient> double sampleGeology(Vec direction, Vec& gradient, double* craterMaterial, double spacing,
                                                     double fieldSpacing=0) const;
    template<bool withGradient> double geologyNoise(Vec p, Vec& gradient, unsigned layer) const;
    void buildGeology(std::uint64_t seed);
    TerrainPreset preset_;
    std::uint64_t seed_;
    std::vector<Crater> craters_;
    std::array<std::vector<std::size_t>, 8> craterOctants_;
    std::array<double, 3> phase_{};
    std::vector<Impact> impacts_;
    std::vector<unsigned> impactOffsets_, impactIndices_;
    std::vector<float> noise_;
    std::uint32_t craterSeed_{};
    std::uint64_t geologyGeneration_{};
    std::array<Vec, biomes.size()> ecologySites_{};
    std::vector<AlpineRegion> alpineRegions_;
    std::vector<unsigned> alpineOffsets_, alpineIndices_;
    std::size_t alpineLookout_{};
};


enum class Method { Mesh, Grid, Dag, Vdb };
const char* name(Method method);
enum class DagEncoding { Svdag, Ssvdag, Scomdag };
inline const char* name(DagEncoding encoding) {
    switch (encoding) {
        case DagEncoding::Svdag: return "svdag";
        case DagEncoding::Ssvdag: return "ssvdag";
        case DagEncoding::Scomdag: return "scomdag";
    }
    return "unknown";
}
constexpr float scomDistanceStep = 1.0f / 2048;
// Use one world-space lattice at every LOD so cached samples can be reused
// directly. Leave zero and sign classification intact.
inline float scomDistance(float value) {
    if (value == 0 || !(std::abs(value) <= 1.0f)) return value;
    const auto code = std::max(1, int(std::abs(value) / scomDistanceStep + 0.5f));
    return std::copysign(code * scomDistanceStep, value);
}

class Storage {
public:
    virtual ~Storage() = default;
    virtual float get(int x, int y, int z) const = 0;
    // A signed infinity denotes a certified sign with no cached exact sample.
    virtual float cachedSample(int x, int y, int z) const { return get(x, y, z); }
    virtual std::array<float, 8> corners(Key index) const;
    virtual std::size_t bytes() const = 0;
    virtual std::size_t relativeTileCount() const { return 0; }
};
std::unique_ptr<Storage> makeStorage(Method method, int count, const std::vector<float>& values,
                                     bool morton, double spacing, Vec origin, const Planet* deferred = nullptr,
                                     DagEncoding encoding = DagEncoding::Svdag);
std::size_t dagFieldHash(const Storage& field);
bool sameDagField(const Storage& a, const Storage& b);
bool isSampledDagField(const Storage& field);

struct Cell {
    Vec origin;
    double spacing;
    std::array<float, 8> values;
    double value(Vec p) const;
    Vec gradient(Vec p) const;
    double minimum() const { return *std::min_element(values.begin(), values.end()); }
    double maximum() const { return *std::max_element(values.begin(), values.end()); }
};

struct Triangle { std::array<Vec, 3> vertices; };
struct CellRow { std::uint32_t surface{}, solid{}; };
struct InteriorMeshSpan { std::uint32_t row{}, first{}, count{}; };
struct IndexedMesh {
    // Each regular vertex keeps two lattice coordinates and one exact double.
    // Seam vertices that cannot use this encoding are stored in vertices.
    struct PackedVertex { std::uint32_t coordinates, lowBits, highBits; };
    std::vector<Vec> vertices;
    std::vector<PackedVertex> packedVertices;
    std::vector<std::array<std::uint32_t, 3>> indices;
    std::vector<std::array<std::uint16_t, 3>> smallIndices;
    static constexpr std::size_t trianglesPerRayGroup = 64;
    std::vector<Box> rayGroups;
    std::size_t vertexCount() const { return packedVertices.empty() ? vertices.size() : packedVertices.size(); }
    std::size_t triangleCount() const { return smallIndices.empty() ? indices.size() : smallIndices.size(); }
    std::array<std::uint32_t, 3> triangleIndices(std::size_t i) const {
        if (smallIndices.empty()) return indices[i];
        return {smallIndices[i][0], smallIndices[i][1], smallIndices[i][2]};
    }
    Vec vertexAt(std::size_t i, Vec origin, double spacing) const;
    std::size_t bytes() const;
};
struct Chunk {
    Key key;
    int lod;
    int cells;
    Box box;
    double spacing;
    std::array<int, 27> neighborhood;
    std::shared_ptr<const Storage> field;
    // Mutable construction buffer; published geometry is read through
    // triangles()/triangleAt(), which also support lossless indexed storage.
    std::vector<Triangle> mesh;
    std::optional<Box> surfaceBounds;
    std::vector<CellRow> rows;
    std::size_t fieldBytes{};
    double certifiedDistance{};
    std::uint64_t revision{}; // Published geometry generation for cached ground queries.
    std::vector<InteriorMeshSpan> interiorMesh{};
    bool interiorMeshValid{};
    std::unique_ptr<IndexedMesh> indexedMesh;
    std::size_t triangleCount() const { return indexedMesh ? indexedMesh->triangleCount() : mesh.size(); }
    bool meshEmpty() const { return triangleCount() == 0; }
    Triangle triangleAt(std::size_t i) const {
        if (!indexedMesh) return mesh[i];
        const auto index = indexedMesh->triangleIndices(i);
        const auto vertex = [&](std::uint32_t id) { return indexedMesh->vertexAt(id, box.lo, spacing); };
        return {{vertex(index[0]), vertex(index[1]), vertex(index[2])}};
    }
    struct TriangleRange {
        const Chunk* chunk;
        struct Iterator {
            const Chunk* chunk; std::size_t index;
            Triangle operator*() const { return chunk->triangleAt(index); }
            Iterator& operator++() { ++index; return *this; }
            bool operator!=(const Iterator& other) const { return chunk != other.chunk || index != other.index; }
        };
        Iterator begin() const { return {chunk, 0}; }
        Iterator end() const { return {chunk, chunk->triangleCount()}; }
    };
    TriangleRange triangles() const { return {this}; }
    std::size_t meshMemoryBytes() const {
        return mesh.capacity() * sizeof(Triangle) + interiorMesh.capacity() * sizeof(InteriorMeshSpan)
            + (indexedMesh ? indexedMesh->bytes() : 0);
    }
    void indexMesh(bool compact = false);
    const CellRow& row(int y, int z) const { return rows[rows.size() == 1 ? 0 : std::size_t(z) * cells + y]; }
    Cell cell(Key index) const;
    Cell cell(Key index, const Storage& storage) const;
    Cell cellAt(Vec p) const;
    Key cellIndex(Vec p) const;
};

struct BuildStats {
    double sampleMs{}, storageMs{}, meshMs{};
    int built{}, removed{};
    std::size_t reusedTriangles{};
    std::size_t reusedLodSamples{};
    std::size_t deferredSamples{};
};

using Layout = std::map<Key, int>;
struct ClipmapWindow {
    std::size_t invoker;
    int lod;
    Box box;
    bool enabled{true};
};
struct ClipmapSlab { Box box; int lod; };
struct LodSource {
    Vec center;
    int minimumLod;
    bool centerOnly;
    Vec lead{};
    bool lookDetail{};
    bool operator==(const LodSource& other) const {
        return center.x == other.center.x && center.y == other.center.y && center.z == other.center.z &&
            minimumLod == other.minimumLod && centerOnly == other.centerOnly && lookDetail==other.lookDetail &&
            lead.x == other.lead.x && lead.y == other.lead.y && lead.z == other.lead.z;
    }
};
inline int layoutDensityShift(const Layout& layout) { return layout.empty() ? 0 : layout.begin()->first.densityShift; }
Layout planetLayout(const std::vector<Vec>& invokers, std::size_t* visits = nullptr, int densityShift = 0,
                    std::uint32_t lod0Cells = defaultLod0Cells);
std::set<Key> updatePlanetLayout(Layout& ideal, Layout& balanced, const std::vector<ClipmapWindow>& windows,
                                 const std::vector<ClipmapSlab>& dirty, int densityShift, bool rebuild, std::size_t& visits,
                                 TerrainElevationRange range = elevationRange(TerrainPreset::Classic), const Planet* planet = nullptr);
class AdaptiveLayout {
public:
    AdaptiveLayout(const Planet& planet, const std::vector<LodSource>& sources,
                   int densityShift, std::uint32_t lod0Cells, std::size_t& visits, bool rolling = false);
    const Layout& leaves() const { return leaves_; }
    std::optional<Key> leafAt(Vec point) const;
    std::array<int, 27> neighborhood(Key key) const;
private:
    friend class TerrainDag;
    struct Leaf { Key key; std::size_t index; };
    std::optional<Leaf> locate(Key point) const;
    std::size_t split(std::size_t index);
    int densityShift_;
    int rootLevel_;
    std::vector<std::size_t> firstChild_;
    Layout leaves_;
    std::vector<std::size_t> leafIndices_;
};
std::optional<Key> leafAt(const Layout& layout, Vec point);
std::vector<Key> intersectingLeaves(const Layout& layout, Box box);
Layout selectChunks(const std::vector<Vec>& invokers, bool global, int densityShift = 0);
std::array<int, 27> neighborhood(const Layout& layout, Key key);
std::uint64_t newTerrainSamplingEpoch();
class TerrainDag;
// A nonzero epoch may only be shared with the same immutable planet, layout
// and density. Zero gives an isolated cache generation for standalone builds.
std::unique_ptr<Chunk> buildChunk(const Planet& planet, const Layout& layout, Key key,
                                  Method method, bool morton, BuildStats& stats, const Chunk* previous = nullptr,
                                  std::uint64_t samplingEpoch = 0, const AdaptiveLayout* adaptive = nullptr,
                                  const TerrainDag* previousDag = nullptr, DagEncoding encoding = DagEncoding::Svdag);
void meshChunk(Chunk& chunk, bool indexField = true, const Chunk* previous = nullptr);
void indexCollisionCells(Chunk& chunk);

}  // namespace voxel
