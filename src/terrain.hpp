#pragma once

#include "grid_density.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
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
    // Same starting axis as the sinusoid replay, but the angle grows without bound:
    // the invoker keeps advancing in one direction at a constant arc speed, tracing
    // a great circle instead of swinging back to its starting crater. Used by the
    // sweep benchmark, which glides its invokers instead of oscillating them.
    Vec invokerOrbitDirection(int index, double frame, double metersPerFrame) const;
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


// The numeric order is serialized by --scheme and the viewer, so new backends
// are appended rather than inserted.
enum class Method { Mesh, Grid, Dag, Vdb, Brick, Quant, TileQuant, TileAdaptive };
const char* name(Method method);
// HashDAG and TileAdaptive carry their own adaptivity: they are built over the
// global adaptive layout (the same octree the viewer calls "adaptive"), and are
// never streamed through the 3D clipmap windows. Every other backend needs the
// clipmap to pick its LOD levels, so it cannot run in the global layout.
inline bool clipmapMethod(Method method) {
    return method != Method::Dag && method != Method::TileAdaptive;
}

// Shared int16 payload palette for Quant backends.
//
// A brick that carries the narrow band is quantised to 8^3 int16 and resolved
// to a palette slot; the chunk keeps only that slot number per brick, so blocks
// that are byte-identical but built in different chunks share one payload. The
// palette is also the read interface: View is a pointer snapshot into an
// append-only slab arena, so sampling, fieldSweep and raycast resolve a slot
// with two loads, and never take a lock, probe a table or hash a payload while
// querying. Equality is decided once, at build time, by a 128-word signature
// plus a memcmp on signature match; no content hash survives into the query
// path or into the chunk itself.
//
// Granularity: slabs are append-only and addressed by an immutable pointer
// array that doubles when it fills, so a slot id keeps its address for the
// palette's whole life even while other chunks append payloads. That is what
// lets resident chunks keep answering fieldRay/fieldSweep while a background
// build is interning new bricks. Side is the edge of one palette payload, so a
// palette can intern 8^3 bricks (Quant, 1 KiB each) or 2^3 tiles (TileQuant,
// 16 B each) with the same lock free read path and the same slot arena.
template <int Side, class T = std::int16_t, bool CompactIndex = false>
class Palette {
public:
    using Slot = std::uint32_t;
    using Element = T;
    static constexpr int side = Side;
    static constexpr std::size_t volume = std::size_t(side) * side * side;
    static constexpr std::size_t brickBytes = volume * sizeof(T);
    using Payload = std::array<T, volume>;

private:
    // Keep slabs small for adaptive float payloads: those palettes often have
    // few distinct slots, and a large fixed slab wastes more than it saves in
    // pointer-table entries. Preserve the larger slabs for the established
    // brick/tile palettes.
    static constexpr std::size_t slabBricks = side >= 8 ? 32 : brickBytes >= 1024 ? 32
        : brickBytes >= 256 ? 16 : brickBytes >= 64 ? 64 : brickBytes >= 32 ? 256 : 512;
    static constexpr int slabShift = [] {
        int shift = 0;
        for (std::size_t count = slabBricks; count > 1; count >>= 1) ++shift;
        return shift;
    }();
    static_assert((std::size_t(1) << slabShift) == slabBricks);
    struct Slab { std::array<T, slabBricks * volume> values; };

public:
    // Lock-free read handle: one array load plus the brick offset. Trivially
    // copyable, and every slot it can name stays valid across palette growth.
    class View {
    public:
        View() = default;
        const T* block(Slot slot) const {
            return slabs_[std::size_t(slot) >> slabShift]->values.data()
                 + std::size_t(slot & (slabBricks - 1)) * volume;
        }
        T at(Slot slot, std::size_t offset) const { return block(slot)[offset]; }
        void gather(Slot slot, const std::array<std::uint32_t, 8>& offsets,
                    std::array<T, 8>& out) const {
            const T* base = block(slot);
            for (std::size_t i = 0; i < out.size(); ++i) out[i] = base[offsets[i]];
        }
    private:
        friend class Palette;
        explicit View(const Slab* const* slabs) : slabs_(slabs) {}
        const Slab* const* slabs_{};
    };

    // The first slot table exists from construction, so a chunk can capture its
    // View before any brick has been interned.
    Palette() { grow(); }

    // Build-time entry point: returns the slot that already holds this payload,
    // or appends it and returns the new slot.
    Slot intern(const Payload& payload) {
        const std::uint32_t signature = digest(payload.data());
        std::lock_guard<std::mutex> lock(build_);
        if (index_.empty()) {
            index_.assign(minTable, 0);
            if constexpr (CompactIndex) fingerprints_.assign(minTable, 0);
            else signatures_.assign(minTable, 0);
        }
        const std::size_t mask = index_.size() - 1;
        const std::uint8_t tag = fingerprint(signature);
        for (std::size_t i = std::size_t(signature) & mask;; i = (i + 1) & mask) {
            const Slot slotPlusOne = index_[i];
            if (!slotPlusOne) break;
            const bool signatureMatches = CompactIndex ? fingerprints_[i] == tag : signatures_[i] == signature;
            if (signatureMatches && equal(slotPlusOne - 1, payload)) {
                ++hits_;
                return slotPlusOne - 1;
            }
        }
        if ((std::size_t(blocks_) + 1) * 2 > index_.size()) rehash(index_.size() * 2);
        const Slot slot = Slot(blocks_);
        append(payload);
        ++blocks_;
        insert(signature, slot);
        return slot;
    }
    View view() const { return View(table_.load(std::memory_order_acquire)); }
    // Planning entry points: size the probe table (and the append-only slot
    // tables) for an expected number of distinct payloads before a build starts.
    // Growing on demand costs one rehash per doubling, and a rehash keeps the old
    // and the new table alive at the same time, so a chunk that interns thousands
    // of payloads pays a set of those double-resident peaks back to back. Called
    // up front, the same growth becomes a single planned allocation.
    //
    // Both are forecasts, never promises: intern() still grows on demand if the
    // build beats the estimate, and a small estimate is not an error.
    void reserve(std::size_t uniquePayloads) {
        std::lock_guard<std::mutex> lock(build_);
        reserveLocked(uniquePayloads);
    }
    // The same request in the metric the caller actually knows: how many payload
    // references the coming build will hand to intern(). The palette supplies the
    // other half from its own feedback loop: between two calls it knows how many
    // slots it actually grew by, and the caller told it how many references were
    // behind that growth, so the miss rate follows the build stream instead of the
    // run's whole history. Counting palette-level hits would not work here,
    // because a chunk dedupes locally first and only forwards the misses.
    // A dedup-heavy stream therefore reserves little, and rebuilding an identical
    // chunk reserves at most the slots that build really added (none). Before any
    // history exists the granularity's typical rate is used (8^3 bricks ~70%,
    // 2^3 tiles ~30%).
    void reserveForReferences(std::size_t references) {
        std::lock_guard<std::mutex> lock(build_);
        if (plannedRefs_) {
            const double measured = double(std::size_t(blocks_) - plannedBlocks_) / double(plannedRefs_);
            missRate_ = measured > 1.0 ? 1.0 : measured;
        }
        plannedRefs_ = references;
        plannedBlocks_ = std::size_t(blocks_);
        reserveLocked(std::size_t(blocks_) + std::size_t(double(references) * missRate_));
    }
    // Probe table footprint, for the memory reports: slot IDs plus compact
    // fingerprints, separate from the payload slabs and their pointer tables.
    std::size_t indexBytes() const {
        std::lock_guard<std::mutex> lock(build_);
        return index_.capacity() * sizeof(Slot) + (CompactIndex
            ? fingerprints_.capacity() * sizeof(std::uint8_t)
            : signatures_.capacity() * sizeof(std::uint32_t));
    }
    // Unique payloads; identical bricks never occupy two slots.
    std::size_t blockCount() const {
        std::lock_guard<std::mutex> lock(build_);
        return std::size_t(blocks_);
    }
    std::size_t dedupHits() const {
        std::lock_guard<std::mutex> lock(build_);
        return hits_;
    }
    std::size_t bytes() const {
        std::lock_guard<std::mutex> lock(build_);
        const std::size_t slabs = (std::size_t(blocks_) + slabBricks - 1) / slabBricks;
        std::size_t tableBytes = 0;
        for (std::size_t i = 0, capacity = firstCapacity; i < tables_.size(); ++i, capacity *= 2) {
            tableBytes += capacity * sizeof(Slab*);
        }
        return sizeof(*this) + slabs * sizeof(Slab) + tableBytes
             + index_.capacity() * sizeof(Slot) + (CompactIndex
                 ? fingerprints_.capacity() * sizeof(std::uint8_t)
                 : signatures_.capacity() * sizeof(std::uint32_t));
    }

private:
    // Compact palettes keep a byte fingerprint; other palettes retain the full
    // digest so large payloads do not need to be rehashed during table growth.
    static constexpr std::size_t minTable = 256;
    static constexpr std::size_t firstCapacity = 64;

    static std::uint32_t digest(const T* payload) {
        // Payloads are 16 B, 32 B, 108 B or 1 KiB, so the last 8-byte word is
        // padded instead of the size being asserted divisible.
        const auto* bytes = reinterpret_cast<const unsigned char*>(payload);
        std::uint64_t hash = 0x9e3779b97f4a7c15ULL;
        std::size_t i = 0;
        for (; i + sizeof(std::uint64_t) <= brickBytes; i += sizeof(std::uint64_t)) {
            std::uint64_t word;
            std::memcpy(&word, bytes + i, sizeof(word));
            hash = (hash ^ word) * 0xff51afd7ed558ccdULL;
        }
        if (i < brickBytes) {
            std::uint64_t word = 0;
            std::memcpy(&word, bytes + i, brickBytes - i);
            hash = (hash ^ word) * 0xff51afd7ed558ccdULL;
        }
        return std::uint32_t(hash ^ (hash >> 29));
    }
    static std::uint8_t fingerprint(std::uint32_t signature) { return std::uint8_t(signature >> 24); }
    const T* slotData(Slot slot) const {
        const Slab* const* table = table_.load(std::memory_order_relaxed);
        return table[std::size_t(slot) >> slabShift]->values.data()
             + std::size_t(slot & (slabBricks - 1)) * volume;
    }
    bool equal(Slot slot, const Payload& payload) const {
        return std::memcmp(slotData(slot), payload.data(), brickBytes) == 0;
    }
    void append(const Payload& payload) {
        const std::size_t index = std::size_t(blocks_) >> slabShift;
        if (index >= capacity_) grow();
        Slab*& slab = writable_[index];
        if (!slab) {
            arena_.push_back(std::make_unique<Slab>());
            slab = arena_.back().get();
        }
        std::memcpy(slab->values.data() + std::size_t(blocks_ & (slabBricks - 1)) * volume,
                    payload.data(), brickBytes);
    }
    // A full pointer array is replaced by a wider copy; the old array is kept
    // because live Views may still point into it, and it is never written again.
    void grow() {
        const std::size_t capacity = capacity_ ? capacity_ * 2 : firstCapacity;
        std::unique_ptr<const Slab*[]> next(new const Slab*[capacity]());
        const Slab* const* previous = table_.load(std::memory_order_relaxed);
        for (std::size_t i = 0; i < capacity_; ++i) next[i] = previous[i];
        writable_ = const_cast<Slab**>(next.get());
        table_.store(next.get(), std::memory_order_release);
        tables_.push_back(std::move(next));
        capacity_ = capacity;
    }
    void insert(std::uint32_t signature, Slot slot) {
        const std::size_t mask = index_.size() - 1;
        for (std::size_t i = std::size_t(signature) & mask;; i = (i + 1) & mask) {
            if (!index_[i]) {
                index_[i] = slot + 1;
                if constexpr (CompactIndex) fingerprints_[i] = fingerprint(signature);
                else signatures_[i] = signature;
                return;
            }
        }
    }
    void rehash(std::size_t capacity) {
        std::vector<Slot> next(capacity, 0);
        std::vector<std::uint8_t> nextFingerprints;
        std::vector<std::uint32_t> nextSignatures;
        if constexpr (CompactIndex) nextFingerprints.assign(capacity, 0);
        else nextSignatures.assign(capacity, 0);
        const std::size_t mask = capacity - 1;
        for (std::size_t old = 0; old < index_.size(); ++old) {
            const Slot slotPlusOne = index_[old];
            if (!slotPlusOne) continue;
            const auto signature = CompactIndex ? digest(slotData(slotPlusOne - 1)) : signatures_[old];
            std::size_t i = std::size_t(signature) & mask;
            while (next[i]) i = (i + 1) & mask;
            next[i] = slotPlusOne;
            if constexpr (CompactIndex) nextFingerprints[i] = fingerprint(signature);
            else nextSignatures[i] = signature;
        }
        index_.swap(next);
        if constexpr (CompactIndex) fingerprints_.swap(nextFingerprints);
        else signatures_.swap(nextSignatures);
    }
    // Target probe table for n payloads: the intern loop grows at 50% load, so
    // the table is the smallest power of two that keeps it above 2n. Rounding to
    // a power of two keeps the mask arithmetic and lets a later, better estimate
    // still land in the same table instead of rehashing again.
    static std::size_t tableFor(std::size_t payloads) {
        std::size_t capacity = minTable;
        while (capacity < payloads * 2) capacity *= 2;
        return capacity;
    }
    void reserveLocked(std::size_t payloads) {
        const std::size_t capacity = tableFor(payloads);
        if (capacity > index_.size()) rehash(capacity);
        // The slot pointer array grows the same append-only way, and every
        // superseded array is kept alive for live Views, so reserving it up front
        // leaves one array instead of one per doubling.
        const std::size_t slabs = (payloads + slabBricks - 1) / slabBricks;
        while (capacity_ < slabs) grow();
    }

    // Immutable-once-superseded slot tables; the last one is active.
    std::vector<std::unique_ptr<Slab>> arena_;
    std::vector<std::unique_ptr<const Slab*[]>> tables_;
    std::atomic<const Slab* const*> table_{nullptr};
    Slab** writable_{};
    std::size_t capacity_{};
    std::vector<Slot> index_;
    std::vector<std::uint8_t> fingerprints_;
    std::vector<std::uint32_t> signatures_;
    std::uint32_t blocks_{};
    std::size_t hits_{};
    // Feedback for reserveForReferences: the reference count the last caller
    // declared and the slot count at that moment, so the next call can read the
    // miss rate straight out of the palette's own growth.
    std::size_t plannedRefs_{0}, plannedBlocks_{0};
    double missRate_{side >= 8 ? 0.70 : 0.30};
    mutable std::mutex build_;
};

// 2^3 tile payloads: the TileQuant backend interns each eight-sample cell.
using TilePalette = Palette<2, std::int16_t, true>;
// Float corner lattices for TileAdaptive. Leaves store IEEE samples, so the
// palette element is float and dedup is exact bit equality; cells holds the
// 2x2x2 corner lattice (32 B) and plates the 3x3x3 one (108 B).
using AdaptiveCellPalette = Palette<2, float>;
using AdaptivePlatePalette = Palette<3, float>;
// A whole 4-cell octant stored sample by sample: 5^3 floats for 64 cells, which
// is cheaper than eight exact plates (8 * 27) whenever nothing coarsens.
using AdaptiveHalfPalette = Palette<5, float>;

// One shared pair per world: TileAdaptive chunks reference slots and never own
// payload memory.
struct AdaptivePalettes {
    std::shared_ptr<AdaptiveCellPalette> cells = std::make_shared<AdaptiveCellPalette>();
    std::shared_ptr<AdaptivePlatePalette> plates = std::make_shared<AdaptivePlatePalette>();
    std::shared_ptr<AdaptiveHalfPalette> halves = std::make_shared<AdaptiveHalfPalette>();
    std::size_t bytes() const { return cells->bytes() + plates->bytes() + halves->bytes(); }
    std::size_t indexBytes() const { return cells->indexBytes() + plates->indexBytes() + halves->indexBytes(); }
    std::size_t slots() const { return cells->blockCount() + plates->blockCount() + halves->blockCount(); }
    std::size_t references() const {
        return slots() + cells->dedupHits() + plates->dedupHits() + halves->dedupHits();
    }
};

// Diagnostics for the tile-granular backend: how many distinct chunk-local
// entries one brick table actually references, and what a per-brick palette with
// the minimum index width would cost for the same bricks.
struct TileBrickReport {
    std::size_t bricks{}, distinctSum{}, packedBytes{};
    std::size_t bucket4{}, bucket8{}, bucket16{}, bucket32{}, bucketMore{};
};
TileBrickReport tileBrickReport();
void resetTileBrickReport();

// Diagnostics for the adaptive backend: which leaf the build picked for each
// band brick, plus the descriptor tables it had to allocate.
struct TileAdaptiveReport {
    std::size_t bricks{}, uniformBricks{};
    std::size_t halfStride4{}, halfStride2{}, halfExact{}, splitHalves{};
    std::size_t plateStride2{}, plateStride1{};
    std::size_t roots{}, nodes{}, constants{};
    std::size_t localBytes{};  // roots + nodes + constant pool, no payloads
};
TileAdaptiveReport tileAdaptiveReport();
void resetTileAdaptiveReport();
// Deviation a coarse TileAdaptive leaf may introduce, as a fraction of the cell
// spacing (default 0.02). Zero forces every leaf to store every sample.
extern double tileAdaptiveToleranceRatio;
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
// Quant/TileQuant backends resolve their payloads through these palettes, and
// TileAdaptive through the shared float pair. A null palette makes the backend
// allocate a private one (standalone builds and tests).
std::unique_ptr<Storage> makeStorage(Method method, int count, const std::vector<float>& values,
                                     bool morton, double spacing, Vec origin, const Planet* deferred = nullptr,
                                     DagEncoding encoding = DagEncoding::Svdag,
                                     const std::shared_ptr<TilePalette>& tiles = {},
                                     const std::shared_ptr<AdaptivePalettes>& tilesAdaptive = {});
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
    // Render triangles staged into this update and retired with removed chunks.
    std::size_t addedTriangles{}, removedTriangles{};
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
                                  Method method, bool morton, BuildStats& stats, const Chunk* previous,
                                  std::uint64_t samplingEpoch, const AdaptiveLayout* adaptive,
                                  const TerrainDag* previousDag, DagEncoding encoding,
                                  const std::shared_ptr<TilePalette>& tiles,
                                  const std::shared_ptr<AdaptivePalettes>& tilesAdaptive, bool buildMesh);
// Sample storage without Marching Cubes: memory benchmarks use this overload so a
// large invoker count measures the backend instead of geometry every backend pays.
inline std::unique_ptr<Chunk> buildChunk(const Planet& planet, const Layout& layout, Key key,
                                         Method method, bool morton, BuildStats& stats, const Chunk* previous = nullptr,
                                         std::uint64_t samplingEpoch = 0, const AdaptiveLayout* adaptive = nullptr,
                                         const TerrainDag* previousDag = nullptr, DagEncoding encoding = DagEncoding::Svdag,
                                         const std::shared_ptr<TilePalette>& tiles = {},
                                         const std::shared_ptr<AdaptivePalettes>& tilesAdaptive = {}) {
    return buildChunk(planet, layout, key, method, morton, stats, previous, samplingEpoch, adaptive, previousDag,
                      encoding, tiles, tilesAdaptive, true);
}
void meshChunk(Chunk& chunk, bool indexField = true, const Chunk* previous = nullptr);
void indexCollisionCells(Chunk& chunk);

}  // namespace voxel
