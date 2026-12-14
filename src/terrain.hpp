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
#include <shared_mutex>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <unordered_map>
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
enum class TerrainPreset { Classic, Mars, Volcanic };
constexpr std::array terrainPresets{TerrainPreset::Classic, TerrainPreset::Mars, TerrainPreset::Volcanic};
struct TerrainElevationRange { double lower, upper; };
constexpr TerrainElevationRange elevationRange(TerrainPreset preset) {
    switch (preset) {
        case TerrainPreset::Mars: return {-4700, 3400};
        case TerrainPreset::Volcanic: return {-4000, 5200};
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
constexpr int lodCount = rootLevel + 7; // Includes the 0.125m grid and full-field fallback windows.
constexpr double fieldSideLength = chunkSize * (1u << (rootLevel + 1));
static_assert(planetRadius + elevationRange(TerrainPreset::Volcanic).upper < fieldSideLength / 2);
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

// ---------------------------------------------------------------- Stage 1 edits
// Analytic CSG brushes layered over the radial base field. Every sampler that
// asks Planet::sdf sees the same modified surface, so chunk builds, boundary
// interpolation, uniform certification and collision cannot disagree about
// where the ground is. Brushes are stored as an immutable snapshot that the
// sampler reads with one atomic load, which keeps worker builds race-free
// while the main thread keeps editing.
enum class EditOp { Carve, Fill };

struct EditBrush {
    EditOp op{EditOp::Carve};
    Vec a, b;          // capsule endpoints; a == b is a sphere
    double radius{};
    static EditBrush sphere(Vec center, double radius, EditOp op = EditOp::Carve);
    static EditBrush capsule(Vec a, Vec b, double radius, EditOp op = EditOp::Carve);
    double halfLength() const { return length(b - a) * 0.5; }
    double extent() const { return radius + halfLength(); }
    Box bounds() const;
    double distance(Vec p) const;  // negative inside the primitive
};

class EditField {
public:
    EditField() = default;
    explicit EditField(std::vector<EditBrush> brushes);
    bool empty() const { return brushes_.empty(); }
    std::size_t size() const { return brushes_.size(); }
    double extent() const { return extent_; }
    const Box& bounds() const { return bounds_; }
    const std::vector<EditBrush>& brushes() const { return brushes_; }
    bool touches(const Box& box) const;
    // CSG-combine every brush that can reach p into the base radial distance.
    float apply(Vec p, float base) const;
private:
    std::size_t cellOf(Vec p) const;
    std::vector<EditBrush> brushes_;
    // Brush ids bucketed by a uniform cell grid: a sample only tests the
    // brushes whose own bounds contain it.
    std::vector<std::uint32_t> offsets_, indices_, wide_;
    Vec origin_{};
    double cell_{1};
    std::array<int, 3> size_{{1, 1, 1}};
    double extent_{};
    Box bounds_{};
};

class VoxelVolume;

class Planet {
public:
    explicit Planet(std::uint64_t seed, TerrainPreset preset = TerrainPreset::Classic);
    // Defaulted inline so no out-of-line symbol exists for the many test
    // executables; shared_ptr does not need VoxelVolume to be complete here.
    ~Planet() = default;
    // Moves the procedural field and starts with an empty brush history; see the
    // definition for why the implicit assignment is unavailable.
    Planet& operator=(Planet&& other) noexcept;
    TerrainPreset preset() const { return preset_; }
    TerrainElevationRange elevationRange() const { return voxel::elevationRange(preset_); }
    double elevation(Vec direction) const;
    PlanetSurfaceSample sampleSurface(Vec direction, double spacing = 0, bool sampleNormal = true) const;
    float sdf(Vec p) const;
    bool mayContainSurface(Box box) const;
    Vec surface(Vec direction) const { return direction * (planetRadius + elevation(direction)); }
    Vec invokerDirection(int index, double frame) const;
    // Smooth great-circle orbit instead of the sinusoid around a crater axis: each
    // frame advances the invoker by a fixed arc length along its own great circle,
    // so the position keeps moving forward in one direction like a body gliding on
    // an orbit ring rather than swinging back and forth.
    Vec invokerOrbitDirection(int index, double frame, double metersPerFrame) const;
    // ---- Stage 1 edit layer ----
    // The current brush snapshot, or nullptr when the planet is unedited.
    const EditField* edits() const { return edit_.load(std::memory_order_acquire); }
    std::size_t editCount() const { const auto* field = edits(); return field ? field->size() : 0; }
    double editExtent() const { const auto* field = edits(); return field ? field->extent() : 0; }
    void applyBrush(const EditBrush& brush);
    void carve(Vec center, double radius) { applyBrush(EditBrush::sphere(center, radius, EditOp::Carve)); }
    void fill(Vec center, double radius) { applyBrush(EditBrush::sphere(center, radius, EditOp::Fill)); }
    void carveCapsule(Vec a, Vec b, double radius) { applyBrush(EditBrush::capsule(a, b, radius, EditOp::Carve)); }
    void fillCapsule(Vec a, Vec b, double radius) { applyBrush(EditBrush::capsule(a, b, radius, EditOp::Fill)); }
    bool undoEdit();
    bool redoEdit();
    void clearEdits();
    // Increments whenever the published brush list changes; caches keyed by it
    // must not be reused across an edit.
    std::uint64_t editGeneration() const { return editGeneration_.load(std::memory_order_acquire); }
    // ---- Stage 3: the page file is the authority for edited regions ----
    void attachVolume(std::shared_ptr<VoxelVolume> volume) { volume_ = std::move(volume); }
    VoxelVolume* volume() const { return volume_.get(); }
    // Chunk builds sample this, not sdf(): the voxel lattice wins wherever a
    // page covers the point, and the analytic field answers everywhere else.
    float field(Vec p) const;
private:
    void publishEditStack();
    void commitEdit(std::vector<EditBrush> brushes);
    struct Crater { Vec axis; double width, depth, rim; };
    struct Impact { Vec axis, along; double width, depth, rim, peak; };
    template<bool withGradient> double sampleElevation(Vec direction, Vec& gradient) const;
    template<bool withGradient> double sampleGeology(Vec direction, Vec& gradient, double* craterMaterial, double spacing) const;
    template<bool withGradient> double geologyNoise(Vec p, Vec& gradient, unsigned layer) const;
    void buildGeology(std::uint64_t seed);
    TerrainPreset preset_;
    std::vector<Crater> craters_;
    std::array<std::vector<std::size_t>, 8> craterOctants_;
    std::array<double, 3> phase_{};
    std::vector<Impact> impacts_;
    std::vector<unsigned> impactOffsets_, impactIndices_;
    std::vector<float> noise_;
    std::uint32_t craterSeed_{};
    std::uint64_t geologyGeneration_{};
    // Immutable snapshots. editStack_ is the undo history; editRetired_ only
    // keeps snapshots that were dropped from it alive for in-flight builds.
    mutable std::atomic<const EditField*> edit_{nullptr};
    mutable std::vector<std::shared_ptr<const EditField>> editStack_{nullptr};
    mutable std::vector<std::shared_ptr<const EditField>> editRetired_;
    mutable std::size_t editCursor_{1};
    mutable std::atomic<std::uint64_t> editGeneration_{0};
    std::shared_ptr<VoxelVolume> volume_;
};

// A sparse page file of quantised voxel corners: the authority for edited
// regions (Stage 3). A page is 32^3 cells with 33^3 duplicated-border corners,
// so an LOD0 chunk (32 m at a 1 m step) is exactly one page. Each brush pushes a
// snapshot of the page table; snapshots share page storage, so undo/redo moves
// pointers and a write into a shared page clones it first (copy-on-write).
class VoxelVolume {
public:
    static constexpr int cells = 32;
    static constexpr int corners = cells + 1;
    static constexpr std::size_t cornerCount = std::size_t(corners) * corners * corners;
    using PageValues = std::array<std::int16_t, cornerCount>;

    struct Key {
        int x{}, y{}, z{};
        bool operator==(const Key& other) const { return x == other.x && y == other.y && z == other.z; }
        bool operator<(const Key& other) const { return std::tie(x, y, z) < std::tie(other.x, other.y, other.z); }
    };

    struct Stats {
        std::size_t pages{}, snapshots{}, residentBytes{}, fileBytes{};
        std::size_t coWrites{}, slotWrites{}, samples{};
    };

    VoxelVolume(double step, std::string path);
    ~VoxelVolume();
    VoxelVolume(const VoxelVolume&) = delete;
    VoxelVolume& operator=(const VoxelVolume&) = delete;

    double step() const { return step_; }
    double band() const { return band_; }
    const std::string& path() const { return path_; }
    std::size_t pageCount() const { return pages_.size(); }
    std::size_t snapshotCount() const { return history_.size(); }
    std::size_t cursor() const { return cursor_; }
    bool covers(Vec p) const { return pages_.count(pageOf(p)) != 0; }
    bool touches(const Box& box) const;
    // Trilinear value from the stored lattice. False when any of the eight
    // corners lacks a page, which keeps the caller on the analytic field there.
    bool sample(Vec p, float& value) const;
    // Rasterises the analytic field into every page the box overlaps and pushes
    // a copy-on-write snapshot so undo/redo can restore the table.
    void beginEdit(const Box& box, const Planet& planet);
    bool undo();
    bool redo();
    void clearHistory();
    // Rewrites the file with only the pages the table still references and
    // reassigns their slots; returns how many slots were reclaimed.
    std::size_t collect();
    void flush();
    void load();
    Stats stats() const;
private:
    struct Page {
        std::shared_ptr<const PageValues> values;
        std::int32_t slot{-1};
        bool dirty{};
    };
    using PageMap = std::map<Key, Page>;
    static Key pageOfVoxel(int x, int y, int z);
    Key pageOf(Vec p) const;
    std::int16_t quantize(double value) const;
    float dequantize(std::int16_t value) const;
    void rasterize(const Box& box, const Planet& planet);

    double step_, band_;
    std::string path_;
    PageMap pages_;
    std::vector<PageMap> history_;
    std::size_t cursor_{1};
    std::size_t slotCapacity_{0};
    std::size_t coWrites_{0}, slotWrites_{0}, samples_{0};
};


// The numeric order is serialized by --sweep-backend and the viewer, so new
// backends are appended rather than inserted.
enum class Method { Mesh, Grid, Dag, Vdb, Brick, Quant, TileQuant };
const char* name(Method method);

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
// Granularity: 32 bricks (32 KiB) per slab, and slabs are addressed by an
// immutable pointer array that doubles when it fills. Both are append-only, so
// a slot id keeps its address for the palette's whole life even while other
// chunks append payloads. That is what lets resident chunks keep answering
// fieldRay/fieldSweep while a background build is interning new bricks.
// Side is the edge of one palette payload, so a palette can intern 8^3 bricks
// (Quant, 1 KiB each) or 2^3 tiles (TileQuant, 16 B each) with the same lock
// free read path and the same append-only slot arena.
template <int Side>
class Palette {
public:
    using Slot = std::uint32_t;
    static constexpr int side = Side;
    static constexpr std::size_t volume = std::size_t(side) * side * side;
    static constexpr std::size_t brickBytes = volume * sizeof(std::int16_t);
    using Payload = std::array<std::int16_t, volume>;

private:
    // ~32 KiB per slab for bricks, 8 KiB for tiles: the tile palette sees far
    // more interned payloads, so a 32-entry slab would thrash its slot table.
    static constexpr std::size_t slabBricks = (side >= 8 ? 32 : 512);
    static constexpr int slabShift = (side >= 8 ? 5 : 9);
    static_assert((std::size_t(1) << slabShift) == slabBricks);
    struct Slab { std::array<std::int16_t, slabBricks * volume> values; };

public:
    // Lock-free read handle: one array load plus the brick offset. Trivially
    // copyable, and every slot it can name stays valid across palette growth.
    class View {
    public:
        View() = default;
        const std::int16_t* block(Slot slot) const {
            return slabs_[std::size_t(slot) >> slabShift]->values.data()
                 + std::size_t(slot & (slabBricks - 1)) * volume;
        }
        std::int16_t at(Slot slot, std::size_t offset) const { return block(slot)[offset]; }
        void gather(Slot slot, const std::array<std::uint32_t, 8>& offsets,
                    std::array<std::int16_t, 8>& out) const {
            const std::int16_t* base = block(slot);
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
        const std::uint32_t signature = digest(payload);
        std::lock_guard<std::mutex> lock(build_);
        if (index_.empty()) index_.assign(minTable, Entry{});
        const std::size_t mask = index_.size() - 1;
        for (std::size_t i = std::size_t(signature) & mask;; i = (i + 1) & mask) {
            const Entry& entry = index_[i];
            if (!entry.slotPlusOne) break;
            if (entry.signature == signature && equal(entry.slotPlusOne - 1, payload)) {
                ++hits_;
                return entry.slotPlusOne - 1;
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
    // Probe table footprint, for the memory reports: this is the part of the
    // palette whose capacity is chosen by growth policy rather than by payloads.
    std::size_t indexBytes() const {
        std::lock_guard<std::mutex> lock(build_);
        return index_.capacity() * sizeof(Entry);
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
             + index_.capacity() * sizeof(Entry);
    }

private:
    // One entry per interned payload: a 32-bit digest for the first probe test
    // plus the slot. The digest is only a filter, equality still falls through to
    // a byte compare, so 4 bytes of signature are enough and halve the index.
    struct Entry { std::uint32_t signature{}; Slot slotPlusOne{}; };
    static constexpr std::size_t minTable = 256;
    static constexpr std::size_t firstCapacity = 64;

    static std::uint32_t digest(const Payload& payload) {
        constexpr std::size_t words = brickBytes / sizeof(std::uint64_t);
        static_assert(brickBytes % sizeof(std::uint64_t) == 0);
        const auto* bytes = reinterpret_cast<const unsigned char*>(payload.data());
        std::uint64_t hash = 0x9e3779b97f4a7c15ULL;
        for (std::size_t i = 0; i < words; ++i) {
            std::uint64_t word;
            std::memcpy(&word, bytes + i * sizeof(word), sizeof(word));
            hash = (hash ^ word) * 0xff51afd7ed558ccdULL;
        }
        return std::uint32_t(hash ^ (hash >> 29));
    }
    const std::int16_t* slotData(Slot slot) const {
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
            if (!index_[i].slotPlusOne) {
                index_[i] = Entry{signature, slot + 1};
                return;
            }
        }
    }
    void rehash(std::size_t capacity) {
        std::vector<Entry> next(capacity, Entry{});
        const std::size_t mask = capacity - 1;
        for (const Entry& entry : index_) {
            if (!entry.slotPlusOne) continue;
            std::size_t i = std::size_t(entry.signature) & mask;
            while (next[i].slotPlusOne) i = (i + 1) & mask;
            next[i] = entry;
        }
        index_.swap(next);
        index_.shrink_to_fit();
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
    std::vector<Entry> index_;
    std::uint32_t blocks_{};
    std::size_t hits_{};
    // Feedback for reserveForReferences: the reference count the last caller
    // declared and the slot count at that moment, so the next call can read the
    // miss rate straight out of the palette's own growth.
    std::size_t plannedRefs_{0}, plannedBlocks_{0};
    double missRate_{side >= 8 ? 0.70 : 0.30};
    mutable std::mutex build_;
};

// 8^3 brick payloads: the Quant backend.
using QuantPalette = Palette<8>;
// 2^3 tile payloads: the TileQuant backend interns each eight-sample cell.
using TilePalette = Palette<2>;

// Diagnostics for the tile-granular backend: how many distinct chunk-local
// entries one brick table actually references, and what a per-brick palette with
// the minimum index width would cost for the same bricks.
struct TileBrickReport {
    std::size_t bricks{}, distinctSum{}, packedBytes{};
    std::size_t bucket4{}, bucket8{}, bucket16{}, bucket32{}, bucketMore{};
};
TileBrickReport tileBrickReport();
void resetTileBrickReport();

class Storage {
public:
    virtual ~Storage() = default;
    virtual float get(int x, int y, int z) const = 0;
    virtual std::array<float, 8> corners(Key index) const;
    virtual std::size_t bytes() const = 0;
};
// Quant/TileQuant backends resolve their payloads through these palettes. A null
// palette makes the backend allocate a private one (standalone builds and tests).
std::unique_ptr<Storage> makeStorage(Method method, int count, const std::vector<float>& values,
                                     bool morton, double spacing, Vec origin,
                                     const std::shared_ptr<QuantPalette>& palette = {},
                                     const std::shared_ptr<TilePalette>& tiles = {});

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
struct Chunk {
    Key key;
    int lod;
    int cells;
    Box box;
    double spacing;
    std::array<int, 27> neighborhood;
    std::unique_ptr<Storage> field;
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
    std::vector<Vec> meshVertices{};
    std::vector<std::array<std::uint32_t, 3>> meshIndices{};
    std::size_t triangleCount() const { return meshIndices.empty() ? mesh.size() : meshIndices.size(); }
    bool meshEmpty() const { return triangleCount() == 0; }
    Triangle triangleAt(std::size_t i) const {
        if (meshIndices.empty()) return mesh[i];
        const auto& index = meshIndices[i];
        return {{meshVertices[index[0]], meshVertices[index[1]], meshVertices[index[2]]}};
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
        return mesh.capacity() * sizeof(Triangle) + meshVertices.capacity() * sizeof(Vec)
            + meshIndices.capacity() * sizeof(std::array<std::uint32_t, 3>);
    }
    void indexMesh();
    const CellRow& row(int y, int z) const { return rows[rows.size() == 1 ? 0 : std::size_t(z) * cells + y]; }
    Cell cell(Key index) const;
    Cell cellAt(Vec p) const;
    Key cellIndex(Vec p) const;
};

struct BuildStats {
    double sampleMs{}, storageMs{}, meshMs{};
    int built{}, removed{};
    std::size_t reusedTriangles{}, lod0Built{};
};

using Layout = std::map<Key, int>;
struct ClipmapWindow {
    std::size_t invoker;
    int lod;
    Box box;
    bool enabled{true};
};
struct ClipmapSlab { Box box; int lod; };
inline int layoutDensityShift(const Layout& layout) { return layout.empty() ? 0 : layout.begin()->first.densityShift; }
Layout planetLayout(const std::vector<Vec>& invokers, std::size_t* visits = nullptr, int densityShift = 0,
                    std::uint32_t lod0Cells = defaultLod0Cells);
std::set<Key> updatePlanetLayout(Layout& ideal, Layout& balanced, const std::vector<ClipmapWindow>& windows,
                                 const std::vector<ClipmapSlab>& dirty, int densityShift, bool rebuild, std::size_t& visits,
                                 TerrainElevationRange range = elevationRange(TerrainPreset::Classic), const Planet* planet = nullptr);
std::optional<Key> leafAt(const Layout& layout, Vec point);
std::vector<Key> intersectingLeaves(const Layout& layout, Box box);
Layout selectChunks(const std::vector<Vec>& invokers, bool global, int densityShift = 0);
std::array<int, 27> neighborhood(const Layout& layout, Key key);
std::uint64_t newTerrainSamplingEpoch();
// A nonzero epoch may only be shared with the same immutable planet, layout
// and density. Zero gives an isolated cache generation for standalone builds.
std::unique_ptr<Chunk> buildChunk(const Planet& planet, const Layout& layout, Key key,
                                  Method method, bool morton, BuildStats& stats, const Chunk* previous = nullptr,
                                  std::uint64_t samplingEpoch = 0,
                                  const std::shared_ptr<QuantPalette>& palette = {},
                                  const std::shared_ptr<TilePalette>& tiles = {});
void meshChunk(Chunk& chunk, bool indexField = true, const Chunk* previous = nullptr);

}  // namespace voxel
