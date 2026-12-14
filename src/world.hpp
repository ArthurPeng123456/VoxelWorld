#pragma once

#include "collision.hpp"
#include "terrain.hpp"

#include <functional>
#include <future>
#include <mutex>
#include <set>

namespace voxel {

struct WorldStats {
    BuildStats build;
    double selectMs{}, updateMs{}, physicsLoadMs{};
    double retireMs{}, buildMs{}, prepareMs{};
    std::size_t windowVisits{}, changedOwners{}, stagingBytes{};
    bool windowsChanged{};
};

struct ClipmapForecast {
    std::vector<Vec> displacement;
    std::size_t primary{};
    std::vector<int> minimumLod; // Omitted sources request every level; coarse sources can refine later.
    // Internal streaming plan: publish the full requested LOD0 footprint before
    // expanding outer levels. Neither spacing nor the LOD0 range is reduced.
    std::vector<bool> centerOnly;
};

struct TerrainStreamingStatus {
    std::size_t invokers{}, centers{}, fullRanges{};
    bool pending() const { return fullRanges < invokers; }
};

class Clipmap {
public:
    Clipmap() = default;
    explicit Clipmap(int densityShift, TerrainElevationRange range = elevationRange(TerrainPreset::Classic), const Planet* planet = nullptr)
        : densityShift_(densityShift), elevationRange_(range), planet_(planet) {}
    void setDensityShift(int shift) { densityShift_ = shift; }
    int densityShift() const { return densityShift_; }
    std::set<Key> update(const std::vector<Vec>& invokers, bool global, std::size_t& visits,
                         std::uint32_t lod0Cells = defaultLod0Cells, bool rolling = false,
                         const ClipmapForecast& forecast = {});
    std::vector<ClipmapWindow> windows() const;
    const Layout& layout() const { return layout_; }
    std::uint32_t lod0Cells() const { return lod0Cells_; }
    std::uint64_t windowRevision() const { return windowRevision_; }
    std::size_t bytes() const;
private:
    struct GlobalAnchor { Vec origin; double step; };
    int densityShift_{};
    TerrainElevationRange elevationRange_{elevationRange(TerrainPreset::Classic)};
    const Planet* planet_{};
    std::uint32_t lod0Cells_{defaultLod0Cells};
    std::vector<Key> anchors_;
    std::map<Key, std::array<unsigned, 4>> coverage_;
    std::vector<GlobalAnchor> globalAnchors_;
    std::vector<ClipmapWindow> globalWindows_;
    Layout idealLayout_;
    Layout layout_;
    std::uint64_t windowRevision_{};
    std::vector<int> nearRolls_;
    bool global_{};
};

struct TerrainMemory {
    std::size_t fields{}, physics{}, meshes{}, metadata{};
    std::size_t total() const { return fields + physics + meshes + metadata; }
};

class World {
public:
    using TerrainPreparation = std::function<void(const Chunks& live, const Chunks& staged, const std::vector<Key>& removed)>;
    World(const Planet& planet, Method method, bool morton, double density = 1, TerrainPreparation prepareTerrain = {});
    void setVoxelDensity(double density) { densityShift_ = voxelDensityShift(density); }
    double voxelDensity() const { return std::ldexp(1.0, publishedDensityShift_); }
    void setLod0Cells(std::uint32_t cells);
    std::uint32_t lod0Cells() const { return publishedLod0Cells_; }
    bool hasFinestLod(Vec point) const;
    void setProgressiveStreaming(bool enabled) { progressiveStreaming_ = enabled; }
    TerrainStreamingStatus streamingStatus() const;
    WorldStats update(const std::vector<Vec>& invokers, bool global, std::optional<Vec> camera = {}, ClipmapForecast forecast = {});
    bool updatePending() const { return building_.valid() || ready_.has_value(); }
    bool requestUpdate(const std::vector<Vec>& invokers, bool global, Vec camera, bool rolling = false,
                       ClipmapForecast forecast = {});
    std::optional<WorldStats> pollUpdate(const std::function<bool()>& uploadReady = {});
    std::array<int, lodCount> lodCounts() const;
    TerrainMemory terrainMemory() const;
    std::size_t meshBytes() const;
    // Field payload that lives outside any single chunk: the world-wide Quant
    // palette. Chunk bytes() deliberately skip it, so any total that walks the
    // chunk map has to add this exactly once.
    std::size_t sharedFieldBytes() const;
    // Quant sharing diagnostics: unique bricks vs. build-time references. Equal
    // values mean content dedup merged nothing for this scene.
    std::size_t sharedFieldBricks() const;
    std::size_t sharedFieldReferences() const;
    const std::vector<ClipmapWindow>& clipmapWindows() const { return publishedWindows_; }
    // Stage 1: the field content (not the layout) changed inside box. Every
    // leaf touching it is rebuilt from scratch on the next update, without
    // reusing the previous chunk's samples or its uniform-certification proof.
    void invalidate(const Box& box);
    std::size_t pendingInvalidations() const;

    Chunks chunks;
    Physics physics;
private:
    struct StreamingState {
        // Camera is deliberately not stored here: its source index changes
        // whenever the actor count changes.
        std::vector<unsigned char> stages; // 0 queued, 1 center, 2 complete range
        std::uint32_t cells{};
        int densityShift{};
    };
    struct Batch {
        Clock::time_point start;
        WorldStats stats;
        std::vector<Key> build, remove;
        std::set<Key> forced;   // content edits: never reuse the previous chunk
        Chunks staged;
        std::map<Key, Physics::Terrain> colliders;
        StreamingState streaming;
    };
    Batch prepareUpdate(const std::vector<Vec>& sources, bool global, int densityShift,
                        std::uint32_t lod0Cells, Clock::time_point start, bool rolling, const ClipmapForecast& forecast,
                        std::size_t invokerCount);
    StreamingState streamingPlan(ClipmapForecast& forecast, std::size_t invokerCount,
                                 bool global, int densityShift, std::uint32_t cells) const;
    Batch planUpdate(const std::vector<Vec>& sources, bool global, int densityShift,
                     std::uint32_t lod0Cells, Clock::time_point start, bool rolling, const ClipmapForecast& forecast);
    void build(Batch& batch, const Layout& layout);
    WorldStats publish(Batch batch);
    const Planet& planet_;
    Method method_;
    bool morton_;
    std::shared_ptr<QuantPalette> quantPalette_;
    std::shared_ptr<TilePalette> tilePalette_;
    int densityShift_{};
    std::uint32_t lod0Cells_{defaultLod0Cells};
    int publishedDensityShift_{};
    std::uint32_t publishedLod0Cells_{defaultLod0Cells};
    std::size_t publishedClipmapBytes_{};
    std::array<int, lodCount> lodCounts_{};
    std::size_t fieldBytes_{}, meshBytes_{};
    std::uint64_t terrainRevision_{};
    bool recoverPlan_{};
    bool progressiveStreaming_{};
    double lastUpdateMs_{};
    StreamingState streaming_;
    Clipmap clipmap_;
    std::vector<ClipmapWindow> publishedWindows_;
    TerrainPreparation prepareTerrain_;
    Chunks retiredChunks_;
    std::vector<Physics::Terrain> retiredColliders_;
    mutable std::mutex invalidationMutex_;
    std::set<Key> invalidation_;
    std::optional<Batch> ready_;
    std::future<Batch> building_;
};

std::vector<Vec> invokerPositions(const Planet& planet, int count, double frame);
// Same invokers, but gliding along their own great circles: every frame advances
// each invoker by the given arc length, so the whole run keeps moving forward in
// one direction instead of swinging back and forth around a crater axis.
std::vector<Vec> invokerOrbitPositions(const Planet& planet, int count, double frame, double metersPerFrame);
std::array<Vec, 3> frameAt(Vec up);
Shape sampleShape(int kind, Vec up);

}  // namespace voxel
