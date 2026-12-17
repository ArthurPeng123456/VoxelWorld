#pragma once

#include "terrain_dag.hpp"
#include "voxel_models.hpp"
#include "ecology.hpp"

#include <atomic>
#include <functional>
#include <future>
#include <set>

namespace voxel {

struct WorldStats {
    BuildStats build;
    double selectMs{}, updateMs{}, physicsLoadMs{};
    double retireMs{}, buildMs{}, prepareMs{}, dagIndexMs{};
    double modelPrepareMs{};
    std::size_t windowVisits{}, changedOwners{}, stagingBytes{};
    std::size_t movedSources{}, pendingSources{};
    int sdfWorkerPeak{};
    bool windowsChanged{};
};

struct SdfThreadStatus {
    int requested{}, limit{}, available{}, active{};
};

struct ClipmapForecast {
    std::vector<Vec> displacement;
    std::size_t primary{};
    std::vector<int> minimumLod; // Omitted sources request every level; coarse sources can refine later.
    // Internal streaming plan: publish the full requested LOD0 footprint before
    // expanding outer levels. Neither spacing nor the LOD0 range is reduced.
    std::vector<bool> centerOnly;
    std::optional<std::size_t> detailCamera;
};

struct TerrainStreamingStatus {
    std::size_t invokers{}, centers{}, fullRanges{};
    bool pending() const { return fullRanges < invokers; }
};

struct TerrainUpdateProgress {
    double elapsedMs;
    bool uploading;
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
    std::size_t meshAabb{}; // Included in physics.
    std::size_t total() const { return fields + physics + meshes + metadata; }
};

class World {
public:
    using TerrainPreparation = std::function<void(const Chunks& live, const Chunks& staged, const std::vector<Key>& removed)>;
    World(const Planet& planet, Method method, bool morton, double density = 1, TerrainPreparation prepareTerrain = {},
          DagEncoding dagEncoding = DagEncoding::Svdag, int sdfThreads = 0, bool ecologyCollision = true);
    SdfThreadStatus sdfThreadStatus() const;
    // The 3D clipmap is the LOD planner for the clipmap backends. HashDAG and
    // TileAdaptive stream through the global adaptive layout instead, so asking
    // for the clipmap on those two is ignored.
    void setClipmapEnabled(bool enabled) { clipmapEnabled_ = enabled && !adaptiveStreaming(); }
    // True when this world streams the global adaptive layout instead of clipmap
    // windows, which is what HashDAG and TileAdaptive always do.
    bool adaptiveStreaming() const { return method_ == Method::Dag || method_ == Method::TileAdaptive; }
    // Memory benchmark only: build sample storage and skip Marching Cubes plus
    // colliders, so a large invoker count measures the backend instead of
    // tripping over geometry that every backend would pay for identically.
    void setStorageOnly(bool enabled) { storageOnly_ = enabled; }
    bool storageOnly() const { return storageOnly_; }
    bool clipmapEnabled() const { return publishedClipmapEnabled_; }
    void setVoxelDensity(double density) { densityShift_ = voxelDensityShift(density); }
    double voxelDensity() const { return std::ldexp(1.0, publishedDensityShift_); }
    void setLod0Cells(std::uint32_t cells);
    std::uint32_t lod0Cells() const { return publishedLod0Cells_; }
    bool hasFinestLod(Vec point) const;
    void setProgressiveStreaming(bool enabled) { progressiveStreaming_ = enabled; }
    TerrainStreamingStatus streamingStatus() const;
    std::uint64_t terrainRevision() const { return terrainRevision_; }
    WorldStats update(const std::vector<Vec>& invokers, bool global, std::optional<Vec> camera = {}, ClipmapForecast forecast = {});
    bool updatePending() const { return building_.valid() || ready_.has_value(); }
    std::optional<TerrainUpdateProgress> terrainUpdateProgress() const;
    bool requestUpdate(const std::vector<Vec>& invokers, bool global, Vec camera, bool rolling = false,
                       ClipmapForecast forecast = {});
    std::optional<WorldStats> pollUpdate(const std::function<bool()>& uploadReady = {});
    std::array<int, lodCount> lodCounts() const;
    // Render triangles currently published per LOD level (snapshot histogram).
    std::array<std::size_t, lodCount> lodTriangles() const;
    TerrainMemory terrainMemory() const;
    // Field payload that lives outside any single chunk: the world-wide Quant
    // palette. Chunk bytes() deliberately skip it, so any total that walks the
    // chunk map has to add this exactly once.
    std::size_t sharedFieldBytes() const;
    // Quant sharing diagnostics: unique bricks vs. build-time references. Equal
    // values mean content dedup merged nothing for this scene.
    std::size_t sharedFieldBricks() const;
    std::size_t sharedFieldReferences() const;
    std::size_t meshBytes() const;
    const std::vector<ClipmapWindow>& clipmapWindows() const { return publishedWindows_; }
    const TerrainDag* terrainDag() const { return dag_.get(); }
    void setModelInstances(ModelInstances instances);
    const ModelSnapshot* models() const { return models_.get(); }
    bool modelsPending() const;
    std::uint64_t collisionRevision(Box box) const;
    std::optional<double> terrainSpacingAt(Vec point) const;

    Chunks chunks;
    Physics physics;
private:
    struct StreamingState {
        // Camera is deliberately not stored here: its source index changes
        // whenever the actor count changes.
        std::vector<unsigned char> stages; // 0 queued, 1 center, 2 complete range
        std::vector<unsigned short> moveWait;
        unsigned expansionWait{};
        std::uint32_t cells{};
        int densityShift{};
    };
    struct Batch {
        Clock::time_point start;
        WorldStats stats;
        bool clipmapEnabled;
        int densityShift;
        std::uint32_t lod0Cells;
        Method method;
        std::vector<Key> build, remove;
        Chunks staged;
        std::unique_ptr<TerrainDag> dag;
        std::unique_ptr<ModelSnapshot> models;
        std::map<Key, Physics::Terrain> colliders;
        StreamingState streaming;
    };
    Batch prepareUpdate(const std::vector<Vec>& sources, bool global, int densityShift,
                        std::uint32_t lod0Cells, Clock::time_point start, bool rolling, const ClipmapForecast& forecast,
                        std::size_t invokerCount, bool clipmapEnabled);
    StreamingState streamingPlan(ClipmapForecast& forecast, std::size_t invokerCount,
                                 bool global, int densityShift, std::uint32_t cells) const;
    void planUpdate(Batch& batch, const Layout& layout, std::set<Key> changed, bool global, bool replace);
    void planAdaptiveUpdate(Batch& batch, const AdaptiveLayout& adaptive, bool replace);
    void budgetDagMoves(Batch& batch, std::vector<LodSource>& desired, const std::vector<Vec>& positions,
                        double radius, std::size_t invokerCount, bool sameSettings) const;
    void build(Batch& batch, const Layout& layout, const AdaptiveLayout* adaptive);
    void prepareModels(Batch& batch, const Layout* layout, const std::vector<Vec>& sources);
    bool updateEcologyModels(const std::vector<Vec>& sources);
    WorldStats publish(Batch batch);
    const Planet& planet_;
    Method method_;
    DagEncoding dagEncoding_;
    bool morton_;
    std::shared_ptr<QuantPalette> quantPalette_;
    std::shared_ptr<TilePalette> tilePalette_;
    // Two shared float palettes for TileAdaptive: one per leaf shape it interns.
    std::shared_ptr<AdaptivePalettes> adaptivePalettes_;
    int densityShift_{};
    std::uint32_t lod0Cells_{defaultLod0Cells};
    int publishedDensityShift_{};
    std::uint32_t publishedLod0Cells_{defaultLod0Cells};
    std::size_t publishedPlannerBytes_{};
    std::array<int, lodCount> lodCounts_{};
    std::size_t fieldBytes_{}, meshBytes_{};
    std::uint64_t terrainRevision_{};
    bool recoverPlan_{};
    bool progressiveStreaming_{};
    double lastUpdateMs_{};
    double dagMoveCostMs_{};
    StreamingState streaming_;
    bool clipmapEnabled_{true}, publishedClipmapEnabled_{true};
    bool storageOnly_{};
    std::optional<Clipmap> clipmap_;
    std::vector<LodSource> dagSources_;
    bool dagRolling_{};
    std::unique_ptr<TerrainDag> dag_;
    std::shared_ptr<const ModelInstances> desiredModels_;
    std::unique_ptr<ModelSnapshot> models_;
    std::unique_ptr<ModelSnapshot> retiredModels_;
    const bool ecologyCollision_;
    std::vector<Vec> ecologyAnchors_;
    std::map<EcologyTileKey, ModelInstances> ecologyModelTiles_;
    std::array<std::shared_ptr<const ModelAsset>, plantKinds> ecologyAssets_;
    std::vector<ClipmapWindow> publishedWindows_;
    TerrainPreparation prepareTerrain_;
    Chunks retiredChunks_;
    std::vector<Physics::Terrain> retiredColliders_;
    Clock::time_point updateStart_;
    std::atomic<bool> updateHasWork_{};
    const SdfThreadStatus sdfThreads_;
    std::atomic<int> activeSdfWorkers_{};
    std::optional<Batch> ready_;
    std::future<Batch> building_;
};

std::vector<Vec> invokerPositions(const Planet& planet, int count, double frame);
// Same call, but along the constant-speed great circles of the sweep benchmark:
// frame is elapsed frames and metersPerFrame is the arc speed.
std::vector<Vec> invokerOrbitPositions(const Planet& planet, int count, double frame, double metersPerFrame);
std::array<Vec, 3> frameAt(Vec up);
Shape sampleShape(int kind, Vec up);

}  // namespace voxel
