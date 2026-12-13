#pragma once

#include "render_coordinates.hpp"
#include "render_settings.hpp"
#include "ecology.hpp"

#include <windows.h>

#include <filesystem>

namespace voxel {

struct AlpineAtmosphereRegion {
    Vec up, across, along;
    double phase, span, floor, bend;
};

struct Camera {
    Vec eye, right, up, forward;
    double nearPlane, farPlane;
    bool lodTint, wireframe;
    Vec planetCenter{};
    RenderSettings settings{};
    TerrainPreset terrain{TerrainPreset::Classic};
    std::uint32_t terrainSeed{};
    double timeSeconds{};
    Vec sunDirection{0.45, 0.25, 0.86};
    std::optional<float> foliageTime;
    std::optional<AlpineAtmosphereRegion> alpineRegion;
    std::optional<std::uint32_t> selectedEcologyIndex;
    std::optional<unsigned> ecologyPreviewLod;
    std::uint64_t cloudWeatherSeed{};
};

struct EcologyDrawStats {
    std::size_t candidates{}, nearInstances{}, middleInstances{}, farInstances{}, shadowInstances{}, distanceCasters{};
};

struct RenderDiagnostics {
    double maxHdrComponent{};
    std::size_t geometryPixels{}, invalidValues{};
    std::array<std::size_t, 4> shadowPixels{};
    unsigned shadowResolution{};
    bool debugLayer{};
    std::size_t cloudPixels{};
    double maxCloudOpacity{};
    std::size_t taaHistoryPixels{}, cloudTracedPixels{}, cloudSkippedPixels{}, cloudFallbackPixels{};
    std::uint64_t cloudRaySteps{};
    bool temporalHistoryValid{};
    std::size_t movingObjectPixels{};
    double maxObjectMotionPixels{};
};

struct CloudGpuTiming {
    double integrationMs{}, reconstructionMs{};
    double stormCacheMs{};
    unsigned stormCacheUpdates{};
};
struct CloudWeatherInfo {
    Vec denseRegion;
    double generationMs{};
    double visibility{};
};
struct MaterialGpuTiming {
    // Historical comparison scope: GBuffer through tone mapping/readback.
    double geometryMs{}, atlasMs{}, materialMs{}, lightingMs{}, frameMs{};
    // Full rendering scope includes GPU uploads and CSM, excludes capture copies and Present.
    double totalMs{}, uploadMs{}, shadowMs{};
    double presentMs{}, fenceWaitMs{};
    bool vsyncEnabled{true}, tearingEnabled{};
    unsigned charts{}, graphErrors{}, packFailures{}, packingFeatures{};
    double atlasScale{1};
    std::uint64_t atlasBytes{}, materialBytes{};
};
struct GpuMemoryInfo {
    std::uint64_t usage{}, budget{};
    bool available{}, shared{};
};
// Planet-local volumetric paint; independent of triangles, LOD and camera origin.
struct SurfaceMaterialEdit { Vec center; double radius{3}; unsigned layer{}; double strength{1}; };

class Dx12Renderer {
public:
    enum class Mode { Planet, Studio };
    Dx12Renderer(HWND window, bool forceWarp, bool debug = false, Mode mode = Mode::Planet);
    ~Dx12Renderer();
    void setTerrain(const std::vector<Vertex>& terrain);
    bool usingTerrainPages() const;
    void clearTerrain();
    void stageTerrainPage(Key page, Box bounds, const std::vector<GpuVertex>& vertices);
    // Recreate a visible page from the already published CPU generation. This
    // must not publish any pending replacement terrain/collision generation.
    void setResidentTerrainPage(Key page, Box bounds, const std::vector<GpuVertex>& vertices);
    void setResidentModel(std::uint64_t instance, Box bounds, const std::vector<GpuVertex>& vertices);
    void setEcology(const EcologySnapshot* ecology);
    std::optional<std::uint32_t> pickEcology(int x, int y);
    EcologyDrawStats ecologyDrawStats() const;
    bool terrainUploadsReady() const;
    void publishTerrainPages(const std::vector<Key>& removals, bool smooth);
    bool terrainTransitionActive() const;
    std::size_t terrainTransitionPages() const;
    void setClipmapLines(const std::vector<Vertex>& lines);
    void setShadowResolution(int resolution);
    void resetTemporalHistory();
    void enableCloudGpuTiming();
    void prepareCloudWeather(TerrainPreset terrain, std::uint64_t seed);
    std::optional<CloudWeatherInfo> cloudWeatherInfo(TerrainPreset terrain, std::uint64_t seed) const;
    void setMaterialEdits(const std::vector<SurfaceMaterialEdit>& edits);
    void setFramePipelining(bool enabled);
    void setCaptureResolution(unsigned width, unsigned height);
    void draw(const Camera& camera, const std::vector<Vertex>& objects, const std::filesystem::path& capture = {}, bool inspectPipeline = false);
    RenderDiagnostics diagnostics() const;
    CloudGpuTiming cloudGpuTiming() const;
    MaterialGpuTiming materialGpuTiming() const;
    GpuMemoryInfo gpuMemoryInfo() const;
    bool isWarp() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace voxel
