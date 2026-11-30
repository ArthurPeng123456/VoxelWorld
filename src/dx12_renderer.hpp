#pragma once

#include "render_coordinates.hpp"
#include "render_settings.hpp"

#include <windows.h>

#include <filesystem>

namespace voxel {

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
};
struct MaterialGpuTiming {
    // Historical comparison scope: GBuffer through tone mapping/readback.
    double geometryMs{}, atlasMs{}, materialMs{}, lightingMs{}, frameMs{};
    // Full rendering scope includes GPU uploads and CSM, excludes capture copies and Present.
    double totalMs{}, uploadMs{}, shadowMs{};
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
    Dx12Renderer(HWND window, bool forceWarp, bool debug = false);
    ~Dx12Renderer();
    void setTerrain(const std::vector<Vertex>& terrain);
    bool usingTerrainPages() const;
    void clearTerrain();
    void stageTerrainPage(Key page, Box bounds, const std::vector<GpuVertex>& vertices);
    // Recreate a visible page from the already published CPU generation. This
    // must not publish any pending replacement terrain/collision generation.
    void setResidentTerrainPage(Key page, Box bounds, const std::vector<GpuVertex>& vertices);
    bool terrainUploadsReady() const;
    void publishTerrainPages();
    void setClipmapLines(const std::vector<Vertex>& lines);
    void setShadowResolution(int resolution);
    void resetTemporalHistory();
    void enableCloudGpuTiming();
    void setMaterialEdits(const std::vector<SurfaceMaterialEdit>& edits);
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
