#pragma once

#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace voxel {

inline constexpr std::array<int, 3> shadowResolutions{1024, 2048, 4096};
inline constexpr double referenceAtmosphereHeightKm = 100;
inline constexpr std::array<int, 3> cloudStepCounts{32, 64, 96};
inline constexpr std::array<int, 3> taaSampleCounts{8, 16, 32};
constexpr bool validShadowResolution(int resolution) {
    for (int supported : shadowResolutions) if (resolution == supported) return true;
    return false;
}

enum class ToneMapping { Aces, Reinhard, Linear };
enum class TerrainMaterial { Legacy, Triplanar, Biplanar, Stochastic, Solid };
enum class MaterialAtlas { Off, Grid, FastAtlas, Tabi };
inline constexpr std::array<const wchar_t*,5> terrainMaterialLabels{
    L"Legacy procedural", L"Triplanar (3 projections)", L"Biplanar (2 projections)",
    L"Stochastic (1 projection + TAA)", L"Solid 3D + surface gradient"};
inline constexpr std::array<const char*,5> terrainMaterialNames{"legacy","triplanar","biplanar","stochastic","solid"};
inline constexpr std::array<const wchar_t*,4> materialAtlasLabels{L"Direct shading",L"Grid atlas baseline",L"FastAtlas (2025)",L"TABI (2026)"};
inline constexpr std::array<const char*,4> materialAtlasNames{"off","grid","fastatlas","tabi"};
inline constexpr std::array<const wchar_t*,3> detilingLabels{L"Periodic (comparison)",L"Random tiles",L"Histogram-preserving random tiles"};
inline constexpr std::array<const char*,3> detilingNames{"off","random","histogram"};

struct RenderSettings {
    bool vsyncEnabled{true};
    bool freeCameraGroundGuard{true};
    double cameraClearanceM{0.3};
    TerrainMaterial terrainMaterial{TerrainMaterial::Biplanar};
    MaterialAtlas materialAtlas{MaterialAtlas::Off};
    double materialPeriodM{2}, materialNormalStrength{1}, materialContrast{1};
    double materialLodBias{}, materialVariance{1}, materialShadingRate{1};
    int materialAtlasResolution{2048};
    bool surfaceEnabled{true},surfaceLayers{true},surfaceHeightBlend{true},surfaceMacro{true},surfaceDistanceLod{true};
    int surfaceDetiling{2},surfaceLayerLimit{2},surfacePaintLayer{};
    double surfaceHeightWidth{0.18},surfaceMacroStrength{0.25},surfaceMacroScale{48};
    double surfaceLodStart{0.08},surfaceLodEnd{0.65},surfaceBrushRadius{3};
    bool shadowsEnabled{true};
    int shadowResolution{shadowResolutions.front()};
    double shadowDistanceKm{200}, shadowSplitBlend{0.85};
    double shadowNearDistanceM{64};
    double shadowNormalBias{1}, shadowDepthBias{1};
    bool atmosphereEnabled{true};
    double atmosphereHeightKm{referenceAtmosphereHeightKm}, rayleighHeightKm{8}, mieHeightKm{1.2};
    double rayleighStrength{1}, mieStrength{1}, mieAnisotropy{0.76};
    bool cloudsEnabled{true};
    int cloudSteps{64};
    double cloudBaseKm{6}, cloudThicknessKm{8}, cloudCoverage{0.5}, cloudDensity{1};
    double cloudWeatherKm{1400}, cloudFormationKm{45}, cloudWindSpeed{25};
    double cloudDetailStrength{1}, cloudSelfShadowStrength{1}, cloudStormStrength{};
    double cloudSeaStrength{};
    bool taaEnabled{true}, cloudTemporalEnabled{true};
    int taaSamples{16}, cloudSampling{1}; // Full / two-phase checkerboard / four-phase 2x2.
    double taaHistoryWeight{0.9}, taaJitter{1}, taaVarianceGamma{1.25}, taaDepthThreshold{0.01};
    double taaMotionResponse{0.2}, taaSharpen{0.15}, taaCutDistanceKm{200}, taaCutAngle{45};
    double cloudHistoryWeight{0.92}, cloudDepthThreshold{0.2}, cloudRayJitter{0.85};
    double exposureEV{};
    ToneMapping toneMapping{ToneMapping::Aces};
    bool ecologyWind{true}, ecologyDistanceShadows{true}, ecologyContactShadows{true}, ecologyValleyFog{true};
};

struct AtmosphereDimensions { double thickness, rayleighScale, mieScale; };

constexpr AtmosphereDimensions atmosphereDimensions(const RenderSettings& settings) {
    // Stretch the density profile and its outer boundary together. The scale
    // height controls describe the reference profile at 100 km thickness.
    const double scale = 1000 * settings.atmosphereHeightKm / referenceAtmosphereHeightKm;
    return {1000 * settings.atmosphereHeightKm, scale * settings.rayleighHeightKm, scale * settings.mieHeightKm};
}

struct RenderParameter {
    const wchar_t* option;
    const wchar_t* label;
    double RenderSettings::*value;
    double minimum, maximum;
};

inline constexpr std::array shadowParameters{
    RenderParameter{L"--shadow-distance-km", L"Distance cap (km)", &RenderSettings::shadowDistanceKm, 1, 1000},
    RenderParameter{L"--shadow-near-distance-m", L"Near cascade range (m)", &RenderSettings::shadowNearDistanceM, 4, 4096},
    RenderParameter{L"--shadow-split-blend", L"Log split weight", &RenderSettings::shadowSplitBlend, 0, 1},
    RenderParameter{L"--shadow-normal-bias", L"Normal bias multiplier", &RenderSettings::shadowNormalBias, 0, 8},
    RenderParameter{L"--shadow-depth-bias", L"Depth bias multiplier", &RenderSettings::shadowDepthBias, 0, 8}
};
inline constexpr std::array terrainMaterialParameters{
    RenderParameter{L"--material-period-m",L"Detail period (m)",&RenderSettings::materialPeriodM,0.125,64},
    RenderParameter{L"--material-normal",L"Normal strength",&RenderSettings::materialNormalStrength,0,4},
    RenderParameter{L"--material-contrast",L"Color contrast",&RenderSettings::materialContrast,0,3},
    RenderParameter{L"--material-lod-bias",L"Mip bias",&RenderSettings::materialLodBias,-3,4},
    RenderParameter{L"--material-variance",L"Normal variance to roughness",&RenderSettings::materialVariance,0,3},
    RenderParameter{L"--material-shading-rate",L"Atlas shading rate",&RenderSettings::materialShadingRate,0.25,2}
};
inline constexpr std::array surfaceParameters{
    RenderParameter{L"--surface-height-width",L"Height blend width",&RenderSettings::surfaceHeightWidth,0.01,1},
    RenderParameter{L"--surface-macro-strength",L"Macro variation strength",&RenderSettings::surfaceMacroStrength,0,1},
    RenderParameter{L"--surface-macro-scale-m",L"Patch scale (m)",&RenderSettings::surfaceMacroScale,4,4096},
    RenderParameter{L"--surface-lod-start",L"LOD fade start (tile/pixel)",&RenderSettings::surfaceLodStart,0.001,2},
    RenderParameter{L"--surface-lod-end",L"LOD fade end (tile/pixel)",&RenderSettings::surfaceLodEnd,0.002,4},
    RenderParameter{L"--surface-brush-radius-m",L"Paint radius (m)",&RenderSettings::surfaceBrushRadius,0.1,100}
};
inline constexpr std::array cameraParameters{
    RenderParameter{L"--camera-clearance-m",L"Ground clearance (m)",&RenderSettings::cameraClearanceM,0.05,100}
};
inline constexpr std::array atmosphereParameters{
    RenderParameter{L"--atmosphere-height-km", L"Thickness (km)", &RenderSettings::atmosphereHeightKm, 1, 1000},
    RenderParameter{L"--rayleigh-height-km", L"Rayleigh scale (km at 100 km)", &RenderSettings::rayleighHeightKm, 0.1, 100},
    RenderParameter{L"--mie-height-km", L"Mie scale (km at 100 km)", &RenderSettings::mieHeightKm, 0.1, 100},
    RenderParameter{L"--rayleigh-strength", L"Rayleigh strength", &RenderSettings::rayleighStrength, 0, 8},
    RenderParameter{L"--mie-strength", L"Mie strength", &RenderSettings::mieStrength, 0, 8},
    RenderParameter{L"--mie-anisotropy", L"Mie anisotropy", &RenderSettings::mieAnisotropy, -0.95, 0.95}
};
inline constexpr std::array hdrParameters{
    RenderParameter{L"--exposure", L"Exposure (EV)", &RenderSettings::exposureEV, -10, 10}
};
inline constexpr std::array cloudParameters{
    RenderParameter{L"--cloud-base-km", L"Base altitude (km)", &RenderSettings::cloudBaseKm, 0.1, 200},
    RenderParameter{L"--cloud-thickness-km", L"Thickness (km)", &RenderSettings::cloudThicknessKm, 0.2, 100},
    RenderParameter{L"--cloud-coverage", L"Weather coverage", &RenderSettings::cloudCoverage, 0, 1},
    RenderParameter{L"--cloud-density", L"Extinction multiplier", &RenderSettings::cloudDensity, 0, 4},
    RenderParameter{L"--cloud-weather-km", L"Weather scale (km)", &RenderSettings::cloudWeatherKm, 300, 4000},
    RenderParameter{L"--cloud-formation-km", L"Formation scale (km)", &RenderSettings::cloudFormationKm, 5, 150},
    RenderParameter{L"--cloud-wind-speed", L"Wind speed (m/s)", &RenderSettings::cloudWindSpeed, 0, 300},
    RenderParameter{L"--cloud-detail", L"Fine detail strength", &RenderSettings::cloudDetailStrength, 0, 2},
    RenderParameter{L"--cloud-self-shadow", L"Self-shadow strength", &RenderSettings::cloudSelfShadowStrength, 0, 2},
    RenderParameter{L"--cloud-storm-strength", L"Cumulonimbus strength", &RenderSettings::cloudStormStrength, 0, 1},
    RenderParameter{L"--cloud-sea-strength", L"Large cloud systems", &RenderSettings::cloudSeaStrength, 0, 1}
};
inline constexpr std::array taaParameters{
    RenderParameter{L"--taa-history", L"History weight", &RenderSettings::taaHistoryWeight, 0, 0.98},
    RenderParameter{L"--taa-jitter", L"Jitter spread (pixels)", &RenderSettings::taaJitter, 0, 1.5},
    RenderParameter{L"--taa-variance", L"Variance clip gamma", &RenderSettings::taaVarianceGamma, 0.5, 3},
    RenderParameter{L"--taa-depth-threshold", L"Depth rejection ratio", &RenderSettings::taaDepthThreshold, 0.0005, 0.1},
    RenderParameter{L"--taa-motion-response", L"Motion response", &RenderSettings::taaMotionResponse, 0, 1},
    RenderParameter{L"--taa-sharpen", L"Output sharpening", &RenderSettings::taaSharpen, 0, 1},
    RenderParameter{L"--taa-cut-distance-km", L"Camera cut distance (km)", &RenderSettings::taaCutDistanceKm, 1, 2000},
    RenderParameter{L"--taa-cut-angle", L"Camera cut angle (deg)", &RenderSettings::taaCutAngle, 10, 120}
};
inline constexpr std::array cloudTemporalParameters{
    RenderParameter{L"--cloud-history", L"History weight", &RenderSettings::cloudHistoryWeight, 0, 0.98},
    RenderParameter{L"--cloud-depth-threshold", L"Depth rejection ratio", &RenderSettings::cloudDepthThreshold, 0.01, 0.75},
    RenderParameter{L"--cloud-ray-jitter", L"Ray jitter strength", &RenderSettings::cloudRayJitter, 0, 1}
};

inline bool sameHistorySettings(const RenderSettings& a, const RenderSettings& b) {
    if (a.terrainMaterial != b.terrainMaterial || a.materialAtlas != b.materialAtlas ||
        a.materialAtlasResolution != b.materialAtlasResolution) return false;
    if(a.surfaceEnabled!=b.surfaceEnabled || a.surfaceLayers!=b.surfaceLayers || a.surfaceHeightBlend!=b.surfaceHeightBlend || a.surfaceMacro!=b.surfaceMacro ||
       a.surfaceDistanceLod!=b.surfaceDistanceLod || a.surfaceDetiling!=b.surfaceDetiling || a.surfaceLayerLimit!=b.surfaceLayerLimit)return false;
    if (a.shadowsEnabled != b.shadowsEnabled || a.shadowResolution != b.shadowResolution ||
        a.atmosphereEnabled != b.atmosphereEnabled || a.cloudsEnabled != b.cloudsEnabled ||
        a.cloudSteps != b.cloudSteps || a.taaEnabled != b.taaEnabled || a.taaSamples != b.taaSamples ||
        a.cloudTemporalEnabled != b.cloudTemporalEnabled || a.cloudSampling != b.cloudSampling) return false;
    const auto equal = [&](const auto& parameters) {
        for (const auto& parameter : parameters) if (a.*parameter.value != b.*parameter.value) return false;
        return true;
    };
    // Histories store unexposed linear HDR; exposure and tone mapping are post effects.
    return equal(terrainMaterialParameters) && equal(surfaceParameters) && equal(shadowParameters) && equal(atmosphereParameters) && equal(cloudParameters) &&
           equal(taaParameters) && equal(cloudTemporalParameters);
}

inline std::optional<double> readRenderParameter(const std::wstring& text, const RenderParameter& parameter) {
    try {
        std::size_t used = 0;
        const double value = std::stod(text, &used);
        if (used == text.size() && std::isfinite(value) && value >= parameter.minimum && value <= parameter.maximum)
            return value;
    } catch (const std::invalid_argument&) {
    } catch (const std::out_of_range&) {}
    return {};
}

} // namespace voxel
