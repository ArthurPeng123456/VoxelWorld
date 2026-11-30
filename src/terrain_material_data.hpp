#pragma once
#include <cstdint>
#include <vector>
#include <array>

namespace voxel {
struct TerrainMaterialMip {
    unsigned edge{}, depth{};
    // Linear albedo modulation/roughness and signed gradient/second moment.
    std::vector<std::uint8_t> color, gradient;
};
std::vector<TerrainMaterialMip> makeTerrainMaterial(bool volume, unsigned edge = 128);
inline constexpr unsigned surfaceLayerCount = 4;
struct SurfaceLayerData {
    std::vector<TerrainMaterialMip> mips;
    std::vector<std::vector<std::uint8_t>> gaussian;
    // 256 columns, one prefiltered inverse histogram row per source mip, RGBA.
    std::vector<std::uint8_t> inverse;
};
std::array<SurfaceLayerData, surfaceLayerCount> makeSurfaceLibrary(unsigned edge = 128);
}
