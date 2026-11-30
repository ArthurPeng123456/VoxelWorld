#pragma once
#include <cstdint>
#include <vector>

namespace voxel {
struct TerrainMaterialMip {
    unsigned edge{}, depth{};
    // Linear albedo modulation/roughness and signed gradient/second moment.
    std::vector<std::uint8_t> color, gradient;
};
std::vector<TerrainMaterialMip> makeTerrainMaterial(bool volume, unsigned edge = 128);
}
