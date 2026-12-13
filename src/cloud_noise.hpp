#pragma once

#include "terrain.hpp"
#include <cstdint>
#include <vector>

namespace voxel {

struct CloudNoiseMip {
    unsigned edge;
    std::vector<std::uint8_t> rgba;
};

// Periodic, deterministic volume: weather noise, smooth value/Worley shape,
// fine erosion and an independent low-frequency weather channel.
std::vector<CloudNoiseMip> makeCloudNoise();

struct CloudWeatherKey {
    TerrainPreset terrain{};
    std::uint64_t seed{};
    bool operator==(const CloudWeatherKey& other) const { return terrain==other.terrain && seed==other.seed; }
    bool operator!=(const CloudWeatherKey& other) const { return !(*this==other); }
};
struct CloudWeatherMap {
    // Each mip contains six contiguous faces in Direct3D cube order.
    std::vector<CloudNoiseMip> mips;
    Vec denseRegion;
    double generationMs{};
};
CloudWeatherMap makeCloudWeather(CloudWeatherKey key);

enum class CloudStormForm : unsigned { Anvil, TwinTower, SquallLine, Cumulus };

struct CloudStormSite {
    Vec up;
    double radius, rise, phase, strength;
    CloudStormForm form;
    bool companion{};
    double height() const;
};
std::vector<CloudStormSite> makeCloudStormSites(std::uint32_t seed);

} // namespace voxel
