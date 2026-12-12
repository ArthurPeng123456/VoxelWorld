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

struct CloudStormSite {
    Vec up;
    double radius, rise, phase, strength;
};
std::vector<CloudStormSite> makeCloudStormSites(std::uint32_t seed);

} // namespace voxel
