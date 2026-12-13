#pragma once

#include "ecology.hpp"
#include "voxel_models.hpp"

namespace voxel {

enum class EcologySurface : std::uint32_t {
    Flat, Bark, BirchBark, Leaf, BirchLeaf, Foliage, BirchFoliage, Needles, Scrub, Berries, Rock, Count
};

struct EcologyVertex {
    float position[3], normal[3];
    float uv[2];
    std::uint32_t color, surfaceAndPivot;
};
static_assert(sizeof(EcologyVertex) == 40);

struct EcologyPivot {
    float center[3], response;
    std::uint32_t parent;
    float phase, flutter, padding{};
};
static_assert(sizeof(EcologyPivot) == 32);

struct EcologyMeshRange { std::uint32_t first{}, count{}; };
struct EcologyMeshes {
    std::vector<EcologyVertex> vertices;
    std::vector<EcologyPivot> pivots;
    std::array<EcologyMeshRange, ecologyTiers * plantKinds> ranges;
};
EcologyMeshes makeEcologyMeshes();
std::shared_ptr<const ModelAsset> makeEcologyCollisionAsset(PlantKind kind);
ModelTransform ecologyModelTransform(const EcologyGpuInstance& instance);

struct EcologyTextureLevel { unsigned edge; std::vector<std::uint8_t> pixels; };
using EcologyTextures = std::array<std::vector<EcologyTextureLevel>, unsigned(EcologySurface::Count) - 1>;
EcologyTextures makeEcologyTextures();

} // namespace voxel
