#pragma once

#include "terrain.hpp"

#include <future>

namespace voxel {

enum class PlantKind {
    Grass, Meadow, Tussock, Clover, Carpet, Fern, Shrub, DryScrub, BerryShrub,
    Broadleaf, Birch, Pine, Shale, Pebbles, Boulder,
    Silvergrass, Rush, Lupine, Goldenrod, Iris, Maple, Willow, Count
};
constexpr unsigned plantKinds = unsigned(PlantKind::Count);
constexpr bool ecologyTree(PlantKind kind) {
    return (kind>=PlantKind::Broadleaf && kind<=PlantKind::Pine) || kind==PlantKind::Maple || kind==PlantKind::Willow;
}
constexpr bool ecologyHerb(PlantKind kind) {
    return kind<=PlantKind::Carpet || (kind>=PlantKind::Silvergrass && kind<=PlantKind::Iris);
}
constexpr bool ecologyRock(PlantKind kind) { return kind>=PlantKind::Shale && kind<=PlantKind::Boulder; }
constexpr Vec meadowPatchAxis{.083,-.037,.061}, meadowPatchAcross{-.041,.062,.028};
constexpr unsigned ecologyTiers = 3;
constexpr float ecologyFadeSeconds = 2.1f;
constexpr std::array ecologyFocusRanges{1075.0, 590.0, 345.0, 560.0, 76.0};

struct EcologyTileKey {
    int face, u, v;
    bool operator<(const EcologyTileKey& other) const {
        return std::tie(face, u, v) < std::tie(other.face, other.u, other.v);
    }
    bool operator==(const EcologyTileKey& other) const { return face == other.face && u == other.u && v == other.v; }
};

struct EcologyGpuInstance {
    float hi[3], scale;
    float lo[3], yaw;
    float up[3], shade;
    float transition, from, to;
    std::uint32_t kind;
};
static_assert(sizeof(EcologyGpuInstance) == 64);

struct EcologyObject {
    std::uint64_t id;
    std::uint32_t index;
};

struct EcologySnapshot {
    std::vector<EcologyGpuInstance> instances;
    std::vector<EcologyObject> objects;
    std::array<std::uint32_t, plantKinds> counts{};
    std::size_t activeTiles{}, fadingTiles{};
};

float ecologyTime();
float ecologyVisibility(const EcologyGpuInstance& instance, float time);
EcologyTileKey ecologyTileAt(Vec direction);
Vec ecologyTileCenter(EcologyTileKey key);
std::vector<EcologyGpuInstance> generateEcologyTile(const Planet& planet, std::uint64_t seed, EcologyTileKey key,
                                                   unsigned families = 15, std::vector<std::uint64_t>* ids = nullptr);
std::vector<EcologyTileKey> ecologyCollisionTiles(const std::vector<Vec>& positions);

class EcologyStream {
public:
    EcologyStream(const Planet& planet, std::uint64_t seed);
    ~EcologyStream();

    // A new snapshot can be uploaded immediately. Active generation never reads
    // mutable terrain chunks, and its planet remains alive until work joins.
    std::shared_ptr<const EcologySnapshot> update(const std::vector<Vec>& invokers, std::optional<Vec> cameraSurface = {});
    const EcologySnapshot* snapshot() const { return published_.get(); }
    bool pending() const { return work_.valid(); }

private:
    struct State;
    const Planet& planet_;
    std::uint64_t seed_;
    float nextRequest_{};
    std::shared_ptr<const EcologySnapshot> published_;
    std::unique_ptr<State> state_;
    std::future<std::shared_ptr<const EcologySnapshot>> work_;
};

} // namespace voxel
