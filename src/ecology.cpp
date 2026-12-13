#include "ecology.hpp"
#include "render_coordinates.hpp"

#include <limits>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

namespace voxel {
namespace {

constexpr double tileSize = 80;
constexpr double carpetTileSize = 20;
constexpr unsigned carpetFamily = 4;
constexpr double tau = 6.283185307179586;
constexpr std::size_t maxResidentTiles = 768;

std::uint64_t mix(std::uint64_t x) {
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}
double rand01(std::uint64_t seed) { return (mix(seed) >> 11) * 0x1p-53; }
double smooth(double lo, double hi, double x) {
    const double t = std::clamp((x - lo) / (hi - lo), 0.0, 1.0);
    return t * t * (3 - 2 * t);
}

Vec onFace(int face, double u, double v) {
    Vec direction;
    const int axis = face / 2;
    direction[axis] = (face & 1) ? -planetRadius : planetRadius;
    direction[(axis + 1) % 3] = u;
    direction[(axis + 2) % 3] = v;
    return unit(direction);
}

double edge(int index, double width) { return std::clamp(index * width, -planetRadius, planetRadius); }
int indexAt(double coordinate, double width) {
    return int(std::floor(std::clamp(coordinate, -planetRadius, std::nextafter(planetRadius, 0.0)) / width));
}
Vec tileCenter(EcologyTileKey key, double width) {
    return onFace(key.face, (edge(key.u, width) + edge(key.u + 1, width)) / 2,
                            (edge(key.v, width) + edge(key.v + 1, width)) / 2);
}

std::uint64_t tileHash(std::uint64_t seed, EcologyTileKey key) {
    return mix(seed ^ mix((std::uint64_t(std::uint32_t(key.u)) << 32) | std::uint32_t(key.v)) ^
               (std::uint64_t(key.face) * 0xabc98388fb8fac03ULL));
}

EcologyGpuInstance pack(Vec position, Vec up, PlantKind kind, double size, double angle, double shade) {
    EcologyGpuInstance instance{};
    for (int axis = 0; axis < 3; ++axis) {
        const auto [hi, lo] = splitDouble(position[axis]);
        instance.hi[axis] = hi;
        instance.lo[axis] = lo;
        instance.up[axis] = float(up[axis]);
    }
    instance.scale = float(size);
    instance.yaw = float(angle);
    instance.shade = float(shade);
    instance.kind = unsigned(kind);
    instance.to = 1;
    return instance;
}

double rockClimate(EcologyClimate climate) {
    const auto byte=[](double value) { return unsigned(std::lround(255*std::clamp(value,0.0,1.0))); };
    return byte((climate.temperature+25)/55) | (byte(climate.moisture)<<8) | (byte(climate.rock)<<16);
}

double rockBurial(const Planet& planet, Vec ground, Vec normal, PlantKind kind, double scale, double angle) {
    const Vec tangent=unit(cross(std::abs(normal.z)<.9?Vec{0,0,1}:Vec{0,1,0},normal));
    const Vec across=cross(normal,tangent);
    const Vec right=tangent*std::cos(angle)+across*std::sin(angle);
    const Vec forward=cross(normal,right);
    const double radius=scale*(kind==PlantKind::Boulder?1.10:kind==PlantKind::Shale?.50:.60);
    double low=0;
    for (const Vec offset : {right*radius,right*(-radius),forward*(radius*.71),forward*(-radius*.71)}) {
        const Vec probe=ground+offset;
        low=std::min(low,dot(planet.surface(unit(probe))-probe,normal));
    }
    const double buried=scale*(kind==PlantKind::Boulder?.27:kind==PlantKind::Shale?.16:.09);
    return std::min(.42,.028+buried-low*.68);
}

struct NearbyTile { EcologyTileKey key; double distance; };
std::vector<NearbyTile> desiredTiles(const std::vector<Vec>& directions, double radius,
                                     std::size_t limit = maxResidentTiles, double width = tileSize) {
    std::map<EcologyTileKey, double> closest;
    for (const Vec dir : directions) {
        const auto components = abs(dir);
        const double major = std::max({components.x, components.y, components.z});
        for (int axis = 0; axis < 3; ++axis) {
            const auto projection = components[axis];
            // A center can cross a cube seam inside this radius.
            if (major - projection > (radius + 2 * width) * 2 / planetRadius) continue;
            const int face = axis * 2 + (dir[axis] < 0);
            const double u = dir[(axis + 1) % 3] * planetRadius / projection;
            const double v = dir[(axis + 2) % 3] * planetRadius / projection;
            const double extent = 3 * (radius + width);
            for (int y = indexAt(v - extent, width); y <= indexAt(v + extent, width); ++y)
                for (int x = indexAt(u - extent, width); x <= indexAt(u + extent, width); ++x) {
                    const EcologyTileKey key{face, x, y};
                    const double distance = length(tileCenter(key, width) - dir) * planetRadius;
                    if (distance > radius + width * 0.55) continue;
                    auto [it, inserted] = closest.try_emplace(key, distance);
                    if (!inserted) it->second = std::min(it->second, distance);
                }
        }
    }
    std::vector<NearbyTile> result;
    result.reserve(closest.size());
    for (const auto& [key, distance] : closest) result.push_back({key, distance});
    const auto nearer = [](const NearbyTile& a, const NearbyTile& b) {
        return a.distance == b.distance ? a.key < b.key : a.distance < b.distance;
    };
    if (result.size() > limit) {
        std::nth_element(result.begin(), result.begin() + limit, result.end(), nearer);
        result.resize(limit);
    }
    std::sort(result.begin(), result.end(), nearer);
    return result;
}

} // namespace

float ecologyTime() {
    static const auto start = Clock::now();
    return std::chrono::duration<float>(Clock::now() - start).count();
}

float ecologyVisibility(const EcologyGpuInstance& instance, float time) {
    const auto blend = float(smooth(0, ecologyFadeSeconds, time - instance.transition));
    return instance.from + (instance.to - instance.from) * blend;
}

EcologyTileKey ecologyTileAt(Vec d) {
    const auto weight = abs(d);
    const int axis = weight.x >= weight.y && weight.x >= weight.z ? 0 : weight.y >= weight.z ? 1 : 2;
    const auto scale = planetRadius / weight[axis];
    return {axis * 2 + (d[axis] < 0), indexAt(d[(axis + 1) % 3] * scale, tileSize),
            indexAt(d[(axis + 2) % 3] * scale, tileSize)};
}

Vec ecologyTileCenter(EcologyTileKey key) {
    return tileCenter(key, tileSize);
}

static std::vector<EcologyGpuInstance> generateTile(const Planet& planet, std::uint64_t seed, EcologyTileKey key,
                                                    unsigned families, double width,
                                                    std::vector<std::uint64_t>* ids = nullptr) {
    std::vector<EcologyGpuInstance> result;
    if (planet.preset() != TerrainPreset::Ecology) return result;
    const auto root = tileHash(seed, key);
    const double u0 = edge(key.u, width), u1 = edge(key.u + 1, width);
    const double v0 = edge(key.v, width), v1 = edge(key.v + 1, width);
    const Vec center = tileCenter(key, width);
    const Vec patchOrigin = center*planetRadius;
    const double patchPhase = std::remainder(dot(patchOrigin,meadowPatchAxis),tau);
    const double patchAcross = std::remainder(dot(patchOrigin,meadowPatchAcross),tau);
    const int axis = key.face / 2;
    const double areaScale = std::pow(std::abs(center[axis]), 3) * (u1 - u0) * (v1 - v0) / (width * width);
    constexpr int grids[]{9, 16, 48, 25, 49};
    for (unsigned family = 0; family < std::size(grids); ++family) {
        if (!(families & (1u << family))) continue;
        const bool carpet = family == carpetFamily;
        const int n = carpet ? int(grids[family] * width / carpetTileSize) : grids[family];
        for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) {
            const auto hash = mix(root ^ (std::uint64_t(family * 8192 + y * n + x) * 0x9e3779b97f4a7c15ULL));
            if (rand01(hash ^ 4369) > areaScale) continue;
            const Vec dir = onFace(key.face, u0 + (u1 - u0) * (x + 0.12 + 0.76 * rand01(hash ^ 93)) / n,
                                           v0 + (v1 - v0) * (y + 0.12 + 0.76 * rand01(hash ^ 113)) / n);
            const auto surface = planet.sampleSurface(dir, 0, carpet);
            const auto climate = planet.climate(dir, surface.elevation);
            const auto elevation = vegetationElevationBands(climate,surface.elevation);
            const double patch = planet.vegetationClustering(dir);
            const double plant = smooth(-4, 6, climate.temperature);
            const double fertile = smooth(0.27, 0.62, climate.moisture);
            const double dry = 1 - smooth(0.25, 0.46, climate.moisture);
            const double rocky = smooth(0.43, 0.73, climate.rock);
            const double r = rand01(hash ^ 7907);
            PlantKind kind;
            double probability, size;
            if (family == 0) {
                const double canopy = smooth(0.48, 0.73, climate.moisture) * smooth(-7, 9, climate.temperature);
                probability = canopy * smooth(0.29, 0.81, patch) * 0.95;
                kind = climate.temperature < 9 + 6 * r ? PlantKind::Pine :
                            r < 0.39 ? PlantKind::Birch : PlantKind::Broadleaf;
                size = 0.64 + 0.86 * r;
                if (climate.temperature>7 && climate.moisture<.63 && r<.29) {
                    kind=PlantKind::Maple;
                    probability=std::max(probability,.29*smooth(.425,.52,climate.moisture)*smooth(.51,.78,patch));
                    size=.84+1.23*r;
                } else if (climate.temperature>11 && climate.moisture>.62 && r>.77) {
                    kind=PlantKind::Willow;
                    size=.72+.53*r;
                }
                probability *= elevation.tree;
            } else if (family == 1) {
                probability = (0.68 * fertile * plant + 0.27 * dry * (0.3 + 0.7 * plant)) * smooth(0.23, 0.70, patch);
                const double meadow = smooth(.27,.36,climate.moisture) * (1-smooth(.49,.59,climate.moisture)) * plant;
                probability *= 1-meadow * (.98-.52*smooth(.64,.88,patch));
                probability = (probability + .12*elevation.scree*fertile*patch)*elevation.shrub;
                kind = dry > 0.6 ? PlantKind::DryScrub : fertile > 0.75 && r < 0.35 ? PlantKind::Fern :
                    r < 0.58 ? PlantKind::BerryShrub : PlantKind::Shrub;
                size = 0.49 + 0.95 * r;
            } else if (family == 2) {
                probability = plant * elevation.grass * smooth(.25, .40, climate.moisture) * (.70 + .30 * smooth(.10,.83,patch));
                kind = r < .10 ? PlantKind::Meadow : r < .23 ? PlantKind::Clover :
                       r < .47 ? PlantKind::Tussock : PlantKind::Grass;
                size = .64 + .85 * r;
            } else if (carpet) {
                probability = plant * elevation.grass * smooth(.27,.36,climate.moisture) * (.92 + .08 * patch);
                kind = PlantKind::Carpet;
                size = (.77 + .52 * r) * (.85 + .32 * patch);
            } else {
                probability = (0.055 + 0.81 * dry * rocky + 0.12 * (1 - plant) + 0.045 * dry) * (0.38 + 0.62 * patch) +
                              elevation.scree*(.43+.17*rocky);
                probability *= elevation.stone;
                kind = r < 0.12 ? PlantKind::Boulder : r < .41-.17*elevation.scree ? PlantKind::Shale : PlantKind::Pebbles;
                size = 0.48 + 1.10 * r;
            }
            if (rand01(hash ^ 12457) > probability) continue;
            if (family == 2) {
                const Vec offset = (dir-center)*planetRadius;
                const double along = patchPhase + dot(offset,meadowPatchAxis);
                const double across = patchAcross + dot(offset,meadowPatchAcross);
                const double drift = .58*std::sin(along+.8*std::sin(across)) + .42*std::cos(across);
                const double seedMix = rand01(hash ^ 29305);
                const double wet = climate.moisture;
                if (seedMix < .76*smooth(.15,.56,drift)*smooth(.32,.40,wet)*(1-smooth(.57,.67,wet))) {
                    kind = PlantKind::Silvergrass;
                    size = (.70+.44*r) * (.92+.19*patch);
                } else if (seedMix < .68*smooth(.12,.49,-drift)*smooth(.36,.43,wet)) {
                    kind = wet > .58 ? PlantKind::Iris : PlantKind::Lupine;
                    size = .67+.56*r;
                } else if (seedMix < .13 + .41*smooth(.66,1.0,patch)) {
                    kind = wet > .61 ? PlantKind::Rush : PlantKind::Goldenrod;
                    size = .65+.54*r;
                }
            }
            const bool rock=family==3;
            const auto normal = carpet ? surface.normal : planet.sampleSurface(dir,rock?.65:0).normal;
            const double slope = dot(normal,dir);
            const double support = family == 0 ? smooth(.69,.89,slope) : family == 3 ? smooth(.45,.67,slope) :
                                   family == 1 ? smooth(.56,.76,slope) : smooth(.67,.86,slope);
            if (rand01(hash ^ 17829)>support) continue;
            const Vec up=family==0?dir:rock?normal:unit(dir*.54+normal*.46,dir);
            const Vec ground=dir*(planetRadius+surface.elevation);
            const double angle=tau*rand01(hash^7719);
            const double sink=rock?rockBurial(planet,ground,normal,kind,size,angle):family==0?.36:.085;
            const Vec anchor=ground-(rock?normal:dir)*sink;
            result.push_back(pack(anchor,up,kind,size,angle,rock?rockClimate(climate):.78+.38*rand01(hash^195)));
            if (ids) {
                // Cube coordinates fit in 18 signed bits at the 80 m tile width.
                constexpr std::uint64_t mask = (1u << 18) - 1;
                const auto tileCode = (std::uint64_t(key.face) << 36) |
                    ((std::uint64_t(key.u) & mask) << 18) | (std::uint64_t(key.v) & mask);
                ids->push_back(1 + ((tileCode << 15) | (std::uint64_t(family) << 12) | unsigned(y * n + x)));
            }
        }
    }
    return result;
}

std::vector<EcologyGpuInstance> generateEcologyTile(const Planet& planet, std::uint64_t seed, EcologyTileKey key,
                                                  unsigned families, std::vector<std::uint64_t>* ids) {
    return generateTile(planet, seed, key, families, tileSize, ids);
}

std::vector<EcologyTileKey> ecologyCollisionTiles(const std::vector<Vec>& positions) {
    std::vector<Vec> directions;
    for (const auto p : positions)
        if (length(p) > planetRadius / 2) directions.push_back(unit(p));
    const double radius = std::clamp(236.0 * std::sqrt(3.0 / std::max<std::size_t>(1, directions.size())), 76.0, 290.0);
    std::vector<EcologyTileKey> tiles;
    for (const auto& tile : desiredTiles(directions, radius)) tiles.push_back(tile.key);
    std::sort(tiles.begin(), tiles.end());
    return tiles;
}

struct EcologyStream::State {
    using Layer = std::pair<EcologyTileKey, unsigned>;
    struct Tile {
        std::vector<EcologyGpuInstance> instances;
        std::vector<std::uint64_t> ids;
        float transition{}, from{}, to{1};
    };
    std::map<Layer, Tile> tiles;
    std::vector<Vec> previousDirections;
    std::optional<Vec> previousCamera;

    std::shared_ptr<const EcologySnapshot> update(const Planet& planet, std::uint64_t seed,
                                                 const std::vector<Vec>& positions, std::optional<Vec> camera) {
        std::vector<Vec> directions;
        for (Vec p : positions) if (length(p) > planetRadius / 2) directions.push_back(unit(p));
        if (camera) *camera = unit(*camera);
        const auto begins = ecologyTime();
        const auto moved = [](Vec a, Vec b) { return length(a - b) * planetRadius > 4; };
        const bool cameraMoved = camera.has_value() != previousCamera.has_value() ||
                                 (camera && moved(*camera, *previousCamera));
        const bool expired = std::any_of(tiles.begin(), tiles.end(), [&](const auto& entry) {
            return !entry.second.to && begins - entry.second.transition >= ecologyFadeSeconds;
        });
        if (!cameraMoved && !expired && directions.size() == previousDirections.size() &&
            std::equal(directions.begin(), directions.end(), previousDirections.begin(),
                       [&](Vec a, Vec b) { return !moved(a, b); })) return {};
        previousDirections = directions;
        previousCamera = camera;
        const double radius = std::clamp(236.0 * std::sqrt(3.0 / std::max<std::size_t>(1, directions.size())), 76.0, 290.0);
        const auto plan = desiredTiles(directions, radius);
        std::set<Layer> wanted;
        std::vector<Layer> missing;
        const auto request = [&](const std::vector<NearbyTile>& region, unsigned family) {
            for (const auto& t : region) {
                const Layer key{t.key, family};
                if (wanted.insert(key).second && !tiles.count(key)) missing.push_back(key);
            }
        };
        for (unsigned family = 0; family < ecologyFocusRanges.size(); ++family) {
            const bool carpet = family == carpetFamily;
            if (!carpet) request(plan, family);
            if (camera) request(desiredTiles({*camera}, ecologyFocusRanges[family], family == 0 ? 2800 : 950,
                                             carpet ? carpetTileSize : tileSize), family);
        }
        bool changed = !missing.empty();
        std::vector<std::pair<Layer, bool>> retarget;
        for (auto it = tiles.begin(); it != tiles.end();) {
            const auto key = it->first;
            auto& tile = it->second;
            const bool carpet = key.second == carpetFamily;
            const double width = carpet ? carpetTileSize : tileSize;
            const auto center = tileCenter(key.first, width);
            const bool insideGuard = tiles.size() + missing.size() <= wanted.size() + 240 &&
                ((camera && length(*camera - center) * planetRadius <= ecologyFocusRanges[key.second] + 0.95 * width) ||
                 (!carpet && std::any_of(directions.begin(), directions.end(), [&](Vec source) {
                    return length(source - center) * planetRadius <= radius + 0.95 * tileSize;
                 })));
            const bool target = wanted.count(key) || (tile.to > 0 && insideGuard);
            if (target != bool(tile.to)) {
                retarget.emplace_back(key, target);
                changed = true;
            }
            if (!target && !tile.to && begins - tile.transition >= ecologyFadeSeconds) {
                it = tiles.erase(it);
                changed = true;
            } else ++it;
        }
        if (!changed) return {};
        std::vector<Tile> generated(missing.size());
        if (!missing.empty()) {
            tbb::task_arena arena(4);
            arena.execute([&] {
                tbb::parallel_for(std::size_t(0), missing.size(), [&](std::size_t i) {
                    const auto [tile, family] = missing[i];
                    generated[i].instances = generateTile(planet, seed, tile, 1u << family,
                        family == carpetFamily ? carpetTileSize : tileSize,
                        family == 0 || family == 3 ? &generated[i].ids : nullptr);
                });
            });
        }
        const auto ready = ecologyTime();
        for (const auto& [key, target] : retarget) {
            auto& tile = tiles.at(key);
            const auto blend = float(smooth(0, ecologyFadeSeconds, ready - tile.transition));
            tile.from += (tile.to - tile.from) * blend;
            tile.transition = ready;
            tile.to = target ? 1.0f : 0.0f;
        }
        for (std::size_t i = 0; i < missing.size(); ++i) {
            generated[i].transition = ready + float(.22 * rand01(tileHash(seed, missing[i].first) + missing[i].second));
            tiles.emplace(missing[i], std::move(generated[i]));
        }
        auto result = std::make_shared<EcologySnapshot>();
        std::set<std::pair<bool, EcologyTileKey>> active, fading;
        for (const auto& [key, tile] : tiles) {
            if (tile.to) active.emplace(key.second == carpetFamily, key.first);
            else fading.emplace(key.second == carpetFamily, key.first);
            for (const auto& item : tile.instances) ++result->counts[item.kind];
        }
        result->activeTiles = active.size();
        result->fadingTiles = fading.size();
        std::array<std::size_t, plantKinds> offsets{};
        std::size_t total = 0;
        for (unsigned i = 0; i < plantKinds; ++i) {
            offsets[i] = total;
            total += result->counts[i];
        }
        result->instances.resize(total);
        for (const auto& [key, tile] : tiles) for (std::size_t i = 0; i < tile.instances.size(); ++i) {
            auto item = tile.instances[i];
            item.transition = tile.transition;
            item.from = tile.from;
            item.to = tile.to;
            const auto index = offsets[item.kind]++;
            if (!tile.ids.empty()) result->objects.push_back({tile.ids[i], std::uint32_t(index)});
            result->instances[index] = item;
        }
        std::sort(result->objects.begin(), result->objects.end(),
                  [](EcologyObject a, EcologyObject b) { return a.index < b.index; });
        return result;
    }
};

EcologyStream::EcologyStream(const Planet& planet, std::uint64_t seed)
    : planet_(planet), seed_(seed), state_(std::make_unique<State>()) {}
EcologyStream::~EcologyStream() = default;

std::shared_ptr<const EcologySnapshot> EcologyStream::update(const std::vector<Vec>& invokers, std::optional<Vec> cameraSurface) {
    std::shared_ptr<const EcologySnapshot> result;
    if (work_.valid() && work_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        result = work_.get();
        if (result) published_ = result;
    }
    const auto now = ecologyTime();
    if (!work_.valid() && now >= nextRequest_) {
        nextRequest_ = now + 0.28f;
        work_ = std::async(std::launch::async, [this, positions = invokers, cameraSurface] {
            return state_->update(planet_, seed_, positions, cameraSurface);
        });
    }
    return result;
}

} // namespace voxel
