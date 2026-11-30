#include "terrain.hpp"
#include <atomic>

namespace voxel {
namespace {

constexpr int cells = 32;
constexpr int cellCount = cells * cells * cells;
// Impact candidate bins are independent of the periodic noise lattice. A
// 32-cell direction grid made every sample test many unrelated small craters.
constexpr int impactCells = 128;
constexpr int impactCellCount = impactCells * impactCells * impactCells;
constexpr double ejectaReach = 1.55;
constexpr double shieldReach = 3.25;

int gridIndex(int x, int y, int z) { return (z * cells + y) * cells + x; }
int directionCell(double coordinate) {
    return std::clamp(int((coordinate + 1) * (impactCells / 2)), 0, impactCells - 1);
}
int impactIndex(int x, int y, int z) { return (z * impactCells + y) * impactCells + x; }

template<bool withGradient>
double ramp(double lower, double upper, double value, double& slope) {
    const double t = std::clamp((value - lower) / (upper - lower), 0.0, 1.0);
    if constexpr (withGradient) slope = 6 * t * (1 - t) / (upper - lower);
    return t * t * (3 - 2 * t);
}

std::uint32_t craterHash(std::uint32_t x) {
    x = (x ^ (x >> 16)) * 0x7feb352dU;
    x = (x ^ (x >> 15)) * 0x846ca68bU;
    return x ^ (x >> 16);
}

Vec rotateCraterGrid(Vec p) {
    const double x = 0.8 * p.x - 0.6 * p.y;
    return {0.8 * x + 0.6 * p.z, 0.6 * p.x + 0.8 * p.y, -0.6 * x + 0.8 * p.z};
}

Vec unrotateCraterGradient(Vec p) {
    const double x = 0.8 * p.x - 0.6 * p.z;
    return {0.8 * x + 0.6 * p.y, -0.6 * x + 0.8 * p.y, 0.6 * p.x + 0.8 * p.z};
}

template<bool withGradient, std::size_t n>
double craterTiles(Vec direction, const std::array<int, n>& resolutions, std::uint32_t seed,
                   Vec& gradient, double* material, double spacing) {
    struct Tile {
        int column{}, row{}, resolution{};
        std::uint32_t seed{};
        double radius{}, supportSquared{}, centerX{}, centerY{}, age{}, radiusScale{}, depthScale{}, rimScale{};
        bool valid{}, present{};
    };
    static thread_local std::array<Tile, n> tiles{};
    const Vec magnitude = abs(direction);
    int faceAxis = magnitude.x >= magnitude.y ? 0 : 1;
    if (magnitude.z > magnitude[faceAxis]) faceAxis = 2;
    const int u = (faceAxis + 1) % 3, v = (faceAxis + 2) % 3;
    const double inv = 1 / magnitude[faceAxis];
    const double faceU = direction[u] * inv, faceV = direction[v] * inv;
    const double faceSign = direction[faceAxis] < 0 ? -1.0 : 1.0;
    const auto faceSeed = seed ^ (std::uint32_t(faceAxis * 2 + (faceSign < 0)) * 0x94d049bbU);
    double height = 0;
    for (std::size_t layer = 0; layer < n; ++layer) {
        const int resolution = resolutions[layer];
        const double scale = 0.5 * resolution;
        const double x = std::clamp((faceU + 1) * scale, 0.0, double(resolution));
        const double y = std::clamp((faceV + 1) * scale, 0.0, double(resolution));
        const int column = std::min(int(x), resolution - 1), row = std::min(int(y), resolution - 1);
        auto& tile = tiles[layer];
        if (!tile.valid || tile.seed != faceSeed || tile.column != column || tile.row != row || tile.resolution != resolution) {
            const auto key = std::uint32_t(column) * 0x9e3779b9U ^ std::uint32_t(row) * 0x85ebca77U;
            const auto h = craterHash(key ^ faceSeed ^ (std::uint32_t(resolution) * 0xc2b2ae3dU));
            const double size = double(h & 255) / 255;
            const double radius = 0.145 + 0.225 * size * size;
            const double support = 1.28 * radius, freeWidth = 1 - 2 * support;
            const double age = double(h >> 24) / 255;
            tile = {column, row, resolution, faceSeed, radius, support * support,
                support + freeWidth * (double((h >> 8) & 255) / 255),
                support + freeWidth * (double((h >> 16) & 255) / 255), age,
                radius * planetRadius / scale, 0.065 + 0.085 * age, 0.018 + 0.024 * age, true, h % 13 >= 2};
        }
        if (!tile.present) continue;
        const double radius = tile.radius;
        const double dx = x - column - tile.centerX, dy = y - row - tile.centerY;
        const double d2 = dx * dx + dy * dy;
        if (d2 >= tile.supportSquared) continue;

        // Each crater's rim fits entirely inside its tile. This also gives the
        // faces of the cube a continuous, zero-height boundary for this layer.
        const double r = std::sqrt(d2) / radius;
        const double radiusMeters = tile.radiusScale * (0.55 + 0.45 * magnitude[faceAxis]);
        const double age = tile.age;
        const double depth = std::min(128.0, radiusMeters * tile.depthScale);
        const double rim = std::min(53.0, radiusMeters * tile.rimScale);
        double bowlSlope{}, wallSlope{};
        const double bowl = 1 - ramp<withGradient>(0.18, 1.0, r, bowlSlope);
        const double wall = 1 - ramp<withGradient>(0.02, 0.28, std::abs(r - 1), wallSlope);
        height += rim * wall - depth * bowl;
        double unused;
        const double visibility = spacing > 0 ? ramp<false>(1.2 * spacing, 3.6 * spacing, radiusMeters, unused) : 1;
        if (material) {
            const double contribution = visibility * (0.52 * bowl + 0.72 * wall) * (0.55 + 0.45 * age);
            *material += (1 - *material) * contribution;
        }
        if constexpr (withGradient) {
            // Differentiate the normalized face coordinates and the local scale.
            double strength{};
            if (r > 1e-12)
                strength = (depth * bowlSlope + (r < 1 ? 1 : -1) * rim * wallSlope) * scale * inv /
                           (r * radius * radius);
            gradient[u] += visibility * dx * strength;
            gradient[v] += visibility * dy * strength;
            const double depthSlope = depth < 128 ? 0.45 * tile.radiusScale * tile.depthScale : 0;
            const double rimSlope = rim < 53 ? 0.45 * tile.radiusScale * tile.rimScale : 0;
            gradient[faceAxis] += visibility * faceSign *
                                  (rimSlope * wall - depthSlope * bowl - (dx * faceU + dy * faceV) * strength);
        }
    }
    return height;
}

}  // namespace

void Planet::buildGeology(std::uint64_t seed) {
    static std::atomic<std::uint64_t> generation{0};
    geologyGeneration_ = generation.fetch_add(1, std::memory_order_relaxed) + 1;
    auto random = [&seed] {
        seed += 0x9e3779b97f4a7c15ULL;
        auto value = seed;
        value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
        value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
        return ((value ^ (value >> 31)) >> 11) * 0x1p-53;
    };
    const auto direction = [&] {
        const double z = random() * 2 - 1;
        const double angle = random() * 6.283185307179586;
        const double radial = std::sqrt(1 - z * z);
        return Vec{radial * std::cos(angle), radial * std::sin(angle), z};
    };
    const bool mars = preset_ == TerrainPreset::Mars;
    craterSeed_ = craterHash(std::uint32_t(seed) ^ craterHash(std::uint32_t(seed >> 32)));
    const auto add = [&](Vec axis, double radius, double depth, double rim, double peak) {
        // Store the angular chord in unit-sphere coordinates. The transverse
        // direction gives the impact footprint a slight ellipticity.
        const double scale = radius / planetRadius;
        impacts_.push_back({axis, unit(cross(axis, direction())), 0.5 * scale * scale, depth, rim, peak});
    };

    // Seed landing sites in view of crater walls or calderas, then populate the
    // rest of the sphere with independent features at several distinct scales.
    constexpr int landingSites = 16;
    for (int i = 0; i < landingSites; ++i) {
        const auto axis = direction();
        const double radius = (mars ? 440 : 530) + 220 * random();
        add(axis, radius, mars ? 125 : 170, mars ? 36 : 72, mars ? 22 : 0);
    }
    if (mars) {
        struct ImpactBand { int count; double minRadius, maxRadius, depth, rim, peak; };
        constexpr ImpactBand bands[] = {
            {18, 390000, 660000, 1650, 430, 140},
            {96, 140000, 390000, 1220, 290, 160},
            {680, 43000, 145000, 590, 128, 110},
            {3850, 9000, 46000, 210, 65, 44}
        };
        for (const auto band : bands) for (int i = 0; i < band.count; ++i) {
            const auto axis = direction();
            const double draw = random();
            const double radius = band.minRadius * std::pow(band.maxRadius / band.minRadius, draw * draw);
            const double age = 0.62 + 0.38 * random();
            const double depth = band.depth * age * (0.83 + 0.37 * random());
            const double rim = band.rim * age * (0.78 + 0.40 * random());
            add(axis, radius, depth, rim, band.peak * age);
        }
    } else {
        for (int i = 0; i < 14; ++i) {
            const auto axis = direction();
            const double radius = 140000 + random() * 260000;
            const double depth = 880 + random() * 680;
            const double rim = 510 + random() * 220;
            add(axis, radius, depth, rim, 0);
        }
        for (int i = 0; i < 76; ++i) {
            const auto axis = direction();
            const double radius = 15000 + random() * 71000;
            const double depth = 440 + random() * 550;
            const double rim = 142 + random() * 155;
            add(axis, radius, depth, rim, 0);
        }
        for (int i = 0; i < 340; ++i) {
            const auto axis = direction();
            const double radius = 900 + std::pow(random(), 2) * 12500;
            add(axis, radius, std::min(radius * 0.088, 320.0), std::min(radius * 0.022, 101.0), 0);
        }
        for (int i = 0; i < landingSites; ++i) {
            const Vec center = impacts_[i].axis;
            const Vec across = unit(cross(center, {0, 0, 1}), {1, 0, 0});
            const Vec along = cross(center, across);
            for (int j = 0; j < 14; ++j) {
                const double angle = random() * 6.283185307179586;
                const double distance = (480 + 2900 * random()) / planetRadius;
                const double radius = 85 + 290 * std::pow(random(), 2);
                const Vec offset = (across * std::cos(angle) + along * std::sin(angle)) * distance;
                add(unit(center + offset), radius, radius * 0.28, radius * 0.075, 0);
            }
        }
    }

    std::vector<std::vector<unsigned>> buckets(impactCellCount);
    for (unsigned i = 0; i < impacts_.size(); ++i) {
        const auto& impact = impacts_[i];
        const double support = !mars && impact.rim >= 45 ? shieldReach : ejectaReach;
        const double reach = support * std::sqrt(2 * impact.width) + 1e-12;
        const Vec lo = impact.axis - splat(reach), hi = impact.axis + splat(reach);
        for (int z = directionCell(lo.z); z <= directionCell(hi.z); ++z)
            for (int y = directionCell(lo.y); y <= directionCell(hi.y); ++y)
                for (int x = directionCell(lo.x); x <= directionCell(hi.x); ++x)
                    buckets[impactIndex(x, y, z)].push_back(i);
    }
    impactOffsets_.reserve(impactCellCount + 1);
    for (const auto& bucket : buckets) {
        impactOffsets_.push_back(unsigned(impactIndices_.size()));
        impactIndices_.insert(impactIndices_.end(), bucket.begin(), bucket.end());
    }
    impactOffsets_.push_back(unsigned(impactIndices_.size()));
    noise_.resize(cellCount);
    for (auto& value : noise_) value = float(random() * 2 - 1);
}

template<bool withGradient>
double Planet::geologyNoise(Vec p, Vec& gradient, unsigned layer) const {
    const Vec origin{std::floor(p.x), std::floor(p.y), std::floor(p.z)};
    const Vec fraction = p - origin;
    const Vec t{fraction.x * fraction.x * (3 - 2 * fraction.x),
                fraction.y * fraction.y * (3 - 2 * fraction.y),
                fraction.z * fraction.z * (3 - 2 * fraction.z)};
    const auto at = [&](int dx, int dy, int dz) {
        return double(noise_[gridIndex((int(origin.x) + dx) & (cells - 1),
                                       (int(origin.y) + dy) & (cells - 1),
                                       (int(origin.z) + dz) & (cells - 1))]);
    };
    struct Lattice { std::uint64_t generation{}; Vec origin; std::array<double, 8> values; };
    static thread_local std::array<Lattice, 6> lattices{};
    auto& lattice = lattices[layer];
    if (lattice.generation != geologyGeneration_ || lattice.origin.x != origin.x ||
        lattice.origin.y != origin.y || lattice.origin.z != origin.z) {
        lattice = {geologyGeneration_, origin, {at(0,0,0), at(1,0,0), at(0,1,0), at(1,1,0),
                                             at(0,0,1), at(1,0,1), at(0,1,1), at(1,1,1)}};
    }
    const auto& values = lattice.values;
    const double a=values[0], b=values[1], c=values[2], d=values[3], e=values[4], f=values[5], g=values[6], h=values[7];
    const auto mix = [](double a, double b, double t) { return a + (b - a) * t; };
    const double x00 = mix(a, b, t.x), x10 = mix(c, d, t.x);
    const double x01 = mix(e, f, t.x), x11 = mix(g, h, t.x);
    const double y0 = mix(x00, x10, t.y), y1 = mix(x01, x11, t.y);
    if constexpr (withGradient) {
        gradient = {
            mix(mix(b - a, d - c, t.y), mix(f - e, h - g, t.y), t.z) * 6 * fraction.x * (1 - fraction.x),
            mix(x10 - x00, x11 - x01, t.z) * 6 * fraction.y * (1 - fraction.y),
            (y1 - y0) * 6 * fraction.z * (1 - fraction.z)
        };
    }
    return mix(y0, y1, t.z);
}

template<bool withGradient>
double Planet::sampleGeology(Vec d, Vec& gradient, double* craterMaterial, double spacing) const {
    const auto layer = [&](unsigned index, double frequency, Vec offset, double amplitude) {
        Vec slope;
        const double value = geologyNoise<withGradient>(d * frequency + offset, slope, index);
        if constexpr (withGradient) gradient = gradient + slope * (frequency * amplitude);
        return value * amplitude;
    };
    const auto ridge = [&](unsigned index, double frequency, Vec offset, double amplitude) {
        Vec slope;
        const double value = geologyNoise<withGradient>(d * frequency + offset, slope, index);
        const double crest = 1 - std::abs(value);
        if constexpr (withGradient) {
            const double sign = value > 0 ? -1 : value < 0 ? 1 : 0;
            gradient = gradient + slope * (sign * 3 * crest * crest * frequency * amplitude);
        }
        return (crest * crest * crest - 0.35) * amplitude;
    };
    const bool mars = preset_ == TerrainPreset::Mars;
    double relief;
    if (mars) {
        relief = layer(0, 11.5, {13, 56, 3}, 1250) + layer(1, 47, {61, 15, 27}, 610)
               + layer(2, planetRadius / 9500, {7, 9, 20}, 200) + layer(3, planetRadius / 1500, {49, 19, 72}, 95)
               + layer(4, planetRadius / 310, {86, 19, 52}, 32);
        constexpr std::array first{337, 5381, 55291};
        constexpr std::array second{1627, 17123};
        Vec rotatedSlope;
        relief += craterTiles<withGradient>(d, first, craterSeed_, gradient, craterMaterial, spacing);
        relief += craterTiles<withGradient>(rotateCraterGrid(d), second, craterSeed_, rotatedSlope, craterMaterial, spacing);
        if constexpr (withGradient) gradient = gradient + unrotateCraterGradient(rotatedSlope);
    } else {
        relief = layer(0, 12, {17, 20, 31}, 860) + ridge(1, 38, {59, 10, 4}, 2250)
               + ridge(2, planetRadius / 12800, {16, 40, 57}, 610) + ridge(3, planetRadius / 2950, {42, 13, 93}, -310)
               + ridge(4, planetRadius / 1320, {93, 19, 57}, -235) + layer(5, planetRadius / 330, {24, 28, 75}, 55);
    }

    double deepest = 0, highest = 0, basinMaterial = 0;
    Vec bowlSlope, rimSlope;
    const int bucket = impactIndex(directionCell(d.x), directionCell(d.y), directionCell(d.z));
    for (unsigned i = impactOffsets_[bucket]; i < impactOffsets_[bucket + 1]; ++i) {
        const auto& impact = impacts_[impactIndices_[i]];
        const double transverse = dot(d, impact.along);
        const double ellipticity = mars ? 0.18 : 0.56;
        const bool shielded = !mars && impact.rim >= 45;
        const double support = shielded ? shieldReach : ejectaReach;
        // Subtract the unit directions before squaring to retain precision for
        // craters tens of meters across on a multi-million-meter sphere.
        const Vec offset = d - impact.axis;
        const double distanceSquared = (0.5 * dot(offset, offset) + ellipticity * transverse * transverse) / impact.width;
        if (distanceSquared >= support * support) continue;
        const double r = std::sqrt(std::max(0.0, distanceSquared));
        double bowlDerivative{}, wallDerivative{}, ejectaDerivative{}, peakDerivative{};
        const double bowl = impact.depth * (1 - ramp<withGradient>(mars ? 0.27 : 0.47, 1.0, r, bowlDerivative));
        const double wall = impact.rim * (1 - ramp<withGradient>(0.02, 0.32, std::abs(r - 1), wallDerivative));
        const double ejecta = 0.18 * impact.rim * (1 - ramp<withGradient>(1.04, ejectaReach, r, ejectaDerivative));
        const double peak = impact.peak * (1 - ramp<withGradient>(0.06, 0.31, r, peakDerivative));
        double shieldDerivative{};
        const double shieldHeight = shielded ? 1.5 * impact.rim : 0;
        const double shield = shieldHeight * (1 - ramp<withGradient>(0.45, shieldReach, r, shieldDerivative));
        const double raised = wall + ejecta + peak + shield;
        if (mars && craterMaterial) {
            double unused;
            const double radiusMeters = std::sqrt(2 * impact.width) * planetRadius;
            const double visible = spacing > 0 ? ramp<false>(0.45 * spacing, 2.1 * spacing, radiusMeters, unused) : 1;
            const double material = 0.37 * bowl / impact.depth + 0.70 * wall / impact.rim;
            basinMaterial = std::max(basinMaterial, visible * material);
        }
        Vec radial;
        if constexpr (withGradient) if (r > 1e-12)
            radial = (offset + impact.along * (2 * ellipticity * transverse)) / (2 * impact.width * r);
        if (bowl > deepest) {
            deepest = bowl;
            if constexpr (withGradient) bowlSlope = radial * (-impact.depth * bowlDerivative);
        }
        if (raised > highest) {
            highest = raised;
            if constexpr (withGradient) {
                const double wallSign = r < 1 ? 1 : -1;
                rimSlope = radial * (wallSign * impact.rim * wallDerivative -
                                     0.18 * impact.rim * ejectaDerivative - impact.peak * peakDerivative -
                                     shieldHeight * shieldDerivative);
            }
        }
    }
    if (craterMaterial) *craterMaterial += (1 - *craterMaterial) * basinMaterial;
    if constexpr (withGradient) gradient = gradient + rimSlope - bowlSlope;
    return relief + highest - deepest;
}

template double Planet::sampleGeology<false>(Vec, Vec&, double*, double) const;
template double Planet::sampleGeology<true>(Vec, Vec&, double*, double) const;

}  // namespace voxel
