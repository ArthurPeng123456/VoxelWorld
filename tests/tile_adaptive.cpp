// Verifies the TileAdaptive backend: coarse leaves may never deviate from the
// dense samples by more than the tolerance, may never flip a sign, and the corner
// path (which resolves a single leaf per cell) must agree with the dense field in
// the same bound.

#include "world.hpp"
#include "invoker_navigation.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace voxel;

namespace {

std::vector<float> sampleField(const Planet& planet, Vec origin, int count, double spacing) {
    std::vector<float> values(std::size_t(count) * count * count);
    for (int z = 0; z < count; ++z) for (int y = 0; y < count; ++y) for (int x = 0; x < count; ++x)
        values[(std::size_t(z) * count + y) * count + x] =
            planet.sdf(origin + Vec{double(x), double(y), double(z)} * spacing);
    return values;
}

// Same band the backend uses to decide which bricks keep payloads.
double bandOf(double spacing) { return std::max(2.0 * spacing, std::sqrt(3.0) * spacing + 0.04); }

struct Checked {
    std::size_t samples{}, inBand{};
    double worst = 0;
    std::size_t adaptiveBytes{}, denseBytes{};
};

Checked verify(const Planet& planet, TerrainPreset preset, std::uint64_t seed, double spacing, int count,
               double ratio) {
    const Vec surface = planet.surface(initialInvokerDirection(0, seed));
    const Vec up = unit(surface);
    // Centre the chunk on the surface so it actually straddles the zero set.
    const Vec origin = surface - up * (spacing * count * 0.5);
    const std::vector<float> values = sampleField(planet, origin, count, spacing);

    tileAdaptiveToleranceRatio = ratio;
    const auto palettes = std::make_shared<AdaptivePalettes>();
    const auto dense = makeStorage(Method::Grid, count, values, false, spacing, origin);
    const auto adaptive = makeStorage(Method::TileAdaptive, count, values, false, spacing, origin, nullptr,
                                      DagEncoding::Svdag, {}, {}, palettes);

    const double tolerance = spacing * ratio;
    const double band = bandOf(spacing);
    const double slack = 1e-5;  // float round-off in the trilinear read
    Checked result;
    result.adaptiveBytes = adaptive->bytes();
    result.denseBytes = dense->bytes();

    for (int z = 0; z < count; ++z) for (int y = 0; y < count; ++y) for (int x = 0; x < count; ++x) {
        const float exact = dense->get(x, y, z);
        const float mine = adaptive->get(x, y, z);
        ++result.samples;
        if (!std::isfinite(mine)) throw std::runtime_error("TileAdaptive produced a non-finite sample");
        if (exact != 0.0f && (mine > 0.0f) != (exact > 0.0f))
            throw std::runtime_error("TileAdaptive flipped a sign at " + std::to_string(x) + "," +
                                     std::to_string(y) + "," + std::to_string(z));
        if (std::abs(exact) > band) continue;  // outside the band the backend stores +/-band by design
        ++result.inBand;
        result.worst = std::max(result.worst, double(std::abs(mine - exact)));
        if (std::abs(double(mine - exact)) > tolerance + slack)
            throw std::runtime_error("TileAdaptive exceeded its tolerance at " + std::to_string(x) + "," +
                                     std::to_string(y) + "," + std::to_string(z) + ": " +
                                     std::to_string(std::abs(mine - exact)) + " > " + std::to_string(tolerance));
    }

    // The corner path resolves one leaf per cell, so a cell that straddles two
    // leaves is where a broken leaf boundary would show up first.
    for (int z = 0; z + 1 < count; ++z) for (int y = 0; y + 1 < count; ++y) for (int x = 0; x + 1 < count; ++x) {
        const auto a = adaptive->corners({x, y, z});
        const auto d = dense->corners({x, y, z});
        for (int i = 0; i < 8; ++i) {
            if (d[std::size_t(i)] != 0.0f && (a[std::size_t(i)] > 0.0f) != (d[std::size_t(i)] > 0.0f))
                throw std::runtime_error("TileAdaptive flipped a corner sign");
            if (std::abs(d[std::size_t(i)]) > band) continue;
            if (std::abs(double(a[std::size_t(i)] - d[std::size_t(i)])) > tolerance + slack)
                throw std::runtime_error("TileAdaptive corner " + std::to_string(i) + " at " + std::to_string(x) + "," +
                                         std::to_string(y) + "," + std::to_string(z) + " is " +
                                         std::to_string(a[std::size_t(i)]) + " instead of " +
                                         std::to_string(d[std::size_t(i)]) + " (tolerance " +
                                         std::to_string(tolerance) + ")");
        }
    }
    std::cout << "preset=" << name(preset) << " seed=" << seed << " spacing=" << spacing << " cells=" << count
              << " tolerance_ratio=" << ratio << " in_band=" << result.inBand
              << " worst_error=" << result.worst << " adaptive_bytes=" << result.adaptiveBytes
              << " dense_bytes=" << result.denseBytes << '\n';
    return result;
}

}  // namespace

int main() {
    try {
        constexpr int count = 33;  // 32 cells per edge, 4 bricks per edge
        std::size_t runs = 0;
        for (TerrainPreset preset : terrainPresets) {
            const Planet planet(42, preset);
            for (double spacing : {2.0, 0.5}) {
                for (double ratio : {0.0, 0.02, 0.05, 0.1}) {
                    const Checked checked = verify(planet, preset, 42, spacing, count, ratio);
                    if (checked.inBand == 0) throw std::runtime_error("Chunk did not contain a narrow band");
                    // Exact mode must reproduce the dense field bit for bit.
                    if (ratio == 0.0 && checked.worst != 0.0)
                        throw std::runtime_error("Exact TileAdaptive did not reproduce the dense samples");
                    ++runs;
                }
            }
        }
        // A narrow band on a large spacing is the case where the tolerance must
        // still hold while most bricks stay coarse.
        const Planet planet(7, TerrainPreset::Volcanic);
        for (double ratio : {0.02, 0.1}) {
            verify(planet, TerrainPreset::Volcanic, 7, 8.0, count, ratio);
            ++runs;
        }
        tileAdaptiveToleranceRatio = 0.02;
        std::cout << "runs=" << runs << " tile_adaptive_ok=1\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}