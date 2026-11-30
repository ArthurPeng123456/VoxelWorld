#include "world.hpp"
#include "invoker_navigation.hpp"

#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace voxel;

int main(int argc, char** argv) {
    try {
        std::ofstream dump;
        if (argc > 1) { dump.open(argv[1], std::ios::binary); dump.exceptions(std::ios::badbit | std::ios::failbit); }
        std::uint64_t hash = 1469598103934665603ULL;
        std::size_t samples = 0;
        const auto append = [&](const void* data, std::size_t bytes) {
            const auto* p = static_cast<const unsigned char*>(data);
            for (std::size_t i = 0; i < bytes; ++i) { hash ^= p[i]; hash *= 1099511628211ULL; }
            if (dump.is_open()) dump.write(static_cast<const char*>(data), std::streamsize(bytes));
        };
        const auto start = Clock::now();
        // Alternate presets and seeds in the same thread so stale cached tile
        // metadata cannot accidentally survive a planet replacement.
        for (auto preset : terrainPresets) for (std::uint64_t seed : {42ULL, 9001ULL, 42ULL}) {
            const Planet planet(seed, preset);
            const auto planetStart = Clock::now();
            for (int site = 0; site < 8; ++site) {
                const Vec direction = initialInvokerDirection(std::size_t(site), seed);
                const Vec surface = planet.surface(direction);
                for (int level : {0, 2, 5, 8, 12, 16}) {
                    const double spacing = std::ldexp(1.0, level);
                    for (int z = -8; z <= 8; ++z) for (int y = -8; y <= 8; ++y) for (int x = -8; x <= 8; ++x) {
                        const Vec point = surface + Vec{double(x), double(y), double(z)} * spacing;
                        const float distance = planet.sdf(point);
                        const auto sample = planet.sampleSurface(unit(point), spacing);
                        const double values[]{sample.elevation, sample.normal.x, sample.normal.y, sample.normal.z, sample.craterMaterial};
                        if (!std::isfinite(distance) || !std::isfinite(sample.elevation) ||
                            std::abs(length(sample.normal) - 1) > 1e-12 || !std::isfinite(sample.craterMaterial))
                            throw std::runtime_error("Invalid procedural terrain sample");
                        append(&distance, sizeof(distance)); append(values, sizeof(values)); ++samples;
                    }
                }
            }
            std::cout << "preset=" << name(preset) << " seed=" << seed << " ms=" << milliseconds(planetStart)
                      << " cumulative_hash=" << hash << std::endl;
        }
        std::cout << "samples=" << samples << " hash=" << hash << " elapsed_ms=" << milliseconds(start) << std::endl;
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
