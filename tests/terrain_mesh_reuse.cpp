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
        if (argc > 1) dump.open(argv[1], std::ios::binary);
        std::size_t compared = 0, reusedTriangles = 0;
        double referenceMs = 0, reusedMs = 0;
        std::size_t rawMeshBytes = 0, indexedMeshBytes = 0;
        for (auto preset : terrainPresets) for (int shift : {-1, 0, 1}) {
            const Planet planet(42, preset);
            const Vec start = planet.surface(initialInvokerDirection(0, 42));
            Clipmap oldPlan(shift, planet.elevationRange(), &planet);
            std::size_t visits = 0;
            oldPlan.update({start}, true, visits, 64);
            const auto before = oldPlan.layout();
            const Vec moved = planet.surface(unit(start + frameAt(unit(start))[0] * (48 * gridSpacing(shift))));
            oldPlan.update({moved}, true, visits, 64);
            const auto& after = oldPlan.layout();
            const auto epoch = newTerrainSamplingEpoch();
            std::size_t checked = 0;
            for (const auto& [key, lod] : after) {
                if (key.level > 3 || !before.count(key) || before.at(key) != lod ||
                    neighborhood(before, key) == neighborhood(after, key)) continue;
                BuildStats priorStats;
                const auto previous = buildChunk(planet, before, key, Method::Grid, false, priorStats);
                if (previous->mesh.empty() || previous->interiorMesh.empty()) continue;
                const auto original = previous->mesh;
                rawMeshBytes += previous->meshMemoryBytes();
                previous->indexMesh();
                indexedMeshBytes += previous->meshMemoryBytes();
                if (previous->triangleCount() != original.size()) throw std::runtime_error("Indexed mesh changed triangle count");
                for (std::size_t i = 0; i < original.size(); ++i) {
                    const auto decoded = previous->triangleAt(i);
                    if (std::memcmp(&decoded, &original[i], sizeof(Triangle))) throw std::runtime_error("Indexed mesh changed double coordinates");
                }
                for (Method method : {Method::Grid, Method::Dag}) {
                    // Both backends use identical immutable samples; exercise
                    // Dense and HashDAG corner reads during boundary rebuilds.
                    BuildStats fullStats, cachedStats;
                    const auto full = buildChunk(planet, after, key, method, false, fullStats, nullptr, epoch);
                    const auto cached = buildChunk(planet, after, key, method, false, cachedStats, previous.get(), epoch);
                    if (dump.is_open()) {
                        const auto triangles = std::uint64_t(full->mesh.size());
                        dump.write(reinterpret_cast<const char*>(&triangles), sizeof(triangles));
                        dump.write(reinterpret_cast<const char*>(full->mesh.data()), std::streamsize(full->mesh.size() * sizeof(Triangle)));
                    }
                    if (full->mesh.size() != cached->mesh.size() ||
                        std::memcmp(full->mesh.data(), cached->mesh.data(), full->mesh.size() * sizeof(Triangle)) ||
                        full->rows.size() != cached->rows.size() ||
                        std::memcmp(full->rows.data(), cached->rows.data(), full->rows.size() * sizeof(CellRow)))
                        throw std::runtime_error("Interior reuse changed mesh vertices or cell classification");
                    if (bool(full->surfaceBounds) != bool(cached->surfaceBounds) ||
                        (full->surfaceBounds && (length(full->surfaceBounds->lo - cached->surfaceBounds->lo) ||
                                                length(full->surfaceBounds->hi - cached->surfaceBounds->hi))))
                        throw std::runtime_error("Interior reuse changed collision bounds");
                    for (int z = 0; z <= full->cells; ++z) for (int y = 0; y <= full->cells; ++y)
                        for (int x = 0; x <= full->cells; ++x)
                            if (full->field->get(x,y,z) != cached->field->get(x,y,z))
                                throw std::runtime_error("Interior reuse changed SDF samples");
                    referenceMs += fullStats.meshMs; reusedMs += cachedStats.meshMs;
                    for (const auto& span : previous->interiorMesh) reusedTriangles += span.count;
                    ++compared;
                }
                if (++checked == 4) break;
            }
            if (!checked) throw std::runtime_error("Missing transition-brick reuse coverage");
        }
        std::cout << "compared=" << compared << " reused_triangles=" << reusedTriangles
                  << " full_mesh_ms=" << referenceMs << " reused_mesh_ms=" << reusedMs
                  << " raw_mesh_bytes=" << rawMeshBytes << " indexed_mesh_bytes=" << indexedMeshBytes << " bit_exact=1\n";
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
