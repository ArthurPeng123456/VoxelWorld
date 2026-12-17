#pragma once

#include "terrain.hpp"

namespace voxel {

enum class ShapeKind { Sphere, Capsule, Box };

struct Shape {
    ShapeKind kind;
    // Sphere: radius. Capsule: radius, unused, half length of its cylindrical segment.
    // Box: half extents. The capsule's axis is the third basis vector.
    Vec size;
    std::array<Vec, 3> axes{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    Vec direction(Vec local) const;
    Vec extents() const;
    double distance(Vec offset) const;
};

struct Hit {
    enum class State { Miss, Contact, Unresolved };
    State state{State::Miss};
    double fraction{1};
    Vec position{}, normal{};
    bool initial{};
    std::uint64_t instance{}; // Zero identifies terrain.
    bool ecology{}; // Model IDs for generated ecology and imported objects have separate namespaces.
};

struct BodyPose {
    Vec position;
    std::array<Vec, 3> axes;
};

using Chunks = std::map<Key, std::unique_ptr<Chunk>>;
class TerrainDag;
class ModelSnapshot;
Hit triangleRay(const Triangle& triangle, Vec from, Vec to);
Hit meshRay(const Chunks& chunks, Vec from, Vec to, Triangle* support = nullptr, Key* owner = nullptr,
            const TerrainDag* dag = nullptr);
Hit fieldRay(const Chunks& chunks, Vec from, Vec to, const TerrainDag* dag = nullptr);
Hit fieldSweep(const Chunks& chunks, const Shape& shape, Vec from, Vec to, const TerrainDag* dag = nullptr);
Hit modelFieldCast(const std::vector<Chunk>& chunks, const Shape* shape, Vec from, Vec to, double tolerance);

class Physics {
public:
    struct PreparedTerrain;
    using Terrain = std::shared_ptr<PreparedTerrain>;
    static Terrain prepareTerrain(const Chunk& chunk, Method method);
    static std::size_t preparedTerrainBytes(const Terrain& terrain);
    explicit Physics(Method method, const Chunks& chunks);
    ~Physics();
    void addTerrain(const Chunk& chunk);
    void addTerrain(const Chunk& chunk, Terrain terrain);
    Terrain removeTerrain(Key key);
    std::size_t addBody(Shape shape, Vec position, Vec velocity = {});
    Vec bodyPosition(std::size_t index) const;
    BodyPose bodyPose(std::size_t index) const;
    double bodySpeed(std::size_t index) const;
    int terrainContacts() const;
    void step(double dt, bool radialGravity, Vec gravity = {0, 0, -9.81});
    Hit ray(Vec from, Vec to) const;
    Hit sweep(const Shape& shape, Vec from, Vec to) const;
    Hit terrainRay(Vec from, Vec to) const;
    std::size_t terrainBytes() const;
    std::size_t meshAabbBytes() const;
    // Number of published terrain proxy entries (chunks registered for collision).
    std::size_t terrainChunkCount() const;
private:
    friend class World;
    void setTerrainSource(Method method, const TerrainDag* dag);
    Hit terrainSweep(const Shape& shape, Vec from, Vec to) const;
    void setModels(const ModelSnapshot* models) { models_ = models; }
    const ModelSnapshot* models_{};
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace voxel
