#pragma once

#include "collision.hpp"

#include <filesystem>
#include <functional>

namespace voxel {

using InstanceId = std::uint64_t;

struct ModelVoxelLod {
    double spacing{};
    std::vector<Chunk> bricks;
    bool hasSurface{};
    std::size_t bytes() const;
};

struct ModelTube {
    Vec from, to;
    double radius, endRadius;
};

class ModelAsset {
public:
    static std::shared_ptr<ModelAsset> loadObj(const std::filesystem::path& file, double finestSpacing,
                                               double coarsestSpacing);
    static std::shared_ptr<ModelAsset> fromCollisionGeometry(std::vector<ModelTube> tubes,
        std::vector<Triangle> closedTriangles, double finestSpacing, double coarsestSpacing);
    ~ModelAsset();

    const Box& bounds() const;
    const std::filesystem::path& source() const;
    const std::vector<Triangle>& sourceTriangles() const;
    double finestSpacing() const;
    double coarsestSpacing() const;
    std::shared_ptr<const ModelVoxelLod> voxelLod(double localSpacing) const;

private:
    struct Data;
    explicit ModelAsset(std::unique_ptr<Data> data);
    std::unique_ptr<Data> data_;
};

struct ModelTransform {
    Vec position;
    std::array<Vec, 3> axes{{{1,0,0}, {0,1,0}, {0,0,1}}};
    double scale{1};

    Vec direction(Vec local) const;
    Vec inverseDirection(Vec world) const;
    Vec point(Vec local) const { return position + direction(local) * scale; }
    Vec inversePoint(Vec world) const { return inverseDirection(world - position) / scale; }
    Box bounds(Box local) const;
    bool valid() const;
};

struct ModelInstance {
    InstanceId id{};
    std::shared_ptr<const ModelAsset> asset;
    ModelTransform transform;
    bool ecology{};
};

using ModelInstances = std::vector<ModelInstance>;

struct PublishedModel {
    ModelInstance instance;
    Box bounds;
    std::shared_ptr<const ModelVoxelLod> voxels;
};

class ModelSnapshot {
public:
    using TerrainSpacing = std::function<std::optional<double>(Box)>;
    ModelSnapshot(std::shared_ptr<const ModelInstances> source, const TerrainSpacing& terrainSpacing,
                  const ModelInstances* ecology = nullptr);
    ~ModelSnapshot();

    const std::vector<PublishedModel>& instances() const { return instances_; }
    const std::shared_ptr<const ModelInstances>& source() const { return source_; }
    Hit cast(const Shape* shape, Vec from, Vec to, Hit terrain) const;
    std::size_t voxelBytes() const { return voxelBytes_; }
    std::size_t ecologyVoxelBytes() const { return ecologyVoxelBytes_; }
    std::size_t residentEcology() const { return residentEcology_; }

private:
    struct Index;
    std::shared_ptr<const ModelInstances> source_;
    std::vector<PublishedModel> instances_;
    std::unique_ptr<Index> index_;
    std::size_t voxelBytes_{}, ecologyVoxelBytes_{}, residentEcology_{};
};

ModelInstances loadModelScene(const std::filesystem::path& file);
void saveModelScene(const std::filesystem::path& file, const ModelInstances& models);

} // namespace voxel
