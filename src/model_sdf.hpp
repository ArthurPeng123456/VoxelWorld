#pragma once

#include "terrain.hpp"

#include <array>
#include <filesystem>
#include <vector>

namespace voxel {

// Loads a triangle OBJ, voxelizes it into a local occupancy lattice, and exposes
// a trilinear signed field that can be unioned with the analytic Planet SDF.
class ModelSdf {
public:
    bool valid() const { return valid_; }

    // anchor is the world surface point under the model base. Local +Y is mapped
    // to the planet normal; local X/Z use the tangent frame at that normal.
    void load(const std::filesystem::path& path, Vec anchor, double spacing,
              double groundOffset = 0.1, std::array<Vec, 3> axes = {});

    // Negative inside, positive outside. Returns the planet background when the
    // query is far outside the model's local lattice.
    float sdf(Vec world) const;
    bool intersects(Box box) const;
    Vec anchor() const { return anchor_; }
    Box worldBounds() const { return worldBox_; }
    std::size_t solidCount() const { return solidCount_; }
    std::size_t bytes() const;

private:
    struct Triangle {
        Vec a, b, c;
        Vec lo, hi;
    };

    Vec toLocal(Vec world) const;
    Vec toWorld(Vec local) const;

    std::vector<Triangle> triangles_;
    Vec loLocal_{}, hiLocal_{};
    double centerX_{}, centerZ_{}, yMinLocal_{};
    Vec anchor_{};
    std::array<Vec, 3> axes_{};  // local X, local Z, local Y(up)
    double spacing_{1.0};
    double groundOffset_{};
    int nx_{}, ny_{}, nz_{};
    std::vector<std::int8_t> inside_;
    std::size_t solidCount_{};
    Box worldBox_{};
    bool valid_{false};
};

}  // namespace voxel
