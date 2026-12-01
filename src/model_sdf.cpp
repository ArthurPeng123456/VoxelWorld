#include "model_sdf.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace voxel {
namespace {

int faceIndex(const std::string& token, std::size_t vertexCount) {
    const auto slash = token.find('/');
    const std::string first = slash == std::string::npos ? token : token.substr(0, slash);
    if (first.empty()) throw std::invalid_argument("OBJ face has an empty vertex index");
    long index = std::stol(first);
    if (index < 0) index = static_cast<long>(vertexCount) + index;
    else --index;
    if (index < 0 || static_cast<std::size_t>(index) >= vertexCount)
        throw std::invalid_argument("OBJ face vertex index is out of range");
    return static_cast<int>(index);
}

}  // namespace

void ModelSdf::load(const std::filesystem::path& path, Vec anchor, double spacing,
                    double groundOffset, std::array<Vec, 3> axes) {
    if (!(spacing > 1e-6)) throw std::invalid_argument("Model voxel spacing must be positive");
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open model OBJ: " + path.string());

    std::vector<Vec> vertices;
    std::vector<std::array<int, 3>> faces;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream record(line);
        std::string tag;
        if (!(record >> tag)) continue;
        if (tag == "v") {
            Vec vertex;
            if (!(record >> vertex.x >> vertex.y >> vertex.z))
                throw std::invalid_argument("Malformed OBJ vertex: " + line);
            vertices.push_back(vertex);
        } else if (tag == "f") {
            std::vector<int> indices;
            std::string token;
            while (record >> token) indices.push_back(faceIndex(token, vertices.size()));
            if (indices.size() < 3) throw std::invalid_argument("OBJ face needs at least three vertices");
            for (std::size_t i = 1; i + 1 < indices.size(); ++i)
                faces.push_back({indices[0], indices[i], indices[i + 1]});
        }
        // vt, vn, o, g, mtllib and comments are not needed for occupancy voxelization.
    }
    if (vertices.empty() || faces.empty()) throw std::invalid_argument("OBJ contains no renderable geometry");

    triangles_.reserve(faces.size());
    loLocal_ = hiLocal_ = vertices.front();
    for (const auto& face : faces) {
        const Vec a = vertices[std::size_t(face[0])];
        const Vec b = vertices[std::size_t(face[1])];
        const Vec c = vertices[std::size_t(face[2])];
        loLocal_ = min(loLocal_, min(a, min(b, c)));
        hiLocal_ = max(hiLocal_, max(a, max(b, c)));
        triangles_.push_back({a, b, c, min(a, min(b, c)), max(a, max(b, c))});
    }

    anchor_ = anchor;
    const Vec up = unit(anchor);
    if (length(axes[0]) < 1e-12 && length(axes[1]) < 1e-12 && length(axes[2]) < 1e-12) {
        const Vec reference = std::abs(up.z) < 0.9 ? Vec{0, 0, 1} : Vec{0, 1, 0};
        const Vec x = unit(cross(reference, up));
        axes = {x, cross(up, x), up};
    }
    axes_ = axes;
    spacing_ = spacing;
    groundOffset_ = groundOffset;
    centerX_ = (loLocal_.x + hiLocal_.x) * 0.5;
    centerZ_ = (loLocal_.z + hiLocal_.z) * 0.5;
    yMinLocal_ = loLocal_.y;

    const auto cells = [&](double extent) { return std::max(2, int(std::ceil(extent / spacing_)) + 1); };
    nx_ = cells(hiLocal_.x - loLocal_.x);
    ny_ = cells(hiLocal_.y - loLocal_.y);
    nz_ = cells(hiLocal_.z - loLocal_.z);
    const std::size_t total = std::size_t(nx_) * ny_ * nz_;
    std::vector<unsigned char> state(total, 0);
    const auto index = [&](int x, int y, int z) {
        return std::size_t(z) * nx_ * ny_ + std::size_t(y) * nx_ + x;
    };

    // Conservative triangle-to-voxel rasterization: mark every lattice cell
    // overlapped by a triangle's AABB. This keeps walls and roofs visible even
    // when the imported OBJ has gaps or disconnected components.
    for (const Triangle& triangle : triangles_) {
        const auto range = [&](double lo, double hi, int count, int axis) -> std::pair<int, int> {
            double origin = axis == 0 ? loLocal_.x : axis == 1 ? loLocal_.y : loLocal_.z;
            int a = int(std::floor((lo - origin) / spacing_));
            int b = int(std::floor((hi - origin) / spacing_));
            return {std::clamp(a, 0, count - 1), std::clamp(b, 0, count - 1)};
        };
        const auto [ix0, ix1] = range(triangle.lo.x, triangle.hi.x, nx_, 0);
        const auto [iy0, iy1] = range(triangle.lo.y, triangle.hi.y, ny_, 1);
        const auto [iz0, iz1] = range(triangle.lo.z, triangle.hi.z, nz_, 2);
        for (int z = iz0; z <= iz1; ++z)
            for (int y = iy0; y <= iy1; ++y)
                for (int x = ix0; x <= ix1; ++x)
                    state[index(x, y, z)] = 1;
    }

    // Flood the empty lattice from its boundary. Unreachable non-surface cells
    // are treated as enclosed interior; open meshes still retain their shell.
    std::vector<unsigned char> outside(total, 0);
    std::queue<std::size_t> pending;
    for (int z = 0; z < nz_; ++z)
        for (int y = 0; y < ny_; ++y)
            for (int x = 0; x < nx_; ++x) {
                const bool border = x == 0 || y == 0 || z == 0 ||
                                    x == nx_ - 1 || y == ny_ - 1 || z == nz_ - 1;
                const std::size_t i = index(x, y, z);
                if (border && state[i] == 0) { outside[i] = 1; pending.push(i); }
            }

    const int dx[6] = {1, -1, 0, 0, 0, 0};
    const int dy[6] = {0, 0, 1, -1, 0, 0};
    const int dz[6] = {0, 0, 0, 0, 1, -1};
    while (!pending.empty()) {
        const std::size_t current = pending.front();
        pending.pop();
        const int z = int(current / (nx_ * ny_));
        const int y = int((current / nx_) % ny_);
        const int x = int(current % nx_);
        for (int k = 0; k < 6; ++k) {
            const int nx = x + dx[k], ny = y + dy[k], nz = z + dz[k];
            if (nx < 0 || ny < 0 || nz < 0 || nx >= nx_ || ny >= ny_ || nz >= nz_) continue;
            const std::size_t next = index(nx, ny, nz);
            if (state[next] == 0 && !outside[next]) { outside[next] = 1; pending.push(next); }
        }
    }

    inside_.assign(total, 0);
    solidCount_ = 0;
    for (std::size_t i = 0; i < total; ++i) {
        const bool solid = state[i] == 1 || !outside[i];
        inside_[i] = solid ? 1 : 0;
        solidCount_ += solid ? 1 : 0;
    }

    // Build a conservative world AABB over every rotated local corner.  The two
    // local min/max corners alone do not bound the rotated tangent frame.
    const Vec corners[8] = {
        {loLocal_.x, loLocal_.y, loLocal_.z}, {hiLocal_.x, loLocal_.y, loLocal_.z},
        {loLocal_.x, hiLocal_.y, loLocal_.z}, {hiLocal_.x, hiLocal_.y, loLocal_.z},
        {loLocal_.x, loLocal_.y, hiLocal_.z}, {hiLocal_.x, loLocal_.y, hiLocal_.z},
        {loLocal_.x, hiLocal_.y, hiLocal_.z}, {hiLocal_.x, hiLocal_.y, hiLocal_.z}};
    worldBox_ = {toWorld(corners[0]), toWorld(corners[0])};
    for (const Vec& corner : corners) {
        const Vec world = toWorld(corner);
        worldBox_.lo = min(worldBox_.lo, world);
        worldBox_.hi = max(worldBox_.hi, world);
    }
    const Vec margin = splat(spacing_);
    worldBox_ = worldBox_.expanded(margin);
    valid_ = true;
}

Vec ModelSdf::toLocal(Vec world) const {
    const Vec delta = world - anchor_;
    return {dot(delta, axes_[0]) + centerX_,
            dot(delta, axes_[2]) + yMinLocal_ - groundOffset_,
            dot(delta, axes_[1]) + centerZ_};
}

Vec ModelSdf::toWorld(Vec local) const {
    return anchor_ + axes_[0] * (local.x - centerX_) + axes_[1] * (local.z - centerZ_)
         + axes_[2] * (local.y - yMinLocal_ + groundOffset_);
}

float ModelSdf::sdf(Vec world) const {
    if (!valid_) return background;
    if (!worldBox_.contains(world)) return background;

    Vec local = toLocal(world);
    if (local.x < loLocal_.x - spacing_ || local.x > hiLocal_.x + spacing_ ||
        local.y < loLocal_.y - spacing_ || local.y > hiLocal_.y + spacing_ ||
        local.z < loLocal_.z - spacing_ || local.z > hiLocal_.z + spacing_)
        return background;

    auto coord = [&](double value, double lo, int count) {
        return std::clamp((value - lo) / spacing_, 0.0, double(count - 1));
    };
    const Vec g{coord(local.x, loLocal_.x, nx_), coord(local.y, loLocal_.y, ny_),
                coord(local.z, loLocal_.z, nz_)};
    const int x0 = int(g.x), y0 = int(g.y), z0 = int(g.z);
    const int x1 = std::min(x0 + 1, nx_ - 1);
    const int y1 = std::min(y0 + 1, ny_ - 1);
    const int z1 = std::min(z0 + 1, nz_ - 1);
    const double fx = g.x - x0, fy = g.y - y0, fz = g.z - z0;

    auto sample = [&](int x, int y, int z) -> float {
        return inside_[std::size_t(z) * nx_ * ny_ + std::size_t(y) * nx_ + x] ? -float(spacing_) : float(spacing_);
    };
    const auto lerp = [](double a, double b, double t) { return float(a + (b - a) * t); };
    const double z00 = lerp(lerp(sample(x0, y0, z0), sample(x1, y0, z0), fx),
                            lerp(sample(x0, y1, z0), sample(x1, y1, z0), fx), fy);
    const double z10 = lerp(lerp(sample(x0, y0, z1), sample(x1, y0, z1), fx),
                            lerp(sample(x0, y1, z1), sample(x1, y1, z1), fx), fy);
    return float(lerp(z00, z10, fz));
}

bool ModelSdf::intersects(Box box) const {
    return valid_ && box.lo.x <= worldBox_.hi.x && box.hi.x >= worldBox_.lo.x &&
           box.lo.y <= worldBox_.hi.y && box.hi.y >= worldBox_.lo.y &&
           box.lo.z <= worldBox_.hi.z && box.hi.z >= worldBox_.lo.z;
}

std::size_t ModelSdf::bytes() const {
    return sizeof(*this) + triangles_.capacity() * sizeof(Triangle) + inside_.capacity();
}

}  // namespace voxel
