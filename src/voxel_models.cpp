#include "voxel_models.hpp"

#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace voxel {
namespace {

bool finite(Vec v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
Box join(Box a, Box b) { return {min(a.lo, b.lo), max(a.hi, b.hi)}; }
bool overlaps(Box a, Box b) {
    return a.lo.x <= b.hi.x && a.hi.x >= b.lo.x && a.lo.y <= b.hi.y && a.hi.y >= b.lo.y &&
           a.lo.z <= b.hi.z && a.hi.z >= b.lo.z;
}

struct BoundsTree {
    struct Node {
        Box box;
        std::size_t first{}, last{}, right{};
    };
    std::vector<Node> nodes;
    std::vector<std::size_t> order;

    explicit BoundsTree(const std::vector<Box>& boxes) : order(boxes.size()) {
        std::iota(order.begin(), order.end(), 0);
        if (!order.empty()) build(boxes, 0, order.size());
    }

    std::size_t build(const std::vector<Box>& boxes, std::size_t first, std::size_t last) {
        const auto index = nodes.size();
        Box box = boxes[order[first]];
        for (auto i = first + 1; i < last; ++i) box = join(box, boxes[order[i]]);
        nodes.push_back({box, first, last});
        if (last - first > 8) {
            const Vec size = box.hi - box.lo;
            const int axis = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;
            const auto middle = first + (last - first) / 2;
            std::nth_element(order.begin() + first, order.begin() + middle, order.begin() + last,
                [&](auto a, auto b) { return boxes[a].center()[axis] < boxes[b].center()[axis]; });
            build(boxes, first, middle);
            nodes[index].right = build(boxes, middle, last);
        }
        return index;
    }

    template<class Accept, class Visit>
    void query(std::size_t index, const Accept& accept, const Visit& visit) const {
        const auto& node = nodes[index];
        if (!accept(node.box)) return;
        if (node.right) {
            query(index + 1, accept, visit);
            query(node.right, accept, visit);
        } else {
            for (auto i = node.first; i < node.last; ++i) visit(order[i]);
        }
    }

    template<class Accept, class Visit>
    void query(const Accept& accept, const Visit& visit) const {
        if (!nodes.empty()) query(0, accept, visit);
    }
};

double squared(Vec v) { return dot(v, v); }

double edgeDistanceSquared(Vec p, Vec a, Vec b) {
    const Vec edge = b - a;
    return squared(p - a - edge * std::clamp(dot(p - a, edge) / squared(edge), 0.0, 1.0));
}

double triangleDistanceSquared(Vec p, const Triangle& t) {
    const auto [a, b, c] = t.vertices;
    const auto n = cross(b - a, c - a);
    if (dot(cross(b - a, p - a), n) >= 0 && dot(cross(c - b, p - b), n) >= 0 &&
        dot(cross(a - c, p - c), n) >= 0) {
        const double height = dot(p - a, n);
        return height * height / squared(n);
    }
    return std::min({edgeDistanceSquared(p, a, b), edgeDistanceSquared(p, b, c), edgeDistanceSquared(p, c, a)});
}

Box triangleBounds(const Triangle& t) {
    const auto [a, b, c] = t.vertices;
    return {min(a, min(b, c)), max(a, max(b, c))};
}

constexpr std::size_t maxBricksPerLod = 512;
constexpr double maxResidentTerrainSpacing = 8.0;

std::array<int, 3> brickCounts(Box bounds, double spacing) {
    std::array<int, 3> result{};
    std::size_t total = 1;
    for (int axis = 0; axis < 3; ++axis) {
        const double count = std::ceil(((bounds.hi[axis] - bounds.lo[axis]) / spacing + 4) / fineCells);
        if (!(count >= 1 && count <= maxBricksPerLod) || total * std::size_t(count) > maxBricksPerLod)
            throw std::invalid_argument("Model exceeds the voxel brick budget at the requested spacing");
        result[axis] = int(count);
        total *= result[axis];
    }
    return result;
}

std::string pathText(const std::filesystem::path& path) { return path.u8string(); }

} // namespace

struct ModelAsset::Data {
    struct Tube { Vec from, edge; double inverseLengthSq, radius, endRadius; };
    std::filesystem::path source;
    Box box;
    double finest{}, coarsest{};
    bool collisionOnly{};
    std::vector<Triangle> triangles;
    std::vector<Tube> tubes;
    std::unique_ptr<BoundsTree> tree;
    mutable std::mutex mutex;
    mutable std::map<double, std::weak_ptr<const ModelVoxelLod>> lods;

    float sdf(Vec p, std::vector<double>& crossings) const {
        if (!tubes.empty()) {
            double closest = 2 * coarsest;
            tree->query([&](Box b) {
                const auto limit = std::max(0.0, closest);
                return squared(b.clamp(p) - p) <= limit * limit;
            }, [&](auto i) {
                const auto& tube = tubes[i];
                const Vec relative = p - tube.from;
                const double t = std::clamp(dot(relative, tube.edge) * tube.inverseLengthSq, 0.0, 1.0);
                const double distance = length(relative - tube.edge * t) -
                    (tube.radius + (tube.endRadius - tube.radius) * t);
                closest = std::min(closest, distance);
            });
            return float(closest);
        }
        double closest = std::numeric_limits<double>::infinity();
        tree->query([&](Box b) { return squared(b.clamp(p) - p) <= closest; },
                    [&](auto i) { closest = std::min(closest, triangleDistanceSquared(p, triangles[i])); });
        if (closest <= 1e-22) return 0;
        const float distance = float(std::sqrt(closest));
        if (!box.contains(p)) return distance;
        // A non-axis-aligned ray also works for nested closed shells. Merge the
        // two triangle hits when it crosses a shared diagonal or edge.
        const Vec ray = Vec{1, 0.371390676, 0.203357524} * (box.hi.x - p.x + 1);
        crossings.clear();
        tree->query([&](Box b) {
            double a = 0, end = 1;
            return clip(b.expanded(splat(1e-10)), p, ray, a, end);
        }, [&](auto i) {
            const auto hit = triangleRay(triangles[i], p, p + ray);
            if (hit.state == Hit::State::Contact && hit.fraction > 0)
                crossings.push_back(collisionOnly && dot(hit.normal, ray) < 0 ? -hit.fraction : hit.fraction);
        });
        std::sort(crossings.begin(), crossings.end());
        const auto last = std::unique(crossings.begin(), crossings.end(),
            [&](double a, double b) { return std::abs(a - b) * ray.x < 1e-9; });
        if (collisionOnly) {
            // Oriented closed stone shells compose as a union, including when
            // two stones in a gravel cluster intersect.
            const auto entering = std::count_if(crossings.begin(), last, [](double t) { return t < 0; });
            return last - crossings.begin() > 2 * entering ? -distance : distance;
        }
        return (last - crossings.begin()) % 2 ? -distance : distance;
    }
};

ModelAsset::ModelAsset(std::unique_ptr<Data> data) : data_(std::move(data)) {}
ModelAsset::~ModelAsset() = default;

const Box& ModelAsset::bounds() const { return data_->box; }
const std::filesystem::path& ModelAsset::source() const { return data_->source; }
const std::vector<Triangle>& ModelAsset::sourceTriangles() const { return data_->triangles; }
double ModelAsset::finestSpacing() const { return data_->finest; }
double ModelAsset::coarsestSpacing() const { return data_->coarsest; }

std::shared_ptr<ModelAsset> ModelAsset::fromCollisionGeometry(std::vector<ModelTube> tubes,
    std::vector<Triangle> closedTriangles, double finestSpacing, double coarsestSpacing) {
    if (tubes.empty() == closedTriangles.empty() || !(finestSpacing >= .001 && coarsestSpacing >= finestSpacing))
        throw std::invalid_argument("Invalid procedural collision geometry");
    auto data = std::make_unique<Data>();
    data->finest = finestSpacing;
    data->coarsest = coarsestSpacing;
    data->collisionOnly = true;
    data->triangles = std::move(closedTriangles);
    std::vector<Box> boxes;
    for (const auto& triangle : data->triangles) boxes.push_back(triangleBounds(triangle));
    for (const auto& tube : tubes) {
        const Vec edge = tube.to - tube.from;
        data->tubes.push_back({tube.from, edge, 1 / squared(edge), tube.radius, tube.endRadius});
        boxes.push_back(Box{min(tube.from, tube.to), max(tube.from, tube.to)}.expanded(
            splat(std::max(tube.radius, tube.endRadius))));
    }
    data->tree = std::make_unique<BoundsTree>(boxes);
    data->box = data->tree->nodes.front().box;
    brickCounts(data->box, finestSpacing);
    return std::shared_ptr<ModelAsset>(new ModelAsset(std::move(data)));
}

std::shared_ptr<ModelAsset> ModelAsset::loadObj(const std::filesystem::path& file, double finestSpacing,
                                                double coarsestSpacing) {
    if (!(finestSpacing >= 0.001 && coarsestSpacing >= finestSpacing && coarsestSpacing <= 64))
        throw std::invalid_argument("Invalid model voxel spacing range");
    std::ifstream in(file);
    if (!in) throw std::runtime_error("Could not open OBJ");
    auto data = std::make_unique<Data>();
    data->source = std::filesystem::absolute(file).lexically_normal();
    data->finest = finestSpacing;
    data->coarsest = coarsestSpacing;
    std::vector<Vec> vertices;
    std::vector<std::size_t> welded;
    std::map<std::tuple<double,double,double>, std::size_t> vertexIds;
    std::map<std::pair<std::size_t,std::size_t>, unsigned> edges;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream row(line);
        std::string type;
        row >> type;
        if (type == "v") {
            Vec p;
            if (!(row >> p.x >> p.y >> p.z) || !finite(p) || length(p) > 1e6)
                throw std::runtime_error("Invalid OBJ vertex");
            welded.push_back(vertexIds.emplace(std::make_tuple(p.x, p.y, p.z), vertexIds.size()).first->second);
            vertices.push_back(p);
        } else if (type == "f") {
            std::vector<std::size_t> face;
            std::string token;
            while (row >> token && token.front() != '#') {
                const auto text = token.substr(0, token.find('/'));
                std::size_t read = 0;
                const auto index = std::stoll(text, &read);
                const auto resolved = index < 0 ? static_cast<long long>(vertices.size()) + index : index - 1;
                if (!index || read != text.size() || resolved < 0 || std::size_t(resolved) >= vertices.size())
                    throw std::runtime_error("Invalid OBJ face index");
                face.push_back(std::size_t(resolved));
            }
            if (face.size() < 3) throw std::runtime_error("Invalid OBJ face");
            const auto normal = unit(cross(vertices[face[1]] - vertices[face[0]], vertices[face[2]] - vertices[face[0]]));
            for (std::size_t i = 0; i < face.size(); ++i) {
                const Vec a = vertices[face[i]], b = vertices[face[(i + 1) % face.size()]];
                if (std::abs(dot(a - vertices[face[0]], normal)) > 1e-7 * std::max(1.0, length(a - vertices[face[0]])))
                    throw std::runtime_error("Triangulate nonplanar OBJ faces before import");
                const auto v = welded[face[i]], w = welded[face[(i + 1) % face.size()]];
                if (v == w) throw std::runtime_error("Degenerate OBJ edge");
                ++edges[std::minmax(v, w)];
                for (const auto j : face) if (dot(cross(b - a, vertices[j] - a), normal) < -1e-9)
                    throw std::runtime_error("Triangulate concave OBJ faces before import");
            }
            for (std::size_t i = 1; i + 1 < face.size(); ++i) {
                Triangle t{{vertices[face[0]], vertices[face[i]], vertices[face[i+1]]}};
                if (squared(cross(t.vertices[1] - t.vertices[0], t.vertices[2] - t.vertices[0])) <= 1e-24)
                    throw std::runtime_error("Degenerate OBJ triangle");
                data->triangles.push_back(t);
            }
        }
    }
    if (data->triangles.empty() || std::any_of(edges.begin(), edges.end(), [](const auto& edge) { return edge.second != 2; }))
        throw std::runtime_error("OBJ must contain closed, two-manifold surfaces");
    std::vector<Box> boxes;
    boxes.reserve(data->triangles.size());
    for (const auto& triangle : data->triangles) boxes.push_back(triangleBounds(triangle));
    data->tree = std::make_unique<BoundsTree>(boxes);
    data->box = data->tree->nodes.front().box;
    brickCounts(data->box, finestSpacing);
    return std::shared_ptr<ModelAsset>(new ModelAsset(std::move(data)));
}

std::shared_ptr<const ModelVoxelLod> ModelAsset::voxelLod(double localSpacing) const {
    double spacing = data_->finest;
    while (spacing * 2 <= data_->coarsest && spacing * 2 <= localSpacing * (1 + 1e-9)) spacing *= 2;
    std::unique_lock<std::mutex> lock(data_->mutex);
    if (const auto ready = data_->lods[spacing].lock()) return ready;
    auto lod = std::make_shared<ModelVoxelLod>();
    lod->spacing = spacing;
    // Shift the lattice half a cell so axis-aligned surfaces do not land
    // exactly on a whole row of zero crossings.
    const Vec origin = data_->box.lo - splat(1.5 * spacing);
    const auto dim = brickCounts(data_->box, spacing);
    constexpr int count = fineCells + 1;
    std::vector<float> samples(std::size_t(count) * count * count);
    std::vector<double> crossings;
    for (int z = 0; z < dim[2]; ++z) for (int y = 0; y < dim[1]; ++y) for (int x = 0; x < dim[0]; ++x) {
        Chunk brick{};
        brick.cells = fineCells;
        brick.spacing = spacing;
        brick.box.lo = origin + Vec{double(x), double(y), double(z)} * (fineCells * spacing);
        brick.box.hi = brick.box.lo + splat(fineCells * spacing);
        if (!overlaps(brick.box, data_->box.expanded(splat(spacing)))) continue;
        if (!data_->tubes.empty()) {
            bool occupied = false;
            data_->tree->query([&](Box box) {
                return !occupied && overlaps(box, brick.box.expanded(splat(spacing)));
            }, [&](auto) { occupied = true; });
            if (!occupied) continue;
        }
        std::size_t i = 0;
        for (int sz = 0; sz < count; ++sz) for (int sy = 0; sy < count; ++sy) for (int sx = 0; sx < count; ++sx) {
            const Vec p = origin + Vec{double(x * fineCells + sx), double(y * fineCells + sy),
                                       double(z * fineCells + sz)} * spacing;
            samples[i++] = data_->sdf(p, crossings);
        }
        const auto [lo, hi] = std::minmax_element(samples.begin(), samples.end());
        if (*lo > 0) continue;
        if (*hi < 0) {
            brick.field = makeStorage(Method::Dag, count, {*hi}, false, spacing, brick.box.lo);
            brick.rows.push_back({0, 0xffffffffu});
        } else {
            brick.field = makeStorage(Method::Dag, count, samples, false, spacing, brick.box.lo);
            if (data_->collisionOnly) {
                indexCollisionCells(brick);
                lod->hasSurface |= brick.surfaceBounds.has_value();
            } else {
                meshChunk(brick);
                brick.interiorMesh = {};
                brick.interiorMeshValid = false;
                brick.indexMesh(true);
                lod->hasSurface |= !brick.meshEmpty();
            }
        }
        lod->bricks.push_back(std::move(brick));
    }
    if (!lod->hasSurface && spacing > data_->finest) {
        lock.unlock();
        const auto finer = voxelLod(spacing / 2);
        lock.lock();
        data_->lods[spacing] = finer;
        return finer;
    }
    data_->lods[spacing] = lod;
    return lod;
}

std::size_t ModelVoxelLod::bytes() const {
    std::size_t result = sizeof(*this) + bricks.capacity() * sizeof(Chunk);
    for (const auto& brick : bricks)
        result += brick.field->bytes() + brick.rows.capacity() * sizeof(CellRow) + brick.meshMemoryBytes();
    return result;
}

Vec ModelTransform::direction(Vec p) const { return axes[0] * p.x + axes[1] * p.y + axes[2] * p.z; }
Vec ModelTransform::inverseDirection(Vec p) const { return {dot(p, axes[0]), dot(p, axes[1]), dot(p, axes[2])}; }

Box ModelTransform::bounds(Box local) const {
    const auto center = point(local.center());
    const Vec half = (local.hi - local.lo) * (scale / 2);
    const Vec extent = abs(axes[0]) * half.x + abs(axes[1]) * half.y + abs(axes[2]) * half.z;
    return {center - extent, center + extent};
}

bool ModelTransform::valid() const {
    if (!finite(position) || length(position) > fieldSideLength || !(scale >= 0.01 && scale <= 100)) return false;
    for (int i = 0; i < 3; ++i) for (int j = i; j < 3; ++j) {
        if (!finite(axes[i]) || std::abs(dot(axes[i], axes[j]) - (i == j ? 1.0 : 0.0)) > 1e-7) return false;
    }
    return dot(cross(axes[0], axes[1]), axes[2]) > 0;
}

struct ModelSnapshot::Index : BoundsTree { using BoundsTree::BoundsTree; };
ModelSnapshot::~ModelSnapshot() = default;

ModelSnapshot::ModelSnapshot(std::shared_ptr<const ModelInstances> source, const TerrainSpacing& terrainSpacing,
                             const ModelInstances* ecology)
    : source_(std::move(source)) {
    std::vector<Box> boxes;
    std::set<const ModelVoxelLod*> counted;
    const auto add = [&](const ModelInstance& instance) {
        const auto box = instance.transform.bounds(instance.asset->bounds());
        const auto spacing = terrainSpacing(box);
        std::shared_ptr<const ModelVoxelLod> voxels;
        if (spacing && *spacing <= maxResidentTerrainSpacing)
            voxels = instance.asset->voxelLod(*spacing / instance.transform.scale);
        if (voxels && !voxels->hasSurface) voxels.reset();
        if (instance.ecology && !voxels) return;
        if (instance.ecology) ++residentEcology_;
        if (voxels && counted.insert(voxels.get()).second) {
            const auto bytes = voxels->bytes();
            voxelBytes_ += bytes;
            if (instance.ecology) ecologyVoxelBytes_ += bytes;
        }
        boxes.push_back(box.expanded(splat(instance.asset->coarsestSpacing() * instance.transform.scale)));
        instances_.push_back({instance, boxes.back(), std::move(voxels)});
    };
    if (source_) for (const auto& instance : *source_) add(instance);
    if (ecology) for (const auto& instance : *ecology) add(instance);
    index_ = std::make_unique<Index>(boxes);
}

Hit ModelSnapshot::cast(const Shape* shape, Vec from, Vec to, Hit best) const {
    const Vec pad = shape ? shape->extents() : Vec{};
    index_->query([&](Box box) {
        double first = 0, last = best.fraction;
        return clip(box.expanded(pad), from, to - from, first, last);
    }, [&](std::size_t index) {
        const auto& model = instances_[index];
        double first = 0, last = best.fraction;
        if (!clip(model.bounds.expanded(pad), from, to - from, first, last)) return;
        Hit candidate;
        if (!model.voxels) {
            candidate = {Hit::State::Unresolved, first};
        } else {
            const auto& pose = model.instance.transform;
            Shape local{};
            if (shape) {
                local = *shape;
                local.size = local.size / pose.scale;
                for (auto& axis : local.axes) axis = pose.inverseDirection(axis);
            }
            candidate = modelFieldCast(model.voxels->bricks, shape ? &local : nullptr,
                                       pose.inversePoint(from), pose.inversePoint(to),
                                       std::max(0.001, model.voxels->spacing / 8));
            if (candidate.state == Hit::State::Contact) {
                candidate.position = pose.point(candidate.position);
                candidate.normal = pose.direction(candidate.normal);
            }
        }
        if (candidate.state == Hit::State::Miss) return;
        if (best.state == Hit::State::Miss || candidate.fraction < best.fraction ||
            (candidate.fraction == best.fraction &&
             ((candidate.state == Hit::State::Contact && best.state == Hit::State::Unresolved) ||
              (candidate.state == best.state &&
               std::tie(model.instance.ecology, model.instance.id) < std::tie(best.ecology, best.instance))))) {
            candidate.instance = model.instance.id;
            candidate.ecology = model.instance.ecology;
            best = candidate;
        }
    });
    return best;
}

ModelInstances loadModelScene(const std::filesystem::path& file) {
    std::ifstream in(file);
    if (!in) throw std::runtime_error("Could not read model scene");
    std::string header;
    std::getline(in, header);
    if (header != "VoxelWorldModels 1") throw std::runtime_error("Unsupported model scene");
    ModelInstances models;
    std::map<std::tuple<std::filesystem::path,double,double>, std::shared_ptr<ModelAsset>> assets;
    std::set<InstanceId> ids;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::istringstream row(line);
        ModelInstance model;
        std::string name;
        double finest, coarsest;
        auto& pose = model.transform;
        if (!(row >> model.id >> std::quoted(name) >> finest >> coarsest
                  >> pose.position.x >> pose.position.y >> pose.position.z >> pose.scale) ||
            !model.id || model.id == UINT64_MAX || !ids.insert(model.id).second)
            throw std::runtime_error("Invalid model scene entry");
        for (auto& axis : pose.axes) if (!(row >> axis.x >> axis.y >> axis.z))
            throw std::runtime_error("Invalid model scene axes");
        if (!pose.valid()) throw std::runtime_error("Invalid model transform");
        const auto path = (file.parent_path() / std::filesystem::u8path(name)).lexically_normal();
        auto& asset = assets[{path, finest, coarsest}];
        if (!asset) asset = ModelAsset::loadObj(path, finest, coarsest);
        model.asset = asset;
        models.push_back(std::move(model));
    }
    return models;
}

void saveModelScene(const std::filesystem::path& file, const ModelInstances& models) {
    auto pending = file;
    pending += ".tmp-" + std::to_string(Clock::now().time_since_epoch().count());
    struct Cleanup {
        const std::filesystem::path& path;
        ~Cleanup() {
            std::error_code ignored;
            std::filesystem::remove(path, ignored);
        }
    } cleanup{pending};
    std::ofstream out(pending);
    if (!out) throw std::runtime_error("Could not write model scene");
    out << "VoxelWorldModels 1\n" << std::setprecision(17);
    for (const auto& model : models) {
        auto asset = model.asset->source().lexically_relative(std::filesystem::absolute(file).parent_path());
        if (asset.empty()) asset = model.asset->source();
        const auto& pose = model.transform;
        out << model.id << ' ' << std::quoted(pathText(asset)) << ' ' << model.asset->finestSpacing() << ' '
            << model.asset->coarsestSpacing() << ' ' << pose.position.x << ' ' << pose.position.y << ' '
            << pose.position.z << ' ' << pose.scale;
        for (const auto& axis : pose.axes) out << ' ' << axis.x << ' ' << axis.y << ' ' << axis.z;
        out << '\n';
    }
    out.close();
    if (!out) throw std::runtime_error("Could not finish writing model scene");
    std::filesystem::rename(pending, file);
}

} // namespace voxel
