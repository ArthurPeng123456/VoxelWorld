#include "terrain.hpp"
#include "dag_symmetry.hpp"
#include "dag_cube.hpp"

#include <openvdb/openvdb.h>

#include <cstring>
#include <stdexcept>
#include <unordered_map>

namespace voxel {

std::array<float, 8> Storage::corners(Key index) const {
    std::array<float, 8> result{};
    for (int i = 0; i < 8; ++i) {
        result[i] = get(index.x + (i & 1), index.y + ((i >> 1) & 1), index.z + (i >> 2));
    }
    return result;
}

namespace {

class Constant final : public Storage {
public:
    explicit Constant(float value) : value_(value) {}
    float get(int, int, int) const override { return value_; }
    std::array<float, 8> corners(Key) const override { std::array<float, 8> r; r.fill(value_); return r; }
    std::size_t bytes() const override { return sizeof(*this); }
    float value() const { return value_; }
private:
    float value_;
};

std::size_t linear(int n, int x, int y, int z) {
    return (std::size_t(z) * n + y) * n + x;
}

class Dense final : public Storage {
public:
    Dense(int count, const std::vector<float>& values, bool morton)
        : count_(count), tiles_((count + 3) / 4), morton_(morton) {
        if (!morton_) {
            values_ = values;
            return;
        }
        values_.resize(std::size_t(tiles_) * tiles_ * tiles_ * 64);
        for (int z = 0; z < count_; ++z) for (int y = 0; y < count_; ++y) {
            for (int x = 0; x < count_; ++x) values_[index(x, y, z)] = values[linear(count_, x, y, z)];
        }
    }
    float get(int x, int y, int z) const override { return values_[index(x, y, z)]; }
    std::array<float, 8> corners(Key p) const override {
        if (!morton_) {
            const auto first = linear(count_, p.x, p.y, p.z);
            const auto nextZ = first + std::size_t(count_) * count_;
            return {values_[first], values_[first + 1], values_[first + count_], values_[first + count_ + 1],
                    values_[nextZ], values_[nextZ + 1], values_[nextZ + count_], values_[nextZ + count_ + 1]};
        }
        if (((p.x | p.y | p.z) & 1) == 0) {
            const auto start = index(p.x, p.y, p.z);
            std::array<float, 8> result;
            std::copy_n(values_.data() + start, 8, result.data());
            return result;
        }
        return Storage::corners(p);
    }
    std::size_t bytes() const override { return sizeof(*this) + values_.capacity() * sizeof(float); }
private:
    std::size_t index(int x, int y, int z) const {
        if (!morton_) return linear(count_, x, y, z);
        const int offset = (x & 1) | ((y & 1) << 1) | ((z & 1) << 2)
                         | ((x & 2) << 2) | ((y & 2) << 3) | ((z & 2) << 4);
        return linear(tiles_, x >> 2, y >> 2, z >> 2) * 64 + offset;
    }
    int count_, tiles_;
    bool morton_;
    std::vector<float> values_;
};

using NodeId = std::uint32_t;
using Children = std::array<NodeId, 8>;

constexpr auto tileBitCounts = [] {
    std::array<std::uint8_t, 256> counts{};
    for (unsigned mask = 1; mask < counts.size(); ++mask)
        counts[mask] = std::uint8_t(counts[mask >> 1] + (mask & 1));
    return counts;
}();

std::uint32_t floatBits(float value) {
    if (value == 0) value = 0;
    std::uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

std::uint64_t appendHash(std::uint64_t hash, std::uint32_t word) {
    return (hash ^ word) * 0x100000001b3ULL;
}

class HashDag final : public Storage {
public:
    HashDag(int count, const std::vector<float>& values, const Planet* deferred, Vec origin, double spacing, DagEncoding encoding)
        : deferred_(deferred), origin_(origin), spacing_(spacing), cube_(encoding == DagEncoding::Scomdag) {
        while (size_ < count) size_ *= 2;
        if (deferred && values.size() == 1) {
            uniform_.push_back(floatBits(values.front()));
            root_ = uniformTag;
            hash_ = appendHash(hash_, uniform_.front());
            return;
        }
        std::unordered_map<std::uint32_t, NodeId> uniformIds;
        // Node IDs index the packed output vectors. Use them directly in a
        // reusable open-addressed table to avoid allocating a hash node per tile.
        struct Slot { NodeId idPlusOne; std::uint32_t hash; };
        static thread_local std::vector<Slot> table;
        std::size_t maxNodes = 0;
        for (int edge = 2; edge <= size_; edge *= 2) {
            const std::size_t width = (count + edge - 1) / edge;
            maxNodes += width * width * width;
        }
        const auto tileWidth = std::size_t(count + 1) / 2;
        const auto maxTiles = count > 1 ? tileWidth * tileWidth * tileWidth : 0;
        tiles_.reserve(maxTiles);
        branches_.reserve(maxNodes - maxTiles);
        std::size_t slots = 1;
        while (slots < 2 * maxNodes) slots *= 2;
        table.assign(slots, {});
        const auto tableMask = slots - 1;
        const auto uniform = [&](std::uint32_t bits) {
            const auto [it, inserted] = uniformIds.try_emplace(bits, uniformTag | NodeId(uniform_.size()));
            if (inserted) {
                uniform_.push_back(bits);
                hash_ = appendHash(hash_, bits);
            }
            return it->second;
        };
        const auto intern = [&](auto& nodes, const auto& words, NodeId tag) {
            std::uint64_t hash = 0xcbf29ce484222325ULL ^ tag;
            for (const auto word : words) hash = appendHash(hash, word);
            const auto fingerprint = std::uint32_t(hash ^ (hash >> 32));
            std::size_t index = fingerprint & tableMask;
            while (table[index].idPlusOne) {
                const NodeId id = table[index].idPlusOne - 1;
                if (table[index].hash == fingerprint && type(id) == tag && nodes[id & dag::indexBits] == words)
                    return id;
                index = (index + 1) & tableMask;
            }
            const NodeId id = tag | NodeId(nodes.size());
            table[index] = {id + 1, fingerprint};
            nodes.push_back(words);
            hash_ = appendHash(appendHash(hash_, fingerprint), tag);
            return id;
        };
        const bool symmetry = encoding == DagEncoding::Ssvdag;
        std::vector<std::uint8_t> tileSymmetries, branchSymmetries;
        const auto internMirrored = [&](std::vector<Children>& nodes, std::vector<std::uint8_t>& symmetries,
                                        const dag::Canonical& canonical, NodeId tag) {
            const auto id = intern(nodes, canonical.children, tag);
            if (symmetries.size() < nodes.size()) symmetries.push_back(canonical.symmetries);
            return dag::withMirror(id, canonical.flip);
        };
        const auto reflectBranchChild = [&](NodeId child, unsigned flip) {
            if (child & uniformTag) return child;
            const auto& symmetries = child & tileTag ? tileSymmetries : branchSymmetries;
            return dag::reflected(child, flip, symmetries[child & dag::indexBits]);
        };
        std::vector<dag::CubeSymmetries> cubeTiles, cubeRelative, cubeBranches;
        const auto transformBranchChild = [&](NodeId child, unsigned inverse) {
            switch (type(child)) {
                case uniformTag: return child;
                case tileTag: return dag::reoriented(child, inverse, cubeTiles[child & dag::cubeIndexBits]);
                case relativeTag: return dag::reoriented(child, inverse, cubeRelative[child & relativeIndexBits]);
                default: return dag::reoriented(child, inverse, cubeBranches[child & dag::cubeIndexBits]);
            }
        };
        const auto internCube = [&](auto& nodes, auto& symmetries, const auto& words,
                                    const dag::CanonicalCube& canonical, NodeId tag) {
            const auto id = intern(nodes, words, tag);
            if (symmetries.size() < nodes.size()) symmetries.push_back(canonical.symmetries);
            return dag::withTransform(id, canonical.orientation);
        };
        const auto sampleValue = [](NodeId bits, unsigned) { return bits; };
        const auto backgroundBits = floatBits(background);
        const NodeId outside = uniform(backgroundBits);
        const auto build = [&](const auto& self, int x, int y, int z, int size) -> NodeId {
            if (x >= count || y >= count || z >= count) return outside;
            if (size == 1) return uniform(floatBits(values[linear(count, x, y, z)]));
            Children words{};
            const int half = size / 2;
            if (size == 2) {
                // Retain exact bits in an aligned 2^3 sample tile. Common tiles
                // share an ID without interning each individual float.
                if (x + 1 < count && y + 1 < count && z + 1 < count) {
                    const auto first = linear(count, x, y, z);
                    const auto nextZ = first + std::size_t(count) * count;
                    words = {floatBits(values[first]), floatBits(values[first + 1]),
                             floatBits(values[first + count]), floatBits(values[first + count + 1]),
                             floatBits(values[nextZ]), floatBits(values[nextZ + 1]),
                             floatBits(values[nextZ + count]), floatBits(values[nextZ + count + 1])};
                } else {
                    for (int i = 0; i < 8; ++i) {
                        const int sx = x + (i & 1), sy = y + ((i >> 1) & 1), sz = z + (i >> 2);
                        words[i] = sx < count && sy < count && sz < count
                            ? floatBits(values[linear(count, sx, sy, sz)]) : backgroundBits;
                    }
                }
                if (identical(words)) return uniform(words[0]);
                if (cube_) {
                    // A leaf link carries a signed starting value on the SDF
                    // lattice. Its byte residuals are shareable across offsets
                    // and orientations. Wide or exact samples use float tiles.
                    int bias = 0;
                    if (relativeTiles_.size() <= relativeIndexBits && relativeSamples(words, bias)) {
                        const auto canonical = dag::canonicalCube(words, sampleValue);
                        RelativeTile bytes;
                        std::copy(canonical.children.begin(), canonical.children.end(), bytes.begin());
                        return internCube(relativeTiles_, cubeRelative, bytes, canonical, relativeTag)
                            | (NodeId(bias + biasLimit) << relativeIndexWidth);
                    }
                    const auto canonical = dag::canonicalCube(words, sampleValue);
                    return internCube(tiles_, cubeTiles, canonical.children, canonical, tileTag);
                }
                if (symmetry) return internMirrored(tiles_, tileSymmetries,
                    dag::canonicalize(words, [](NodeId bits, unsigned) { return bits; }), tileTag);
                return intern(tiles_, words, tileTag);
            }
            for (int i = 0; i < 8; ++i) {
                words[i] = self(self, x + (i & 1) * half, y + ((i >> 1) & 1) * half,
                                z + (i >> 2) * half, half);
            }
            if (type(words[0]) == uniformTag && identical(words)) return words[0];
            if (cube_) {
                const auto canonical = dag::canonicalCube(words, transformBranchChild);
                return internCube(branches_, cubeBranches, canonical.children, canonical, 0);
            }
            if (symmetry) return internMirrored(branches_, branchSymmetries,
                                               dag::canonicalize(words, reflectBranchChild), 0);
            return intern(branches_, words, 0);
        };
        root_ = build(build, 0, 0, 0, size_);
        hash_ = appendHash(appendHash(hash_, root_), size_);
        if (deferred_ && !tiles_.empty()) packTiles();
        relativeTiles_.shrink_to_fit();
        branches_.shrink_to_fit();
        tiles_.shrink_to_fit();
        uniform_.shrink_to_fit();
    }

    float cachedSample(int x, int y, int z) const override { return sample(root_, size_ / 2, {x, y, z}); }

    float get(int x, int y, int z) const override {
        const float value = cachedSample(x, y, z);
        return exactSample(value, {x, y, z});
    }

    std::array<float, 8> corners(Key p) const override {
        if (cube_) return cubeCorners(p);
        const int differing = (p.x ^ (p.x + 1)) | (p.y ^ (p.y + 1)) | (p.z ^ (p.z + 1));
        NodeId node = root_;
        int bit = size_ / 2;
        unsigned flip = 0;
        for (; bit > differing && !(node & tags); bit /= 2) {
            flip ^= dag::mirror(node);
            node = branches_[node & dag::indexBits][octant(bit, p) ^ flip];
        }
        std::array<float, 8> result;
        if (node & uniformTag) {
            result.fill(fromBits(uniform_[node & dag::indexBits]));
        } else if (node & tileTag) {
            const auto index = node & dag::indexBits;
            if (packedTiles_) {
                const auto tile = packedTiles_->headers[index];
                auto exact = packedTiles_->values.begin() + tile.offset;
                for (int i = 0; i < 8; ++i)
                    result[i] = tile.finiteMask & (1u << i) ? fromBits(*exact++) : deferredSign(tile.negativeMask, i);
            } else std::memcpy(result.data(), tiles_[index].data(), sizeof(Children));
            flip ^= dag::mirror(node);
            if (flip) for (unsigned i = 0; i < 8; ++i)
                if (i < (i ^ flip)) std::swap(result[i], result[i ^ flip]);
        } else {
            for (int i = 0; i < 8; ++i) {
                result[i] = sample(node, bit, {p.x + (i & 1), p.y + ((i >> 1) & 1), p.z + (i >> 2)}, flip);
            }
        }
        if (deferred_) for (int i = 0; i < 8; ++i)
            result[i] = exactSample(result[i], {p.x + (i & 1), p.y + ((i >> 1) & 1), p.z + (i >> 2)});
        return result;
    }

    std::size_t bytes() const override {
        return sizeof(*this) + (branches_.capacity() + tiles_.capacity()) * sizeof(Children)
            + uniform_.capacity() * sizeof(std::uint32_t) + relativeTiles_.capacity() * sizeof(RelativeTile)
            + (packedTiles_ ? packedTiles_->bytes() : 0);
    }
    std::size_t relativeTileCount() const override { return relativeTiles_.size(); }
    std::size_t hash() const {
        if (!deferred_) return static_cast<std::size_t>(hash_);
        const std::hash<double> coordinateHash;
        return static_cast<std::size_t>(hash_ + coordinateHash(origin_.x) +
            31 * coordinateHash(origin_.y) + 997 * coordinateHash(origin_.z) + coordinateHash(spacing_));
    }
    bool equals(const HashDag& other) const {
        if (deferred_ != other.deferred_ || (deferred_ && (origin_.x != other.origin_.x || origin_.y != other.origin_.y ||
                                                          origin_.z != other.origin_.z || spacing_ != other.spacing_)))
            return false;
        if (root_ != other.root_ || size_ != other.size_ || branches_ != other.branches_ ||
            tiles_ != other.tiles_ || uniform_ != other.uniform_ || relativeTiles_ != other.relativeTiles_ ||
            cube_ != other.cube_ || bool(packedTiles_) != bool(other.packedTiles_)) return false;
        return !packedTiles_ || (packedTiles_->headers == other.packedTiles_->headers &&
                                 packedTiles_->values == other.packedTiles_->values);
    }

private:
    struct PackedTiles {
        struct Header {
            std::uint16_t offset;
            std::uint8_t finiteMask, negativeMask;
            bool operator==(Header other) const {
                return offset == other.offset && finiteMask == other.finiteMask && negativeMask == other.negativeMask;
            }
        };
        std::vector<Header> headers;
        std::vector<std::uint32_t> values;
        std::size_t bytes() const {
            return sizeof(*this) + headers.capacity() * sizeof(Header) + values.capacity() * sizeof(std::uint32_t);
        }
    };

    void packTiles() {
        auto packed = std::make_unique<PackedTiles>();
        packed->headers.reserve(tiles_.size());
        packed->values.reserve(tiles_.size() * 8);
        const auto infinity = std::numeric_limits<float>::infinity();
        const auto positiveBits = floatBits(infinity), negativeBits = floatBits(-infinity);
        for (const auto& tile : tiles_) {
            if (packed->values.size() > std::numeric_limits<std::uint16_t>::max()) return;
            PackedTiles::Header header{std::uint16_t(packed->values.size()), 0, 0};
            for (int i = 0; i < 8; ++i) {
                if (tile[i] == negativeBits) header.negativeMask |= std::uint8_t(1u << i);
                else if (tile[i] != positiveBits) {
                    header.finiteMask |= std::uint8_t(1u << i);
                    packed->values.push_back(tile[i]);
                }
            }
            packed->headers.push_back(header);
        }
        packed->values.shrink_to_fit();
        if (packed->bytes() >= tiles_.size() * sizeof(Children)) return;
        packedTiles_ = std::move(packed);
        std::vector<Children>().swap(tiles_);
    }

    static float deferredSign(unsigned negativeMask, int i) {
        const auto infinity = std::numeric_limits<float>::infinity();
        return negativeMask & (1u << i) ? -infinity : infinity;
    }

    float exactSample(float value, Key p) const {
        return deferred_ && std::isinf(value)?deferred_->sdf(origin_+asVec(p)*spacing_,spacing_):value;
    }

    static bool identical(const Children& words) {
        return std::all_of(words.begin() + 1, words.end(), [&](auto word) { return word == words[0]; });
    }
    static float fromBits(std::uint32_t bits) {
        float value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }
    static int octant(int bit, Key p) {
        return ((p.x & bit) != 0) | (((p.y & bit) != 0) << 1) | (((p.z & bit) != 0) << 2);
    }
    static NodeId type(NodeId node) { return node & tags; }
    static bool relativeSamples(Children& words, int& bias) {
        constexpr int minimum = -biasLimit, maximum = 2 * biasLimit;
        const auto infinity = std::numeric_limits<float>::infinity();
        Children residuals;
        int low = maximum + 1, high = minimum - 1;
        for (std::size_t i = 0; i < words.size(); ++i) {
            const float value = fromBits(words[i]);
            if (value == infinity) residuals[i] = positiveDeferred;
            else if (value == -infinity) residuals[i] = negativeDeferred;
            else {
                if (!(value >= minimum * scomDistanceStep && value <= maximum * scomDistanceStep)) return false;
                const int code = int(value / scomDistanceStep);
                if (value != code * scomDistanceStep) return false;
                residuals[i] = NodeId(code - minimum) + 256;
                low = std::min(low, code);
                high = std::max(high, code);
            }
        }
        if (low >= biasLimit || high - low >= positiveDeferred) return false;
        for (auto& symbol : residuals) if (symbol >= 256) symbol -= NodeId(low - minimum) + 256;
        words = residuals;
        bias = low;
        return true;
    }
    float tileSample(NodeId node, unsigned corner) const {
        if (type(node) == relativeTag) {
            const auto symbol = relativeTiles_[node & relativeIndexBits][corner];
            if (symbol >= positiveDeferred) return deferredSign(symbol == negativeDeferred ? 1u : 0u, 0);
            const int bias = int((node & dag::cubeIndexBits) >> relativeIndexWidth) - biasLimit;
            return (bias + symbol) * scomDistanceStep;
        }
        const auto index = node & (cube_ ? dag::cubeIndexBits : dag::indexBits);
        if (!packedTiles_) return fromBits(tiles_[index][corner]);
        const auto tile = packedTiles_->headers[index];
        const unsigned bitMask = 1u << corner;
        if (!(tile.finiteMask & bitMask)) return deferredSign(tile.negativeMask, corner);
        return fromBits(packedTiles_->values[std::size_t(tile.offset) + tileBitCounts[tile.finiteMask & (bitMask - 1)]]);
    }
    float cubeSample(NodeId node, int bit, Key p, unsigned orientation) const {
        for (;;) {
            if (type(node) == uniformTag) return fromBits(uniform_[node & dag::indexBits]);
            orientation = dag::cube.compose[dag::transform(node)][orientation];
            const auto& order = dag::cube.octant[orientation];
            if (type(node)) return tileSample(node, order[octant(1, p)]);
            node = branches_[node & dag::cubeIndexBits][order[octant(bit, p)]];
            bit /= 2;
        }
    }
    std::array<float, 8> cubeCorners(Key p) const {
        const int differing = (p.x ^ (p.x + 1)) | (p.y ^ (p.y + 1)) | (p.z ^ (p.z + 1));
        NodeId node = root_;
        unsigned orientation = 0;
        int bit = size_ / 2;
        for (; bit > differing && !type(node); bit /= 2) {
            orientation = dag::cube.compose[dag::transform(node)][orientation];
            node = branches_[node & dag::cubeIndexBits][dag::cube.octant[orientation][octant(bit, p)]];
        }
        std::array<float, 8> result;
        if (type(node) == uniformTag) result.fill(fromBits(uniform_[node & dag::indexBits]));
        else if (type(node)) {
            const auto& order = dag::cube.octant[dag::cube.compose[dag::transform(node)][orientation]];
            for (unsigned i = 0; i < 8; ++i) result[i] = tileSample(node, order[i]);
        } else {
            for (int i = 0; i < 8; ++i)
                result[i] = cubeSample(node, bit, {p.x + (i & 1), p.y + ((i >> 1) & 1), p.z + (i >> 2)}, orientation);
        }
        if (deferred_) for (int i = 0; i < 8; ++i)
            result[i] = exactSample(result[i], {p.x + (i & 1), p.y + ((i >> 1) & 1), p.z + (i >> 2)});
        return result;
    }
    float sample(NodeId node, int bit, Key p, unsigned flip = 0) const {
        if (cube_) return cubeSample(node, bit, p, 0);
        for (; !(node & tags); bit /= 2) {
            flip ^= dag::mirror(node);
            node = branches_[node & dag::indexBits][octant(bit, p) ^ flip];
        }
        if (node & uniformTag) return fromBits(uniform_[node & dag::indexBits]);
        const unsigned corner = octant(1, p) ^ flip ^ dag::mirror(node);
        return tileSample(node, corner);
    }

    static constexpr NodeId uniformTag = NodeId(1) << 31;
    static constexpr NodeId tileTag = NodeId(1) << 30;
    static constexpr NodeId tags = uniformTag | tileTag;
    static constexpr NodeId relativeTag = tags;
    static constexpr unsigned relativeIndexWidth = 13;
    static constexpr NodeId relativeIndexBits = (NodeId(1) << relativeIndexWidth) - 1;
    static constexpr int biasLimit = 1 << (dag::transformShift - relativeIndexWidth - 1);
    static constexpr int positiveDeferred = 254, negativeDeferred = 255;
    using RelativeTile = std::array<std::uint8_t, 8>;
    std::vector<Children> branches_, tiles_;
    std::vector<RelativeTile> relativeTiles_;
    std::vector<std::uint32_t> uniform_;
    std::unique_ptr<PackedTiles> packedTiles_;
    const Planet* deferred_;
    Vec origin_;
    double spacing_;
    std::uint64_t hash_{0xcbf29ce484222325ULL};
    NodeId root_{};
    int size_{1};
    bool cube_;
};

using ChunkGrid = openvdb::Grid<openvdb::tree::Tree4<float, 3, 2, 2>::Type>;

class Vdb final : public Storage {
public:
    Vdb(int count, const std::vector<float>& values, double spacing, Vec origin)
        : grid_(ChunkGrid::create(background)) {
        auto transform = openvdb::math::Transform::createLinearTransform(spacing);
        transform->postTranslate(openvdb::Vec3d(origin.x, origin.y, origin.z));
        grid_->setTransform(transform);
        {
            auto access = grid_->getAccessor();
            for (int z = 0; z < count; ++z) for (int y = 0; y < count; ++y) {
                for (int x = 0; x < count; ++x) {
                    const float value = values[linear(count, x, y, z)];
                    if (value == background) continue;
                    if (value == -background) access.setValueOff(openvdb::Coord(x, y, z), value);
                    else access.setValue(openvdb::Coord(x, y, z), value);
                }
            }
        }
        grid_->tree().prune();
        access_ = std::make_unique<ChunkGrid::ConstAccessor>(grid_->getConstAccessor());
    }
    float get(int x, int y, int z) const override { return access_->getValue(openvdb::Coord(x, y, z)); }
    std::array<float, 8> corners(Key p) const override {
        using Leaf = ChunkGrid::TreeType::LeafNodeType;
        if (p.x % Leaf::DIM != Leaf::DIM - 1 && p.y % Leaf::DIM != Leaf::DIM - 1 && p.z % Leaf::DIM != Leaf::DIM - 1) {
            if (const auto* leaf = access_->probeConstLeaf(openvdb::Coord(p.x, p.y, p.z))) {
                std::array<float, 8> result;
                const auto first = Leaf::coordToOffset(openvdb::Coord(p.x, p.y, p.z));
                for (int i = 0; i < 8; ++i) {
                    result[i] = leaf->getValue(first + (i & 1) * Leaf::DIM * Leaf::DIM +
                                               ((i >> 1) & 1) * Leaf::DIM + (i >> 2));
                }
                return result;
            }
        }
        return Storage::corners(p);
    }
    std::size_t bytes() const override { return sizeof(*this) + sizeof(*access_) + grid_->memUsage(); }
private:
    ChunkGrid::Ptr grid_;
    std::unique_ptr<ChunkGrid::ConstAccessor> access_;
};

}  // namespace

std::size_t dagFieldHash(const Storage& field) {
    if (const auto* value = dynamic_cast<const Constant*>(&field)) return floatBits(value->value());
    return dynamic_cast<const HashDag&>(field).hash();
}

bool sameDagField(const Storage& a, const Storage& b) {
    if (&a == &b) return true;
    if (const auto* value = dynamic_cast<const Constant*>(&a)) {
        const auto* other = dynamic_cast<const Constant*>(&b);
        return other && floatBits(value->value()) == floatBits(other->value());
    }
    const auto* other = dynamic_cast<const HashDag*>(&b);
    return other && dynamic_cast<const HashDag&>(a).equals(*other);
}

bool isSampledDagField(const Storage& field) { return dynamic_cast<const HashDag*>(&field) != nullptr; }

std::unique_ptr<Storage> makeStorage(Method method, int count, const std::vector<float>& values,
                                     bool morton, double spacing, Vec origin, const Planet* deferred, DagEncoding encoding) {
    if (!deferred && !values.empty() && std::all_of(values.begin(), values.end(), [&](float v) { return v == values.front(); }))
        return std::make_unique<Constant>(values.front());
    switch (method) {
        case Method::Mesh: return std::make_unique<Dense>(count, values, false);
        case Method::Grid: return std::make_unique<Dense>(count, values, morton);
        case Method::Dag: return std::make_unique<HashDag>(count, values, deferred, origin, spacing, encoding);
        case Method::Vdb: {
            static const bool initialized = [] { openvdb::initialize(); return true; }();
            (void)initialized;
            return std::make_unique<Vdb>(count, values, spacing, origin);
        }
    }
    throw std::invalid_argument("Unknown terrain storage");
}

}  // namespace voxel
