#include "terrain.hpp"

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

// Brick storage: the (cells + 1)^3 sample lattice is cut into 8^3 bricks
// addressed by a 4-byte tag table, the same sparse brick map an SDF renderer
// keeps above its narrow band. A brick that owns any sample inside the band
// stores all 512 of its samples in float; every brick entirely outside the band
// collapses to one sign tag and answers +/-band without payload.
//
// A cell that contains a zero crossing has all eight corners within
// sqrt(3) * spacing of that surface point, so any band at or above
// sqrt(3) * spacing keeps every surface cell bit-exact. The band also covers
// collision.cpp's 0.04 m contact margin, because contact probes read corners
// that far away from the surface. Far samples therefore keep their sign and
// lose only the magnitude, which is all that meshing, ray stepping and contact
// tests consume. Meshes, ray fractions and contacts stay identical to Dense.
class Brick final : public Storage {
public:
    static constexpr int side = 8;
    static constexpr std::size_t volume = std::size_t(side) * side * side;

    Brick(int count, const std::vector<float>& values, double spacing)
        : count_(count), bricks_((count + side - 1) / side),
          band_(std::max(2.0 * spacing, std::sqrt(3.0) * spacing + 0.04)) {
        tags_.assign(std::size_t(bricks_) * bricks_ * bricks_, tagOutside);
        for (int z = 0; z < count_; ++z) for (int y = 0; y < count_; ++y) {
            for (int x = 0; x < count_; ++x) {
                if (std::abs(values[linear(count_, x, y, z)]) <= float(band_)) {
                    tags_[brick(x, y, z)] = pending;
                }
            }
        }
        for (int bz = 0; bz < bricks_; ++bz) for (int by = 0; by < bricks_; ++by) {
            for (int bx = 0; bx < bricks_; ++bx) {
                const std::size_t index = brick(bx * side, by * side, bz * side);
                if (tags_[index] != pending) {
                    tags_[index] = values[linear(count_, bx * side, by * side, bz * side)] > 0 ? tagOutside : tagInside;
                    continue;
                }
                const std::size_t base = data_.size();
                tags_[index] = std::uint32_t(tagData + base / volume);
                data_.resize(base + volume, 0.0f);
                for (int lz = 0; lz < side; ++lz) {
                    const int z = bz * side + lz;
                    if (z >= count_) continue;
                    for (int ly = 0; ly < side; ++ly) {
                        const int y = by * side + ly;
                        if (y >= count_) continue;
                        for (int lx = 0; lx < side; ++lx) {
                            const int x = bx * side + lx;
                            if (x >= count_) continue;
                            data_[base + local(x, y, z)] = values[linear(count_, x, y, z)];
                        }
                    }
                }
            }
        }
        tags_.shrink_to_fit();
        data_.shrink_to_fit();
    }
    float get(int x, int y, int z) const override {
        const std::uint32_t tag = tags_[brick(x, y, z)];
        if (tag < tagData) return (tag == tagOutside ? 1.0f : -1.0f) * float(band_);
        return data_[std::size_t(tag - tagData) * volume + local(x, y, z)];
    }
    std::array<float, 8> corners(Key p) const override {
        const std::uint32_t tag = tags_[brick(p.x, p.y, p.z)];
        std::array<float, 8> result;
        if (tag < tagData) {
            result.fill((tag == tagOutside ? 1.0f : -1.0f) * float(band_));
            return result;
        }
        // One tag read plus one contiguous plane pair per z slice; the extra
        // corner belongs to the next brick whenever any index sits on 7, so the
        // fast path is only valid when all three are strictly inside.
        if ((p.x & (side - 1)) != side - 1 && (p.y & (side - 1)) != side - 1 && (p.z & (side - 1)) != side - 1) {
            const std::size_t base = std::size_t(tag - tagData) * volume + local(p.x, p.y, p.z);
            return {data_[base], data_[base + 1], data_[base + side], data_[base + side + 1],
                    data_[base + side * side], data_[base + side * side + 1],
                    data_[base + side * side + side], data_[base + side * side + side + 1]};
        }
        return Storage::corners(p);
    }
    std::size_t bytes() const override {
        return sizeof(*this) + tags_.capacity() * sizeof(std::uint32_t) + data_.capacity() * sizeof(float);
    }
    double band() const { return band_; }
private:
    static constexpr std::uint32_t tagOutside = 0, tagInside = 1, tagData = 2, pending = ~std::uint32_t(0);
    std::size_t brick(int x, int y, int z) const {
        return (std::size_t(z) / side * bricks_ + std::size_t(y) / side) * bricks_ + std::size_t(x) / side;
    }
    static std::size_t local(int x, int y, int z) {
        return (std::size_t(z % side) * side + y % side) * side + x % side;
    }
    int count_, bricks_;
    double band_;
    std::vector<std::uint32_t> tags_;
    std::vector<float> data_;
};

using NodeId = std::uint32_t;
using Children = std::array<NodeId, 8>;

struct ChildrenHash {
    std::size_t operator()(const Children& children) const {
        std::size_t h = 0xcbf29ce484222325ULL;
        for (NodeId child : children) h = (h ^ child) * 0x100000001b3ULL;
        return h;
    }
};

// Lossless DAG over arbitrary float samples: every leaf keeps its exact value,
// so this backend answers the same samples as the dense grid bit for bit.
class HashDag final : public Storage {
public:
    HashDag(int count, const std::vector<float>& values) {
        while (size_ < count) size_ *= 2;
        std::unordered_map<std::uint32_t, NodeId> leaves;
        std::unordered_map<Children, NodeId, ChildrenHash> branches;
        auto leaf = [&](float value) {
            if (value == 0) value = 0;  // Canonicalize negative zero.
            std::uint32_t bits;
            std::memcpy(&bits, &value, sizeof(bits));
            const auto [it, inserted] = leaves.try_emplace(bits, leafTag | NodeId(values_.size()));
            if (inserted) values_.push_back(value);
            return it->second;
        };
        const NodeId outside = leaf(background);
        auto build = [&](auto& self, int x, int y, int z, int size) -> NodeId {
            if (x >= count || y >= count || z >= count) return outside;
            if (size == 1) return leaf(values[linear(count, x, y, z)]);
            const int half = size / 2;
            Children children{};
            for (int i = 0; i < 8; ++i) {
                children[i] = self(self, x + (i & 1) * half, y + ((i >> 1) & 1) * half,
                                   z + (i >> 2) * half, half);
            }
            if ((children[0] & leafTag) && std::all_of(children.begin() + 1, children.end(),
                    [&](NodeId child) { return child == children[0]; })) return children[0];
            const auto [it, inserted] = branches.try_emplace(children, NodeId(nodes_.size()));
            if (inserted) nodes_.push_back(children);
            return it->second;
        };
        root_ = build(build, 0, 0, 0, size_);
        nodes_.shrink_to_fit();
        values_.shrink_to_fit();
    }
    float get(int x, int y, int z) const override {
        return sample(root_, size_ / 2, {x, y, z});
    }
    std::array<float, 8> corners(Key p) const override {
        const int differing = (p.x ^ (p.x + 1)) | (p.y ^ (p.y + 1)) | (p.z ^ (p.z + 1));
        NodeId node = root_;
        int bit = size_ / 2;
        for (; bit > differing && !(node & leafTag); bit /= 2) node = descend(node, bit, p);
        std::array<float, 8> result;
        if (node & leafTag) {
            result.fill(values_[node & ~leafTag]);
        } else if (bit == 1) {
            for (int i = 0; i < 8; ++i) result[i] = values_[nodes_[node][i] & ~leafTag];
        } else {
            for (int i = 0; i < 8; ++i) {
                result[i] = sample(node, bit, {p.x + (i & 1), p.y + ((i >> 1) & 1), p.z + (i >> 2)});
            }
        }
        return result;
    }
    std::size_t bytes() const override {
        return sizeof(*this) + nodes_.capacity() * sizeof(Children) + values_.capacity() * sizeof(float);
    }
private:
    NodeId descend(NodeId node, int bit, Key p) const {
        const int child = ((p.x & bit) != 0) | (((p.y & bit) != 0) << 1) | (((p.z & bit) != 0) << 2);
        return nodes_[node][child];
    }
    float sample(NodeId node, int bit, Key p) const {
        for (; !(node & leafTag); bit /= 2) node = descend(node, bit, p);
        return values_[node & ~leafTag];
    }
    static constexpr NodeId leafTag = NodeId(1) << 31;
    std::vector<Children> nodes_;
    std::vector<float> values_;
    NodeId root_{};
    int size_{1};
};

// Content-addressed narrow-band storage for signed-distance chunks.
//
// HashDAG's leaf unit (a 4^3 block in two 32-bit words) exists because binary
// occupancy packs 64 voxels into one 64-bit mask. A distance field also needs
// magnitudes, and a 32^3 chunk holds 4096 such leaves: at four bytes of index
// per leaf, the leaf table alone would cost as much as the dense field it is
// meant to replace, and the old backend here measured worse than Dense for
// exactly that reason. Two ideas survive the port, with the block widened to
// the granularity a value-carrying leaf needs:
//
//   * the narrow band and sign tags of the Brick backend: every sample further
//     than the band from the surface keeps only its sign and answers +/-band,
//     which is all meshing, ray stepping and contact tests read; and every cell
//     that carries a zero crossing keeps all eight corners inside the band;
//   * content addressing, as HashDAG does it: payload blocks are interned by
//     their content, so equal blocks share one copy. Inside one chunk the
//     saving is modest; it becomes the dominant saving once Stage 3 shares one
//     pool across every resident chunk.
//
// Magnitudes are int16 over the band (worst-case error band / 32767, about
// 6e-5 m at the one-metre step) and the sign is forced to survive quantization,
// so no sample ever changes side and Marching Cubes sees the same surface.
// This backend is deliberately lossy in magnitude, like Brick is lossy in the
// far field, so it stays out of the bit-exact self-test loop that covers Dag.
class Quant final : public Storage {
public:
    static constexpr int side = 8;
    static constexpr std::size_t volume = std::size_t(side) * side * side;

    Quant(int count, const std::vector<float>& values, double spacing)
        : count_(count), blocks_((count + side - 1) / side),
          band_(std::max(2.0 * spacing, std::sqrt(3.0) * spacing + 0.04)),
          scale_(float(band_ / 32767.0)) {
        const std::size_t blockSlots = std::size_t(blocks_) * blocks_ * blocks_;
        tags_.assign(blockSlots, tagOutside);
        // Pre-reserve the worst-case payload (every block pending) so the
        // insert path never reallocates or copies the int16 pool.
        data_.reserve(blockSlots * volume);
        interned_.reserve(blockSlots);
        // First mark every block that owns a sample inside the band.
        for (int z = 0; z < count_; ++z) for (int y = 0; y < count_; ++y) {
            for (int x = 0; x < count_; ++x) {
                if (std::abs(values[linear(count_, x, y, z)]) <= float(band_)) tags_[block(x, y, z)] = pending;
            }
        }
        std::array<std::int16_t, volume> payload{};
        for (int bz = 0; bz < blocks_; ++bz) for (int by = 0; by < blocks_; ++by) {
            for (int bx = 0; bx < blocks_; ++bx) {
                const std::size_t index = block(bx * side, by * side, bz * side);
                if (tags_[index] != pending) {
                    // No band sample: this block answers one constant.
                    tags_[index] = values[linear(count_, bx * side, by * side, bz * side)] > 0 ? tagOutside : tagInside;
                    continue;
                }
                payload.fill(0);
                for (int lz = 0; lz < side; ++lz) {
                    const int z = bz * side + lz;
                    if (z >= count_) continue;
                    for (int ly = 0; ly < side; ++ly) {
                        const int y = by * side + ly;
                        if (y >= count_) continue;
                        for (int lx = 0; lx < side; ++lx) {
                            const int x = bx * side + lx;
                            if (x >= count_) continue;
                            payload[local(x, y, z)] = quantize(values[linear(count_, x, y, z)]);
                        }
                    }
                }
                tags_[index] = tagData + intern(payload);
            }
        }
        tags_.shrink_to_fit();
        // Reserve above was a worst-case ceiling to avoid mid-build reallocations;
        // shrink back to the actual payload so bytes() reports real resident size.
        data_.shrink_to_fit();
    }
    float get(int x, int y, int z) const override {
        const std::uint32_t tag = tags_[block(x, y, z)];
        if (tag < tagData) return (tag == tagOutside ? 1.0f : -1.0f) * float(band_);
        return decode(data_[std::size_t(tag - tagData) * volume + local(x, y, z)]);
    }
    std::array<float, 8> corners(Key p) const override {
        const std::uint32_t tag = tags_[block(p.x, p.y, p.z)];
        std::array<float, 8> result;
        if (tag < tagData) {
            result.fill((tag == tagOutside ? 1.0f : -1.0f) * float(band_));
            return result;
        }
        // A corner on the block boundary belongs to the next block; fall back
        // to the generic per-corner get() in that case.
        if (((p.x | p.y | p.z) & (side - 1)) == side - 1) return Storage::corners(p);
        // Morton payload: resolve each corner by its interleaved offset.
        const std::size_t base = std::size_t(tag - tagData) * volume;
        for (int i = 0; i < 8; ++i) {
            const int cx = p.x + (i & 1);
            const int cy = p.y + ((i >> 1) & 1);
            const int cz = p.z + (i >> 2);
            result[i] = decode(data_[base + local(cx, cy, cz)]);
        }
        return result;
    }
    std::size_t bytes() const override {
        return sizeof(*this) + tags_.capacity() * sizeof(std::uint32_t) + data_.capacity() * sizeof(std::int16_t);
    }
    double band() const { return band_; }
private:
    static constexpr std::uint32_t tagOutside = 0, tagInside = 1, tagData = 2, pending = ~std::uint32_t(0);

    std::uint32_t intern(const std::array<std::int16_t, volume>& payload) {
        const std::uint64_t hash = hash_block(payload.data());
        auto& bucket = interned_[hash];
        for (std::uint32_t candidate : bucket) {
            if (std::memcmp(&data_[std::size_t(candidate) * volume], payload.data(), volume * sizeof(std::int16_t)) == 0)
                return candidate;
        }
        const auto index = std::uint32_t(data_.size() / volume);
        data_.insert(data_.end(), payload.begin(), payload.end());
        bucket.push_back(index);
        return index;
    }
    std::uint64_t hash_block(const std::int16_t* values) const {
        const auto* bytes = reinterpret_cast<const unsigned char*>(values);
        std::uint64_t hash = 0xcbf29ce484222325ULL;
        for (std::size_t i = 0; i < volume * sizeof(std::int16_t); ++i) hash = (hash ^ bytes[i]) * 0x100000001b3ULL;
        return hash;
    }
    std::int16_t quantize(float value) const {
        if (value == 0) return 0;
        const double scaled = std::round(double(value) / band_ * 32767.0);
        if (scaled >= 32767.0) return 32767;
        if (scaled <= -32767.0) return -32767;
        // A sample one quantization step inside the surface must not read back
        // as air, so a rounded-to-zero magnitude keeps its sign.
        if (scaled == 0) return value > 0 ? 1 : -1;
        return std::int16_t(scaled);
    }
    float decode(std::int16_t value) const { return float(value) * scale_; }
    std::size_t block(int x, int y, int z) const {
        return (std::size_t(z) / side * blocks_ + std::size_t(y) / side) * blocks_ + std::size_t(x) / side;
    }
    // Morton (Z-order) offset inside an 8^3 block: bits interleave as
    // x0 y0 z0 x1 y1 z1 x2 y2 z2. Neighbouring voxels stay close in the
    // payload, which reduces cache misses on sweep and corner queries.
    static std::size_t local(int x, int y, int z) {
        const int lx = x % side, ly = y % side, lz = z % side;
        return std::size_t((lx & 1) | ((ly & 1) << 1) | ((lz & 1) << 2)
                         | ((lx & 2) << 2) | ((ly & 2) << 3) | ((lz & 2) << 4)
                         | ((lx & 4) << 4) | ((ly & 4) << 5) | ((lz & 4) << 6));
    }
    int count_, blocks_;
    double band_;
    float scale_;
    std::vector<std::uint32_t> tags_;
    std::vector<std::int16_t> data_;
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> interned_;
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

std::unique_ptr<Storage> makeStorage(Method method, int count, const std::vector<float>& values,
                                     bool morton, double spacing, Vec origin) {
    if (!values.empty() && std::all_of(values.begin(), values.end(), [&](float v) { return v == values.front(); }))
        return std::make_unique<Constant>(values.front());
    switch (method) {
        case Method::Mesh: return std::make_unique<Dense>(count, values, false);
        case Method::Grid: return std::make_unique<Dense>(count, values, morton);
        // Tiny chunks (cells <= 8) keep the dense layout: one 512-voxel payload
        // block is larger than the whole field they hold.
        case Method::Dag: return std::make_unique<HashDag>(count, values);
        // Tiny chunks (cells <= 8) keep the dense layout: one 512-voxel payload
        // block is larger than the whole field they hold.
        case Method::Quant: {
            if (count > 9) return std::make_unique<Quant>(count, values, spacing);
            return std::make_unique<Dense>(count, values, false);
        }
        case Method::Vdb: {
            static const bool initialized = [] { openvdb::initialize(); return true; }();
            (void)initialized;
            return std::make_unique<Vdb>(count, values, spacing, origin);
        }
        // Tiny chunks (cells <= 8) cannot recover the 8^3 padding, so they keep
        // the dense layout; brick granularity only pays off from 16 cells up.
        case Method::Brick: {
            if (count > 9) return std::make_unique<Brick>(count, values, spacing);
            return std::make_unique<Dense>(count, values, false);
        }
    }
    throw std::invalid_argument("Unknown terrain storage");
}

}  // namespace voxel
