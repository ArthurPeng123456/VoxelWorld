#include "terrain.hpp"

#include <openvdb/openvdb.h>

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <unordered_map>

namespace voxel {

namespace {

// Instrumentation for the tile-granular backend (see TileBrickReport). Bricks are
// built on several threads, hence atomics.
struct TileBrickCounters {
    std::atomic<std::uint64_t> bricks{0}, distinctSum{0}, packedBytes{0};
    std::atomic<std::uint64_t> bucket4{0}, bucket8{0}, bucket16{0}, bucket32{0}, bucketMore{0};
};
TileBrickCounters tileBricks;

}  // namespace

TileBrickReport tileBrickReport() {
    TileBrickReport report;
    report.bricks = std::size_t(tileBricks.bricks.load());
    report.distinctSum = std::size_t(tileBricks.distinctSum.load());
    report.packedBytes = std::size_t(tileBricks.packedBytes.load());
    report.bucket4 = std::size_t(tileBricks.bucket4.load());
    report.bucket8 = std::size_t(tileBricks.bucket8.load());
    report.bucket16 = std::size_t(tileBricks.bucket16.load());
    report.bucket32 = std::size_t(tileBricks.bucket32.load());
    report.bucketMore = std::size_t(tileBricks.bucketMore.load());
    return report;
}

void resetTileBrickReport() {
    tileBricks.bricks = 0;
    tileBricks.distinctSum = 0;
    tileBricks.packedBytes = 0;
    tileBricks.bucket4 = 0;
    tileBricks.bucket8 = 0;
    tileBricks.bucket16 = 0;
    tileBricks.bucket32 = 0;
    tileBricks.bucketMore = 0;
}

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
    float get(int x, int y, int z) const override {
 return values_[index(x, y, z)]; }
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
//   * palette slots instead of a content hash: payloads live in the append-only
//     QuantPalette arena and a brick stores only its slot number. Identity is
//     resolved once, at build time, so neither the chunk nor the query path
//     carries a hash table; reads go straight through the palette View.
//
// Magnitudes are int16 over the band (worst-case error band / 32767, about
// 6e-5 m at the one-metre step) and the sign is forced to survive quantization,
// so no sample ever changes side and Marching Cubes sees the same surface.
// This backend is deliberately lossy in magnitude, like Brick is lossy in the
// far field, so it stays out of the bit-exact self-test loop that covers Dag.
class Quant final : public Storage {
public:
    static constexpr int side = QuantPalette::side;
    static constexpr std::size_t volume = QuantPalette::volume;

    Quant(int count, const std::vector<float>& values, double spacing,
          const std::shared_ptr<QuantPalette>& palette)
        : count_(count), blocks_((count + side - 1) / side),
          band_(std::max(2.0 * spacing, std::sqrt(3.0) * spacing + 0.04)),
          scale_(float(band_ / 32767.0)),
          palette_(palette ? palette : std::make_shared<QuantPalette>()) {
        const std::size_t blockSlots = std::size_t(blocks_) * blocks_ * blocks_;
        // Plan the palette before interning rather than letting it double on the
        // way: this chunk emits one brick reference per block at most, and the
        // palette measures its own miss rate to turn that into new slots. Bricks
        // miss about 70% of the time on the reference scene, so the index is
        // sized once instead of rehashing into a double-resident old and new
        // table.
        palette_->reserveForReferences(blockSlots);
        tags_.assign(blockSlots, tagOutside);
        // First mark every block that owns a sample inside the band.
        for (int z = 0; z < count_; ++z) for (int y = 0; y < count_; ++y) {
            for (int x = 0; x < count_; ++x) {
                if (std::abs(values[linear(count_, x, y, z)]) <= float(band_)) tags_[block(x, y, z)] = pending;
            }
        }
        QuantPalette::Payload payload{};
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
        // Capture the palette table once every slot this chunk owns has been
        // interned. The table is append-only, so it keeps resolving exactly
        // these slots even if later chunks widen it.
        view_ = palette_->view();
    }
    float get(int x, int y, int z) const override {

        const std::uint32_t tag = tags_[block(x, y, z)];
        if (tag < tagData) return (tag == tagOutside ? 1.0f : -1.0f) * float(band_);
        return decode(view_.at(tag - tagData, local(x, y, z)));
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
        // Morton payload: resolve each corner by its interleaved offset. One
        // palette slot load serves all eight reads, so a fieldRay or fieldSweep
        // cell costs the same as it did before the payload left the chunk.
        std::array<std::uint32_t, 8> offsets;
        for (int i = 0; i < 8; ++i) {
            offsets[i] = std::uint32_t(local(p.x + (i & 1), p.y + ((i >> 1) & 1), p.z + (i >> 2)));
        }
        std::array<std::int16_t, 8> values;
        view_.gather(tag - tagData, offsets, values);
        for (int i = 0; i < 8; ++i) result[i] = decode(values[i]);
        return result;
    }
    std::size_t bytes() const override {
        // Payload storage belongs to the shared QuantPalette and is accounted
        // once by World. Tags contain the palette slots, so there is no second
        // block reference table to charge here. A private palette is charged to
        // its sole Quant owner so standalone Storage::bytes() stays
        // representative.
        const std::size_t local = sizeof(*this) + tags_.capacity() * sizeof(std::uint32_t);
        return local + (palette_.use_count() == 1 ? palette_->bytes() : 0);
    }
    double band() const { return band_; }
private:
    static constexpr std::uint32_t tagOutside = 0, tagInside = 1, tagData = 2, pending = ~std::uint32_t(0);

    std::uint32_t intern(const QuantPalette::Payload& payload) {
        return palette_->intern(payload);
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
    std::shared_ptr<QuantPalette> palette_;
    QuantPalette::View view_;
};

// Tile-granular variant of Quant, ported from the 2^3 node interning of the
// reference HashDag (D:\codes\VoxelWorld): the byte-exact 1 KiB brick identity
// that QuantPalette tests almost never hits on a continuous distance field also
// throws away the structure inside a brick. Here the band is cut into 64 tiles
// of 2^3 samples (16 B each) and every tile is interned independently, so the
// plateaus of a brick are shared with the plateaus of every other brick in the
// world (72% of tile references merge, against 29% for whole bricks).
//
// The per-brick table is the second cost centre once tile reuse saturates: a
// 64-entry table of 16-bit chunk-local ids costs 128 B, yet a band brick only
// references ~17 distinct tiles. Each brick therefore picks the narrowest of
// four fixed layouts, selected by two class bits in the chunk tag:
//
//   class 1   up to 4 distinct tiles:  8 B palette + 16 B 2-bit indices =  24 B
//   class 2   up to 8:                16 B palette + 24 B 3-bit indices =  40 B
//   class 3   up to 16:               32 B palette + 32 B 4-bit indices =  64 B
//   class 0   more than 16:                        64 x 16-bit ids       = 128 B
//
// Palette entries are the same 16-bit chunk-local ids as before, so the read
// path is one palette lookup plus one slot lookup, and fixed strides keep every
// table pointer-free and trivially copyable. The chunk tag packs class and table
// index as `tagData | class << 26 | index << 2`, which keeps the four low values
// (outside / inside / data) disjoint from any table index.
//
// Two further encodings still apply:
//
//   * a tile whose eight samples quantise to one value is stored inline in its
//     entry (high bit set, int16 in the low half), so it costs no palette slot;
//   * a brick whose 64 tiles all hold that one value folds into the chunk tag,
//     costing four bytes and no table at all.
//
// Measured on the reference scene (6453 chunks, 0.5 m, 500 invokers): 600,850
// brick tables, 24.0% class 1, 20.8% class 2, 26.2% class 3, 29.1% class 0, i.e.
// a weighted mean of 72.8 B instead of 128 B.
class TileQuant final : public Storage {
public:
    static constexpr int side = QuantPalette::side;
    static constexpr int tileSide = TilePalette::side;
    static constexpr std::size_t tileVolume = TilePalette::volume;
    static constexpr std::size_t tilesPerAxis = std::size_t(side) / tileSide;
    static constexpr std::size_t tilesPerBlock = tilesPerAxis * tilesPerAxis * tilesPerAxis;
    static_assert(tilesPerAxis * tileSide == side, "tile grid must divide the brick");

    TileQuant(int count, const std::vector<float>& values, double spacing,
              const std::shared_ptr<TilePalette>& tiles)
        : count_(count), blocks_((count + side - 1) / side),
          band_(std::max(2.0 * spacing, std::sqrt(3.0) * spacing + 0.04)),
          scale_(float(band_ / 32767.0)),
          tiles_(tiles ? tiles : std::make_shared<TilePalette>()) {
        const std::size_t blockSlots = std::size_t(blocks_) * blocks_ * blocks_;
        // Same planning as Quant, in tile references: one chunk emits at most
        // blocks^3 * 64 references and the palette turns that into new slots with
        // its measured miss rate (about 27% here, i.e. 3x reuse), so the probe
        // table is sized once up front instead of doubling while it interns.
        tiles_->reserveForReferences(blockSlots * tilesPerBlock);
        tags_.assign(blockSlots, tagOutside);
        for (int z = 0; z < count_; ++z) for (int y = 0; y < count_; ++y) {
            for (int x = 0; x < count_; ++x) {
                if (std::abs(values[linear(count_, x, y, z)]) <= float(band_)) tags_[block(x, y, z)] = pending;
            }
        }
        // Local dictionary: entry (uniform inline value or palette slot) -> the
        // 16-bit id this chunk's brick tables store.
        std::unordered_map<std::uint32_t, std::uint16_t> local;
        local.reserve(std::size_t(blocks_) * blocks_ * blocks_ * tilesPerBlock / 2 + 64);
        std::array<std::uint32_t, tilesPerBlock> entries{};
        std::array<std::uint16_t, tilesPerBlock> ids{};
        std::array<std::uint16_t, tilesPerBlock> sorted{};
        for (int bz = 0; bz < blocks_; ++bz) for (int by = 0; by < blocks_; ++by) {
            for (int bx = 0; bx < blocks_; ++bx) {
                const std::size_t index = block(bx * side, by * side, bz * side);
                if (tags_[index] != pending) {
                    tags_[index] = values[linear(count_, bx * side, by * side, bz * side)] > 0 ? tagOutside : tagInside;
                    continue;
                }
                std::int16_t brickValue = 0;
                bool brickUniform = true, any = false, narrow = true;
                for (std::size_t t = 0; t < tilesPerBlock; ++t) {
                    const std::size_t tx = t % tilesPerAxis;
                    const std::size_t ty = (t / tilesPerAxis) % tilesPerAxis;
                    const std::size_t tz = t / (tilesPerAxis * tilesPerAxis);
                    TilePalette::Payload payload{};
                    bool uniform = true, inside = true;
                    std::int16_t value = 0;
                    for (std::size_t c = 0; c < tileVolume; ++c) {
                        const int x = int(bx * side + tx * tileSide + (c & 1));
                        const int y = int(by * side + ty * tileSide + ((c >> 1) & 1));
                        const int z = int(bz * side + tz * tileSide + (c >> 2));
                        // Padding samples beyond the chunk edge carry no value
                        // but still hold their slot in the tile, so they are
                        // zeroed instead of stopping the fill: the samples that
                        // do exist keep their position.
                        if (x >= count_ || y >= count_ || z >= count_) { inside = false; payload[c] = 0; uniform = false; continue; }
                        const std::int16_t q = quantize(values[linear(count_, x, y, z)]);
                        payload[c] = q;
                        if (c == 0) value = q;
                        else if (q != value) uniform = false;
                    }
                    if (!inside) uniform = false;
                    std::uint32_t entry = 0;
                    if (uniform) {
                        ++uniformTiles_;
                        entry = tagUniform | std::uint32_t(std::uint16_t(value));
                        if (any && value != brickValue) brickUniform = false;
                        if (!any) brickValue = value;
                    } else {
                        entry = tiles_->intern(payload);
                        brickUniform = false;
                    }
                    any = true;
                    entries[t] = entry;
                    const auto found = local.find(entry);
                    if (found != local.end()) {
                        ids[t] = found->second;
                    } else if (slots_.size() < narrowLimit) {
                        ids[t] = std::uint16_t(slots_.size());
                        local.emplace(entry, ids[t]);
                        slots_.push_back(entry);
                    } else {
                        // More than 65534 distinct entries in one chunk: this and
                        // every following brick keeps 32-bit entries instead.
                        narrow = false;
                        ids[t] = 0;
                    }
                }
                if (brickUniform) {
                    // Whole brick is one value: fold to the tag, no table at all.
                    ++uniformBricks_;
                    tags_[index] = tagUniform | std::uint32_t(std::uint16_t(brickValue));
                    continue;
                }
                if (!narrow) {
                    ++wideBricks_;
                    tags_[index] = tagWide + std::uint32_t(wideTables_.size());
                    wideTables_.push_back(entries);
                    continue;
                }
                sorted = ids;
                std::sort(sorted.begin(), sorted.end());
                const std::size_t distinct = std::size_t(std::unique(sorted.begin(), sorted.end()) - sorted.begin());
                std::size_t classBits = 1;
                while ((std::size_t(1) << classBits) < distinct && classBits < 16) ++classBits;
                const std::size_t palette = std::min<std::size_t>(distinct, std::size_t(1) << classBits);
                const std::size_t classId = classBits <= 2 ? 1 : classBits == 3 ? 2 : classBits == 4 ? 3 : 0;
                ++brickCount_;
                distinctSum_ += distinct;
                ++bricksByClass[classId];
                const std::size_t tableBytes = classId == 1 ? sizeof(Brick2)
                                              : classId == 2 ? sizeof(Brick3)
                                              : classId == 3 ? sizeof(Brick4)
                                              : sizeof(Brick16);
                tileBricks.bricks.fetch_add(1, std::memory_order_relaxed);
                tileBricks.distinctSum.fetch_add(distinct, std::memory_order_relaxed);
                tileBricks.packedBytes.fetch_add(tableBytes, std::memory_order_relaxed);
                (classId == 1 ? tileBricks.bucket4
                 : classId == 2 ? tileBricks.bucket8
                 : classId == 3 ? tileBricks.bucket16
                 : tileBricks.bucketMore).fetch_add(1, std::memory_order_relaxed);
                if (classBits > 4) {
                    tags_[index] = tagData | (std::uint32_t(tables16_.size()) << tagIndexShift);
                    Brick16 table{};
                    table.ids = ids;
                    tables16_.push_back(table);
                    continue;
                }
                // Palette in sorted order, so the small index is the position in
                // the unique range: a binary search over at most 16 entries.
                const std::uint16_t* unique = sorted.data();
                if (classBits <= 2) {
                    Brick2 table{};
                    for (std::size_t i = 0; i < palette; ++i) table.palette[i] = unique[i];
                    for (std::size_t t = 0; t < tilesPerBlock; ++t)
                        put2(table, t, std::uint8_t(lowerIndex(unique, palette, ids[t])));
                    tags_[index] = tagData | (std::uint32_t(1) << tagClassShift)
                                 | (std::uint32_t(tables2_.size()) << tagIndexShift);
                    tables2_.push_back(table);
                } else if (classBits == 3) {
                    Brick3 table{};
                    for (std::size_t i = 0; i < palette; ++i) table.palette[i] = unique[i];
                    for (std::size_t t = 0; t < tilesPerBlock; ++t)
                        put3(table, t, std::uint8_t(lowerIndex(unique, palette, ids[t])));
                    tags_[index] = tagData | (std::uint32_t(2) << tagClassShift)
                                 | (std::uint32_t(tables3_.size()) << tagIndexShift);
                    tables3_.push_back(table);
                } else {
                    Brick4 table{};
                    for (std::size_t i = 0; i < palette; ++i) table.palette[i] = unique[i];
                    for (std::size_t t = 0; t < tilesPerBlock; ++t)
                        put4(table, t, std::uint8_t(lowerIndex(unique, palette, ids[t])));
                    tags_[index] = tagData | (std::uint32_t(3) << tagClassShift)
                                 | (std::uint32_t(tables4_.size()) << tagIndexShift);
                    tables4_.push_back(table);
                }
            }
        }
        tags_.shrink_to_fit();
        tables2_.shrink_to_fit();
        tables3_.shrink_to_fit();
        tables4_.shrink_to_fit();
        tables16_.shrink_to_fit();
        slots_.shrink_to_fit();
        wideTables_.shrink_to_fit();
        view_ = tiles_->view();
    }
    float get(int x, int y, int z) const override {
        const std::uint32_t tag = tags_[block(x, y, z)];
        if ((tag & tagUniform) != 0) return decode(std::int16_t(tag & 0xffff));
        if (tag < tagData) return (tag == tagOutside ? 1.0f : -1.0f) * float(band_);
        const std::size_t cell = tileOf(x, y, z);
        std::uint32_t entry = 0;
        if ((tag & tagWide) != 0) {
            entry = wideTables_[tag & tagWideMask][cell];
        } else {
            const std::uint32_t index = (tag & tagIndexMask) >> tagIndexShift;
            switch ((tag >> tagClassShift) & 3) {
            case 1: entry = slots_[tables2_[index].palette[get2(tables2_[index], cell)]]; break;
            case 2: entry = slots_[tables3_[index].palette[get3(tables3_[index], cell)]]; break;
            case 3: entry = slots_[tables4_[index].palette[get4(tables4_[index], cell)]]; break;
            default: entry = slots_[tables16_[index].ids[cell]]; break;
            }
        }
        if ((entry & tagUniform) != 0) return decode(std::int16_t(entry & 0xffff));
        return decode(view_.at(entry, tileLocal(x, y, z)));
    }
    std::array<float, 8> corners(Key p) const override {
        // A corner cell straddles up to four tiles and two bricks, so the generic
        // per-corner path is both the simplest and the correct one here.
        return Storage::corners(p);
    }
    std::size_t bytes() const override {
        const std::size_t local = sizeof(*this) + tags_.capacity() * sizeof(std::uint32_t)
                                + tables2_.capacity() * sizeof(Brick2)
                                + tables3_.capacity() * sizeof(Brick3)
                                + tables4_.capacity() * sizeof(Brick4)
                                + tables16_.capacity() * sizeof(Brick16)
                                + wideTables_.capacity() * sizeof(WideTable)
                                + slots_.capacity() * sizeof(std::uint32_t);
        // Shared palettes are accounted once by World; a private one is charged
        // to its sole owner so standalone Storage::bytes() stays representative.
        return local + (tiles_.use_count() == 1 ? tiles_->bytes() : 0);
    }
    double band() const { return band_; }
    std::size_t uniformBrickCount() const { return uniformBricks_; }
    std::size_t uniformTileCount() const { return uniformTiles_; }
    std::size_t localEntryCount() const { return slots_.size(); }
    std::size_t wideBrickCount() const { return wideBricks_; }
    std::size_t brickTableCount() const { return brickCount_; }
    double meanDistinctTiles() const { return brickCount_ ? double(distinctSum_) / double(brickCount_) : 0.0; }
    std::size_t tableBytes() const {
        return tables2_.capacity() * sizeof(Brick2) + tables3_.capacity() * sizeof(Brick3)
             + tables4_.capacity() * sizeof(Brick4) + tables16_.capacity() * sizeof(Brick16);
    }
    const std::array<std::size_t, 4>& bricksPerClass() const { return bricksByClass; }
private:
    struct Brick2 { std::array<std::uint16_t, 4> palette{}; std::array<std::uint8_t, 16> code{}; };
    struct Brick3 { std::array<std::uint16_t, 8> palette{}; std::array<std::uint8_t, 25> code{}; };
    struct Brick4 { std::array<std::uint16_t, 16> palette{}; std::array<std::uint8_t, 32> code{}; };
    struct Brick16 { std::array<std::uint16_t, tilesPerBlock> ids{}; };
    using WideTable = std::array<std::uint32_t, tilesPerBlock>;

    // Tag layout: bit 31 uniform brick (int16 in the low half), bit 30 wide
    // table, bits 26-27 class, bits 2-25 table index, bits 0-1 tagData. The two
    // shifted index bits are what keep table 0 from colliding with tagData.
    static constexpr std::uint32_t tagOutside = 0, tagInside = 1, tagData = 2;
    static constexpr std::uint32_t tagWide = 0x40000000u;
    static constexpr std::uint32_t tagUniform = 0x80000000u;
    static constexpr std::uint32_t tagWideMask = 0x3fffffffu;
    static constexpr int tagClassShift = 26, tagIndexShift = 2;
    static constexpr std::uint32_t tagIndexMask = 0x03fffffcu;   // 24-bit index << 2
    static constexpr std::uint32_t pending = ~std::uint32_t(0);
    static constexpr std::size_t narrowLimit = 0xfffeu;

    static std::size_t lowerIndex(const std::uint16_t* unique, std::size_t count, std::uint16_t value) {
        return std::size_t(std::lower_bound(unique, unique + count, value) - unique);
    }
    static void put2(Brick2& table, std::size_t t, std::uint8_t v) {
        table.code[t >> 2] |= std::uint8_t(v << ((t & 3) * 2));
    }
    static std::uint8_t get2(const Brick2& table, std::size_t t) {
        return std::uint8_t((table.code[t >> 2] >> ((t & 3) * 2)) & 3);
    }
    static void put3(Brick3& table, std::size_t t, std::uint8_t v) {
        const std::size_t bit = t * 3, byte = bit >> 3, shift = bit & 7;
        const std::uint32_t packed = std::uint32_t(v) << shift;
        table.code[byte] |= std::uint8_t(packed & 0xff);
        table.code[byte + 1] |= std::uint8_t((packed >> 8) & 0xff);
    }
    static std::uint8_t get3(const Brick3& table, std::size_t t) {
        const std::size_t bit = t * 3, byte = bit >> 3, shift = bit & 7;
        const std::uint32_t packed = std::uint32_t(table.code[byte])
                                   | (std::uint32_t(table.code[byte + 1]) << 8);
        return std::uint8_t((packed >> shift) & 7);
    }
    static void put4(Brick4& table, std::size_t t, std::uint8_t v) {
        table.code[t >> 1] |= std::uint8_t(t & 1 ? v << 4 : v);
    }
    static std::uint8_t get4(const Brick4& table, std::size_t t) {
        return std::uint8_t((table.code[t >> 1] >> ((t & 1) * 4)) & 0xf);
    }

    std::int16_t quantize(float value) const {
        if (value == 0) return 0;
        const double scaled = std::round(double(value) / band_ * 32767.0);
        if (scaled >= 32767.0) return 32767;
        if (scaled <= -32767.0) return -32767;
        if (scaled == 0) return value > 0 ? 1 : -1;
        return std::int16_t(scaled);
    }
    float decode(std::int16_t value) const { return float(value) * scale_; }
    std::size_t block(int x, int y, int z) const {
        return (std::size_t(z) / side * blocks_ + std::size_t(y) / side) * blocks_ + std::size_t(x) / side;
    }
    // Same tile order at build and read time: z-major, then y, then x.
    static std::size_t tileOf(int x, int y, int z) {
        const std::size_t lx = std::size_t(x) % side, ly = std::size_t(y) % side, lz = std::size_t(z) % side;
        return (lz / tileSide) * (tilesPerAxis * tilesPerAxis) + (ly / tileSide) * tilesPerAxis + lx / tileSide;
    }
    static std::size_t tileLocal(int x, int y, int z) {
        return std::size_t(x % tileSide) | (std::size_t(y % tileSide) << 1) | (std::size_t(z % tileSide) << 2);
    }
    int count_, blocks_;
    double band_;
    float scale_;
    std::vector<std::uint32_t> tags_;
    std::vector<Brick2> tables2_;
    std::vector<Brick3> tables3_;
    std::vector<Brick4> tables4_;
    std::vector<Brick16> tables16_;
    std::vector<WideTable> wideTables_;
    std::vector<std::uint32_t> slots_;
    std::shared_ptr<TilePalette> tiles_;
    TilePalette::View view_;
    std::size_t uniformTiles_{0}, uniformBricks_{0}, wideBricks_{0};
    std::size_t brickCount_{0}, distinctSum_{0};
    std::array<std::size_t, 4> bricksByClass{};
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
    float get(int x, int y, int z) const override {
 return access_->getValue(openvdb::Coord(x, y, z)); }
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
                                     bool morton, double spacing, Vec origin,
                                     const std::shared_ptr<QuantPalette>& palette,
                                     const std::shared_ptr<TilePalette>& tiles) {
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
            if (count > 9) return std::make_unique<Quant>(count, values, spacing, palette);
            return std::make_unique<Dense>(count, values, false);
        }
        // Tile-granular Quant: same band and quantization, but 2^3 payloads are
        // interned individually and single-value tiles/bricks fold away.
        case Method::TileQuant: {
            if (count > 9) return std::make_unique<TileQuant>(count, values, spacing, tiles);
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
