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

namespace {

// Instrumentation for the adaptive backend, same shape as the tile counters.
struct AdaptiveCounters {
    std::atomic<std::uint64_t> bricks{0}, uniformBricks{0};
    std::atomic<std::uint64_t> halfStride4{0}, halfStride2{0}, halfExact{0}, splitHalves{0};
    std::atomic<std::uint64_t> plateStride2{0}, plateStride1{0};
    std::atomic<std::uint64_t> roots{0}, nodes{0}, constants{0}, localBytes{0};
};
AdaptiveCounters adaptiveCounters;

}  // namespace

// How far a coarse TileAdaptive leaf may deviate from the samples it replaces, as
// a fraction of the cell spacing. Exposed so a benchmark can sweep precision
// against size without a rebuild; zero makes every leaf store every sample.
double tileAdaptiveToleranceRatio = 0.02;

TileAdaptiveReport tileAdaptiveReport() {
    TileAdaptiveReport report;
    report.bricks = std::size_t(adaptiveCounters.bricks.load());
    report.uniformBricks = std::size_t(adaptiveCounters.uniformBricks.load());
    report.halfStride4 = std::size_t(adaptiveCounters.halfStride4.load());
    report.halfStride2 = std::size_t(adaptiveCounters.halfStride2.load());
    report.halfExact = std::size_t(adaptiveCounters.halfExact.load());
    report.splitHalves = std::size_t(adaptiveCounters.splitHalves.load());
    report.plateStride2 = std::size_t(adaptiveCounters.plateStride2.load());
    report.plateStride1 = std::size_t(adaptiveCounters.plateStride1.load());
    report.roots = std::size_t(adaptiveCounters.roots.load());
    report.nodes = std::size_t(adaptiveCounters.nodes.load());
    report.constants = std::size_t(adaptiveCounters.constants.load());
    report.localBytes = std::size_t(adaptiveCounters.localBytes.load());
    return report;
}

void resetTileAdaptiveReport() {
    adaptiveCounters.bricks = 0;
    adaptiveCounters.uniformBricks = 0;
    adaptiveCounters.halfStride4 = 0;
    adaptiveCounters.halfStride2 = 0;
    adaptiveCounters.halfExact = 0;
    adaptiveCounters.splitHalves = 0;
    adaptiveCounters.plateStride2 = 0;
    adaptiveCounters.plateStride1 = 0;
    adaptiveCounters.roots = 0;
    adaptiveCounters.nodes = 0;
    adaptiveCounters.constants = 0;
    adaptiveCounters.localBytes = 0;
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
// lose only the magnitude, which is all meshing, ray stepping and contact
// tests consume.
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

// Content-addressed narrow-band storage for signed-distance chunks.
//
// Two ideas carry it:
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
// Magnitudes are int16 over the band (worst-case error band / 32767) and the
// sign is forced to survive quantization, so no sample ever changes side and
// Marching Cubes sees the same surface. This backend is deliberately lossy in
// magnitude, like Brick is lossy in the far field.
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
        // palette measures its own miss rate to turn that into new slots.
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
        // palette slot load serves all eight reads.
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
        // once by World. A private palette is charged to its sole Quant owner so
        // standalone Storage::bytes() stays representative.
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

// Tile-granular variant of Quant: the byte-exact 1 KiB brick identity that
// QuantPalette almost never hits on a continuous distance field also throws away
// the structure inside a brick. Here the band is cut into 64 tiles of 2^3
// samples (16 B each) and every tile is interned independently, so the plateaus
// of a brick are shared with the plateaus of every other brick in the world.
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
        // its measured miss rate, so the probe table is sized once up front.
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

using NodeId = std::uint32_t;
using Children = std::array<NodeId, 8>;

namespace {

// Adaptive, non-quantised tile storage.
//
// TileQuant settled the read path: one chunk tag per brick, one table entry per
// tile, one palette payload per distinct tile. What it fixes is the tile itself —
// 2^3 samples, int16 over the band — while a distance field is not uniform in
// either respect. Across a ridge a 2-cell span needs every sample; over a smooth
// flank a whole 4-cell octant is described by its eight corners to within the
// tolerance. TileAdaptive keeps the tag/table/palette machinery and makes the
// tile an adaptive ladder over 8^3 cells:
//
//   half   4 cells per edge, 8 octants per brick
//     stride 4   8 float corners   32 B   smooth: the octant as one trilinear cell
//     stride 2  27 float corners  108 B   gentle curvature: 2-cell steps
//     else      split into eight plates
//   plate  2 cells per edge
//     stride 2   8 float corners   32 B   nearly planar over two cells
//     stride 1  27 float corners  108 B   exact: every sample of the plate
//
// A leaf whose samples are one bit-identical value folds to a constant
// descriptor and owns no payload; a brick whose 64 cells are one constant folds
// into the chunk tag. Everything else is interned in the two world-wide float
// palettes, so a plateau repeats once for the whole world rather than once per
// brick, and the chunk keeps only 3-bit kind plus 29-bit slot per leaf.
//
// Nothing is quantised. A leaf stores IEEE samples, and a coarse leaf is accepted
// only when trilinear interpolation reproduces every existing sample within
// `tolerance` *and* keeps that sample's sign. Sign preservation is what keeps
// Marching Cubes topology intact: a ridge cannot vanish inside a coarse octant
// because every sample in it still answers on its original side. With tolerance
// zero only stride-1 leaves survive, so the backend degrades into an exact - if
// heavier - store; that switch is the line between this backend and Quant's
// fixed-point error.
//
// The brick is 8 cells (9 samples) per edge rather than the 8-sample block of
// Brick/Quant/TileQuant, so cells never straddle two bricks: every cell has its
// eight corners inside one brick, and `corners()` resolves a single leaf.
class TileAdaptive final : public Storage {
public:
    static constexpr int side = 8;  // cells per brick edge

    TileAdaptive(int count, const std::vector<float>& values, double spacing,
                 const std::shared_ptr<AdaptivePalettes>& palettes, const Planet* deferred = nullptr,
                 Vec origin = {})
        : count_(count), cells_(count - 1), blocks_(std::max(1, (count - 1 + side - 1) / side)),
          band_(std::max(2.0 * spacing, std::sqrt(3.0) * spacing + 0.04)),
          tolerance_(spacing * tileAdaptiveToleranceRatio),
          palettes_(palettes ? palettes : std::make_shared<AdaptivePalettes>()),
          deferred_(deferred), origin_(origin), spacing_(spacing) {
        const std::size_t blockSlots = std::size_t(blocks_) * blocks_ * blocks_;
        // A band brick emits at most eight payloads (one per half), so the plan is
        // the same reference count Quant uses, and the palette turns it into slots
        // with its measured miss rate.
        palettes_->cells->reserveForReferences(blockSlots * 8);
        palettes_->plates->reserveForReferences(blockSlots * 8);
        palettes_->halves->reserveForReferences(blockSlots);
        tags_.assign(blockSlots, tagOutside);
        if (values.size() == 1) {
            // Whole-chunk constant. In the adaptive layout a chunk the narrow band
            // deferred is one certified sign (an infinity) rather than a distance,
            // so it must not be collapsed into Constant: the sign is kept and the
            // sample is resolved through the planet on read, exactly as HashDAG
            // resolves its uniform infinity.
            constants_.push_back(values.front());
            tags_.assign(blockSlots, tagUniform);
            cellsView_ = palettes_->cells->view();
            platesView_ = palettes_->plates->view();
            halvesView_ = palettes_->halves->view();
            adaptiveCounters.uniformBricks.fetch_add(blockSlots, std::memory_order_relaxed);
            adaptiveCounters.constants.fetch_add(1, std::memory_order_relaxed);
            adaptiveCounters.localBytes.fetch_add(tags_.capacity() * sizeof(std::uint32_t) + sizeof(float),
                                                  std::memory_order_relaxed);
            return;
        }
        for (int z = 0; z < count_; ++z) for (int y = 0; y < count_; ++y) {
            for (int x = 0; x < count_; ++x) {
                if (std::abs(values[linear(count_, x, y, z)]) <= float(band_)) tags_[brick(x, y, z)] = pending;
            }
        }
        roots_.reserve(blockSlots);
        nodes_.reserve(blockSlots);
        constants_.reserve(64);
        // Identical root arrays are one array: many bricks repeat the same eight
        // leaf descriptors, which is the same content sharing a level higher.
        std::unordered_map<std::uint64_t, std::uint32_t> rootIds;
        rootIds.reserve(blockSlots);
        std::size_t bandBricks = 0, uniform = 0;
        for (int bz = 0; bz < blocks_; ++bz) for (int by = 0; by < blocks_; ++by) {
            for (int bx = 0; bx < blocks_; ++bx) {
                const std::size_t index = brick(bx * side, by * side, bz * side);
                if (tags_[index] != pending) {
                    tags_[index] = values[linear(count_, bx * side, by * side, bz * side)] > 0 ? tagOutside : tagInside;
                    continue;
                }
                ++bandBricks;
                std::array<std::uint32_t, 8> root;
                for (int i = 0; i < 8; ++i) {
                    const int ox = (i & 1) * 4, oy = ((i >> 1) & 1) * 4, oz = (i >> 2) * 4;
                    root[std::size_t(i)] = buildHalf(values, bx * side + ox, by * side + oy, bz * side + oz);
                }
                if (foldable(root)) {
                    ++uniform;
                    tags_[index] = tagUniform | std::uint32_t(constants_.size() - 1);
                    continue;
                }
                std::uint64_t fingerprint = 0xcbf29ce484222325ULL;
                for (const auto desc : root) fingerprint = (fingerprint ^ desc) * 0x100000001b3ULL;
                const auto [entry, inserted] = rootIds.try_emplace(fingerprint, std::uint32_t(roots_.size()));
                if (inserted) roots_.push_back(root);
                tags_[index] = tagRoot | entry->second;
            }
        }
        tags_.shrink_to_fit();
        roots_.shrink_to_fit();
        nodes_.shrink_to_fit();
        constants_.shrink_to_fit();
        // Capture both palettes once this chunk has interned everything it owns:
        // the arenas are append-only, so the views keep resolving these slots.
        cellsView_ = palettes_->cells->view();
        platesView_ = palettes_->plates->view();
        halvesView_ = palettes_->halves->view();
        adaptiveCounters.bricks.fetch_add(bandBricks, std::memory_order_relaxed);
        adaptiveCounters.uniformBricks.fetch_add(uniform, std::memory_order_relaxed);
        adaptiveCounters.roots.fetch_add(roots_.size(), std::memory_order_relaxed);
        adaptiveCounters.nodes.fetch_add(nodes_.size(), std::memory_order_relaxed);
        adaptiveCounters.constants.fetch_add(constants_.size(), std::memory_order_relaxed);
        adaptiveCounters.localBytes.fetch_add(bytes() - (palettes_.use_count() == 1 ? palettes_->bytes() : 0)
                                              - sizeof(*this), std::memory_order_relaxed);
    }

    float get(int x, int y, int z) const override { return resolve(raw(x, y, z), Key{x, y, z}); }

    // The stored value without the deferred fallback: a sample the narrow band
    // deferred reads back as a signed infinity, which is the only thing the
    // field knows about it until someone asks for the distance.
    float cachedSample(int x, int y, int z) const override { return raw(x, y, z); }

    std::array<float, 8> corners(Key p) const override {
        // A cell at the last local coordinate of a brick has its far corners in the
        // neighbouring brick, which may hold no payload at all, so resolving one
        // leaf for all eight corners would read the wrong store. The generic
        // per-corner path (one tag and one descent per sample) is the correct one,
        // exactly as Quant and TileQuant do it.
        return Storage::corners(p);
    }

    std::size_t bytes() const override {
        // Payloads belong to the shared AdaptivePalettes and are accounted once by
        // World; a private one is charged to its sole owner so a standalone
        // Storage::bytes() stays representative.
        const std::size_t local = sizeof(*this) + tags_.capacity() * sizeof(std::uint32_t)
                                + roots_.capacity() * sizeof(std::array<std::uint32_t, 8>)
                                + nodes_.capacity() * sizeof(std::array<std::uint32_t, 8>)
                                + constants_.capacity() * sizeof(float);
        return local + (palettes_.use_count() == 1 ? palettes_->bytes() : 0);
    }
    double band() const { return band_; }

    // Structural identity for the world index. Payload slots are canonical for
    // their content because the AdaptivePalettes are world-wide, so a leaf is
    // identified by its kind and slot; a node recurses into its eight children.
    // Only a deferred chunk is position dependent: its stored infinities resolve
    // through the planet at this chunk's lattice, exactly like HashDAG.
    std::size_t hash() const {
        // A field is immutable once built, so the walk over its bricks runs once.
        if (!hashed_) {
            std::size_t value = 0xcbf29ce484222325ULL;
            const auto mix = [&value](std::uint64_t word) { value = (value ^ word) * std::size_t(0x100000001b3ULL); };
            mix(std::uint64_t(count_));
            mix(valueBits(float(band_)));
            for (const std::uint32_t tag : tags_) {
                mix(tag);
                if (tag & tagUniform) mix(valueBits(constants_[tag & tagIndexMask]));
                else if (tag & tagRoot) for (const auto child : roots_[tag & tagIndexMask]) mixLeaf(child, value);
            }
            cachedHash_ = value;
            hashed_ = true;
        }
        if (!deferred_) return cachedHash_;
        const std::hash<double> coordinateHash;
        return cachedHash_ + coordinateHash(origin_.x) + 31 * coordinateHash(origin_.y) +
            997 * coordinateHash(origin_.z) + coordinateHash(spacing_);
    }

    bool equals(const TileAdaptive& other) const {
        if (this == &other) return true;
        // Slots only name the same payload inside one arena.
        if (palettes_ != other.palettes_) return false;
        if (deferred_ != other.deferred_) return false;
        if (deferred_ && (origin_.x != other.origin_.x || origin_.y != other.origin_.y ||
                          origin_.z != other.origin_.z || spacing_ != other.spacing_)) return false;
        if (count_ != other.count_ || valueBits(float(band_)) != valueBits(float(other.band_)) ||
            tags_.size() != other.tags_.size()) return false;
        for (std::size_t i = 0; i < tags_.size(); ++i) {
            const std::uint32_t a = tags_[i], b = other.tags_[i];
            const bool uniformA = (a & tagUniform) != 0, uniformB = (b & tagUniform) != 0;
            if (uniformA != uniformB) return false;
            if (uniformA) {
                if (valueBits(constants_[a & tagIndexMask]) != valueBits(other.constants_[b & tagIndexMask])) return false;
                continue;
            }
            const bool rootA = (a & tagRoot) != 0, rootB = (b & tagRoot) != 0;
            if (rootA != rootB) return false;
            if (!rootA) { if (a != b) return false; continue; }
            const auto& ra = roots_[a & tagIndexMask];
            const auto& rb = other.roots_[b & tagIndexMask];
            for (std::size_t j = 0; j < 8; ++j) if (!sameLeaf(ra[j], other, rb[j])) return false;
        }
        return true;
    }

private:
    // Descriptor: three kind bits plus a 29-bit index into the payload pool or the
    // node table that the kind names.
    enum Kind : std::uint32_t { kConst = 0, kPlateStride2 = 1, kPlateStride1 = 2,
                                kHalfStride4 = 3, kHalfStride2 = 4, kNode = 5, kHalfExact = 6 };
    static constexpr std::uint32_t kindMask = 7;
    static constexpr int kindShift = 3;
    static constexpr std::uint32_t tagOutside = 0, tagInside = 1, tagRoot = 0x40000000u, tagUniform = 0x80000000u;
    static constexpr std::uint32_t tagIndexMask = 0x3fffffffu;
    static constexpr std::uint32_t pending = ~std::uint32_t(0);

    static std::uint32_t describe(Kind kind, std::uint32_t index) {
        return std::uint32_t(kind) | (index << kindShift);
    }
    // -0 and +0 are the same distance, so they must hash and compare alike.
    static std::uint32_t valueBits(float value) {
        if (value == 0) value = 0;
        std::uint32_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        return bits;
    }
    // One leaf of the ladder, keyed by kind and either its constant value, its
    // palette slot, or (for a split half) its eight children.
    void mixLeaf(std::uint32_t desc, std::size_t& h) const {
        const auto kind = Kind(desc & kindMask);
        h = (h ^ std::uint64_t(kind)) * std::size_t(0x100000001b3ULL);
        if (kind == kConst) h = (h ^ valueBits(constants_[desc >> kindShift])) * std::size_t(0x100000001b3ULL);
        else if (kind == kNode) for (const auto child : nodes_[desc >> kindShift]) mixLeaf(child, h);
        else h = (h ^ std::uint64_t(desc >> kindShift)) * std::size_t(0x100000001b3ULL);
    }
    bool sameLeaf(std::uint32_t desc, const TileAdaptive& other, std::uint32_t theirs) const {
        const auto kind = Kind(desc & kindMask);
        if (kind != Kind(theirs & kindMask)) return false;
        if (kind == kConst) return valueBits(constants_[desc >> kindShift]) ==
                                   valueBits(other.constants_[theirs >> kindShift]);
        if (kind == kNode) {
            const auto& mine = nodes_[desc >> kindShift];
            const auto& rest = other.nodes_[theirs >> kindShift];
            for (std::size_t i = 0; i < 8; ++i) if (!sameLeaf(mine[i], other, rest[i])) return false;
            return true;
        }
        return (desc >> kindShift) == (theirs >> kindShift);
    }
    // Trilinear read of a corner lattice. stride 1 lands on a stored sample.
    static float latticeValue(const float* data, int n, int stride, int x, int y, int z) {
        if (stride == 1) return data[std::size_t(x) + std::size_t(n) * y + std::size_t(n) * n * z];
        int ix = x / stride, iy = y / stride, iz = z / stride;
        int fx = x % stride, fy = y % stride, fz = z % stride;
        if (ix > n - 2) { ix = n - 2; fx = stride; }
        if (iy > n - 2) { iy = n - 2; fy = stride; }
        if (iz > n - 2) { iz = n - 2; fz = stride; }
        const std::size_t plane = std::size_t(n) * n;
        const float* base = data + std::size_t(ix) + std::size_t(n) * iy + plane * iz;
        const float tx = float(fx) / float(stride), ty = float(fy) / float(stride), tz = float(fz) / float(stride);
        const auto lerp = [](float a, float b, float t) { return a + (b - a) * t; };
        const float low = lerp(lerp(base[0], base[1], tx), lerp(base[n], base[n + 1], tx), ty);
        const float high = lerp(lerp(base[plane], base[plane + 1], tx), lerp(base[plane + n], base[plane + n + 1], tx), ty);
        return lerp(low, high, tz);
    }
    // Signed distance as stored, before the deferred samples are resolved.
    float raw(int x, int y, int z) const {
        const std::uint32_t tag = tags_[brick(x, y, z)];
        if (tag & tagUniform) return constants_[tag & tagIndexMask];
        if ((tag & tagRoot) == 0) return (tag == tagInside ? -1.0f : 1.0f) * float(band_);
        const int lx = local(x), ly = local(y), lz = local(z);
        const auto& root = roots_[tag & tagIndexMask];
        const int hx = lx >= 4, hy = ly >= 4, hz = lz >= 4;
        return sampleLeaf(root[std::size_t(hx | (hy << 1) | (hz << 2))],
                          lx - 4 * hx, ly - 4 * hy, lz - 4 * hz);
    }
    // The adaptive layout defers every sample the narrow band could certify by
    // sign alone, so a stored infinity means "beyond the band on this side".
    // Resolving it costs one analytic evaluation, exactly like HashDAG's
    // exactSample; a NaN can only come from interpolating between two such
    // certified samples of opposite sign and is resolved the same way.
    float resolve(float value, Key p) const {
        return deferred_ && !std::isfinite(value) ? deferred_->sdf(origin_ + asVec(p) * spacing_, spacing_) : value;
    }
    float sampleLeaf(std::uint32_t desc, int lx, int ly, int lz) const {
        for (;;) {
            switch (desc & kindMask) {
            case kConst: return constants_[desc >> kindShift];
            case kPlateStride2: return latticeValue(cellsView_.block(desc >> kindShift), 2, 2, lx, ly, lz);
            case kPlateStride1: return latticeValue(platesView_.block(desc >> kindShift), 3, 1, lx, ly, lz);
            case kHalfStride4: return latticeValue(cellsView_.block(desc >> kindShift), 2, 4, lx, ly, lz);
            case kHalfStride2: return latticeValue(platesView_.block(desc >> kindShift), 3, 2, lx, ly, lz);
            case kHalfExact: return latticeValue(halvesView_.block(desc >> kindShift), 5, 1, lx, ly, lz);
            default: {
                const auto& node = nodes_[desc >> kindShift];
                const int hx = lx >= 2, hy = ly >= 2, hz = lz >= 2;
                desc = node[std::size_t(hx | (hy << 1) | (hz << 2))];
                lx -= 2 * hx; ly -= 2 * hy; lz -= 2 * hz;
                break;
            }
            }
        }
    }

    std::uint32_t constant(float value) {
        for (std::size_t i = 0; i < constants_.size(); ++i) {
            std::uint32_t a, b;
            std::memcpy(&a, &constants_[i], sizeof(a));
            std::memcpy(&b, &value, sizeof(b));
            if (a == b) return describe(kConst, std::uint32_t(i));
        }
        constants_.push_back(value);
        return describe(kConst, std::uint32_t(constants_.size() - 1));
    }
    // All eight octants of a brick came out as the same constant leaf.
    bool foldable(const std::array<std::uint32_t, 8>& root) const {
        if ((root[0] & kindMask) != kConst) return false;
        return std::all_of(root.begin() + 1, root.end(), [&](std::uint32_t desc) { return desc == root[0]; });
    }
    float sampleValue(const std::vector<float>& values, int x, int y, int z) const {
        return values[linear(count_, x, y, z)];
    }
    bool withinChunk(int x, int y, int z) const {
        return x <= cells_ && y <= cells_ && z <= cells_;
    }
    // A leaf whose existing samples are all one bit-identical value.
    bool uniformLeaf(const std::vector<float>& values, int cx, int cy, int cz, int extent, float& value) const {
        value = sampleValue(values, cx, cy, cz);
        for (int z = 0; z <= extent; ++z) for (int y = 0; y <= extent; ++y) {
            for (int x = 0; x <= extent; ++x) {
                if (!withinChunk(cx + x, cy + y, cz + z)) continue;
                if (sampleValue(values, cx + x, cy + y, cz + z) != value) return false;
            }
        }
        return true;
    }
    // Corner lattice of a leaf, clamped at the chunk edge: padding samples never
    // get queried, they only need to stay finite so a clamped payload is still
    // one comparable 8- or 27-float value.
    template <int N>
    void gatherLattice(const std::vector<float>& values, int cx, int cy, int cz, int stride,
                       std::array<float, std::size_t(N) * N * N>& out) const {
        for (int z = 0; z < N; ++z) for (int y = 0; y < N; ++y) for (int x = 0; x < N; ++x) {
            out[std::size_t(x) + std::size_t(N) * y + std::size_t(N) * N * z] =
                sampleValue(values, std::min(cx + x * stride, cells_), std::min(cy + y * stride, cells_),
                            std::min(cz + z * stride, cells_));
        }
    }
    // Does this coarse lattice reproduce every sample in the leaf, within
    // tolerance and on the same side of the surface?
    template <int N>
    bool reproduces(const std::vector<float>& values, int cx, int cy, int cz, int extent, int stride,
                    const std::array<float, std::size_t(N) * N * N>& payload) const {
        for (int z = 0; z <= extent; ++z) for (int y = 0; y <= extent; ++y) for (int x = 0; x <= extent; ++x) {
            if (!withinChunk(cx + x, cy + y, cz + z)) continue;
            const float actual = sampleValue(values, cx + x, cy + y, cz + z);
            const float recon = latticeValue(payload.data(), N, stride, x, y, z);
            if (!std::isfinite(actual)) {
                // A deferred sample only knows its side of the surface, so a
                // coarse leaf may reproduce anything that keeps that sign.
                if (std::isfinite(recon) && (recon > 0.0f) != (actual > 0.0f)) return false;
                continue;
            }
            // A leaf whose own corner is deferred cannot vouch for a real sample.
            if (!std::isfinite(recon)) return false;
            if (!(std::abs(recon - actual) <= float(tolerance_))) return false;
            if (actual != 0.0f && (recon > 0.0f) != (actual > 0.0f)) return false;
        }
        return true;
    }

    std::uint32_t buildHalf(const std::vector<float>& values, int cx, int cy, int cz) {
        float value = 0.0f;
        if (uniformLeaf(values, cx, cy, cz, 4, value)) return constant(value);
        std::array<float, 8> coarse;
        gatherLattice<2>(values, cx, cy, cz, 4, coarse);
        if (reproduces<2>(values, cx, cy, cz, 4, 4, coarse)) {
            adaptiveCounters.halfStride4.fetch_add(1, std::memory_order_relaxed);
            return describe(kHalfStride4, palettes_->cells->intern(coarse));
        }
        std::array<float, 27> medium;
        gatherLattice<3>(values, cx, cy, cz, 2, medium);
        if (reproduces<3>(values, cx, cy, cz, 4, 2, medium)) {
            adaptiveCounters.halfStride2.fetch_add(1, std::memory_order_relaxed);
            return describe(kHalfStride2, palettes_->plates->intern(medium));
        }
        std::array<PlateDecision, 8> plates{};
        bool anyCoarse = false;
        for (int i = 0; i < 8; ++i) {
            plates[std::size_t(i)] = decidePlate(values, cx + (i & 1) * 2, cy + ((i >> 1) & 1) * 2,
                                                 cz + (i >> 2) * 2);
            anyCoarse = anyCoarse || plates[std::size_t(i)].kind != kPlateStride1;
        }
        // Nothing coarsened: eight exact plates hold 8 * 27 floats where one 5^3
        // octant payload holds 125, and the node array disappears with them.
        if (!anyCoarse) {
            std::array<float, 125> exact;
            gatherLattice<5>(values, cx, cy, cz, 1, exact);
            adaptiveCounters.halfExact.fetch_add(1, std::memory_order_relaxed);
            return describe(kHalfExact, palettes_->halves->intern(exact));
        }
        std::array<std::uint32_t, 8> children{};
        for (int i = 0; i < 8; ++i) {
            const PlateDecision& plate = plates[std::size_t(i)];
            switch (plate.kind) {
                case kConst:
                    children[std::size_t(i)] = constant(plate.coarse[0]);
                    break;
                case kPlateStride2:
                    adaptiveCounters.plateStride2.fetch_add(1, std::memory_order_relaxed);
                    children[std::size_t(i)] = describe(kPlateStride2, palettes_->cells->intern(plate.coarse));
                    break;
                default:
                    adaptiveCounters.plateStride1.fetch_add(1, std::memory_order_relaxed);
                    children[std::size_t(i)] = describe(kPlateStride1, palettes_->plates->intern(plate.fine));
                    break;
            }
        }
        nodes_.push_back(children);
        adaptiveCounters.splitHalves.fetch_add(1, std::memory_order_relaxed);
        return describe(kNode, std::uint32_t(nodes_.size() - 1));
    }
    // Picks a plate's leaf and gathers its payload without touching any palette:
    // a split half that turns out to be exact everywhere replaces all eight
    // payloads with one, so interning them first would waste the memory the
    // replacement is meant to save.
    struct PlateDecision {
        std::uint32_t kind{kPlateStride1};
        std::array<float, 8> coarse{};
        std::array<float, 27> fine{};
    };
    PlateDecision decidePlate(const std::vector<float>& values, int cx, int cy, int cz) const {
        PlateDecision plate;
        float value = 0.0f;
        if (uniformLeaf(values, cx, cy, cz, 2, value)) {
            plate.kind = kConst;
            plate.coarse[0] = value;
            return plate;
        }
        gatherLattice<2>(values, cx, cy, cz, 2, plate.coarse);
        if (reproduces<2>(values, cx, cy, cz, 2, 2, plate.coarse)) {
            plate.kind = kPlateStride2;
            return plate;
        }
        // Stride 1 stores every sample of the plate, so it always fits.
        gatherLattice<3>(values, cx, cy, cz, 1, plate.fine);
        plate.kind = kPlateStride1;
        return plate;
    }

    // Brick containing a sample. The chunk's top face sample belongs to the last
    // brick, whose extent may be shorter than `side` cells.
    int brickIndex(int coordinate) const { return std::min(coordinate / side, blocks_ - 1); }
    std::size_t brick(int x, int y, int z) const {
        return (std::size_t(brickIndex(z)) * blocks_ + std::size_t(brickIndex(y))) * blocks_
             + std::size_t(brickIndex(x));
    }
    int local(int coordinate) const { return coordinate - brickIndex(coordinate) * side; }

    int count_, cells_, blocks_;
    double band_, tolerance_;
    std::vector<std::uint32_t> tags_;
    std::vector<std::array<std::uint32_t, 8>> roots_, nodes_;
    std::vector<float> constants_;
    std::shared_ptr<AdaptivePalettes> palettes_;
    AdaptiveCellPalette::View cellsView_;
    AdaptivePlatePalette::View platesView_;
    AdaptiveHalfPalette::View halvesView_;
    // Deferred narrow-band samples (adaptive layout only): the planet resolves a
    // stored infinity at the lattice position this chunk's origin/spacing maps.
    const Planet* deferred_;
    Vec origin_;
    double spacing_;
    mutable std::size_t cachedHash_{};
    mutable bool hashed_{};
};

}  // namespace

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

// Only HashDAG fields carry a structural identity to intern on. Everything else
// (a dense or block store, or TileAdaptive with its own palette interning) is
// identified by its address, so the world index never has to guess a layout it
// cannot hash.
std::size_t dagFieldHash(const Storage& field) {
    if (const auto* value = dynamic_cast<const Constant*>(&field)) return floatBits(value->value());
    if (const auto* dag = dynamic_cast<const HashDag*>(&field)) return dag->hash();
    if (const auto* adaptive = dynamic_cast<const TileAdaptive*>(&field)) return adaptive->hash();
    return std::hash<const Storage*>()(&field);
}

bool sameDagField(const Storage& a, const Storage& b) {
    if (&a == &b) return true;
    if (const auto* value = dynamic_cast<const Constant*>(&a)) {
        const auto* other = dynamic_cast<const Constant*>(&b);
        return other && floatBits(value->value()) == floatBits(other->value());
    }
    if (const auto* adaptive = dynamic_cast<const TileAdaptive*>(&a)) {
        const auto* other = dynamic_cast<const TileAdaptive*>(&b);
        return other && adaptive->equals(*other);
    }
    const auto* other = dynamic_cast<const HashDag*>(&b);
    return other && dynamic_cast<const HashDag*>(&a) && dynamic_cast<const HashDag&>(a).equals(*other);
}

bool isSampledDagField(const Storage& field) { return dynamic_cast<const HashDag*>(&field) != nullptr; }

std::unique_ptr<Storage> makeStorage(Method method, int count, const std::vector<float>& values,
                                     bool morton, double spacing, Vec origin, const Planet* deferred, DagEncoding encoding,
                                     const std::shared_ptr<QuantPalette>& palette,
                                     const std::shared_ptr<TilePalette>& tiles,
                                     const std::shared_ptr<AdaptivePalettes>& tilesAdaptive) {
    if (!deferred && !values.empty() && std::all_of(values.begin(), values.end(), [&](float v) { return v == values.front(); }))
        return std::make_unique<Constant>(values.front());
    switch (method) {
        case Method::Mesh: return std::make_unique<Dense>(count, values, false);
        case Method::Grid: return std::make_unique<Dense>(count, values, morton);
        case Method::Dag: return std::make_unique<HashDag>(count, values, deferred, origin, spacing, encoding);
        // Tiny chunks (cells <= 8) keep the dense layout: one 512-voxel payload
        // block is larger than the whole field they hold.
        case Method::Brick: {
            if (count > 9) return std::make_unique<Brick>(count, values, spacing);
            return std::make_unique<Dense>(count, values, false);
        }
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
        // Adaptive float tiles: the same band, tag and palette machinery as
        // TileQuant, but leaf extent and stride follow the local field.
        case Method::TileAdaptive: {
            // A deferred chunk has no dense form (it answers through the planet),
            // and its whole-chunk constant is an infinity, so those two cases go
            // through the adaptive store instead of Dense.
            if (count > 9 || deferred) return std::make_unique<TileAdaptive>(count, values, spacing, tilesAdaptive,
                                                                           deferred, origin);
            return std::make_unique<Dense>(count, values, false);
        }
        case Method::Vdb: {
            static const bool initialized = [] { openvdb::initialize(); return true; }();
            (void)initialized;
            return std::make_unique<Vdb>(count, values, spacing, origin);
        }
    }
    throw std::invalid_argument("Unknown terrain storage");
}

}  // namespace voxel
