#include "terrain.hpp"

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace voxel {

namespace {

constexpr char magic[8] = {'V', 'X', 'V', 'L', '0', '0', '0', '1'};
constexpr std::size_t headerBytes = 64;
constexpr std::size_t slotHeaderBytes = 16;  // key xyz + flags

int floorDiv(int value, int divisor) {
    const int quotient = value / divisor;
    return (value % divisor != 0 && ((value < 0) != (divisor < 0))) ? quotient - 1 : quotient;
}

std::size_t slotBytes() { return slotHeaderBytes + VoxelVolume::cornerCount * sizeof(std::int16_t); }

}  // namespace

VoxelVolume::VoxelVolume(double step, std::string path)
    : step_(step > 0 ? step : 1.0), band_(std::max(2 * (step > 0 ? step : 1.0),
                                                   std::sqrt(3.0) * (step > 0 ? step : 1.0) + 0.04)),
      path_(std::move(path)) {
    history_.push_back(PageMap{});
}

VoxelVolume::~VoxelVolume() = default;

VoxelVolume::Key VoxelVolume::pageOfVoxel(int x, int y, int z) {
    return {floorDiv(x, cells), floorDiv(y, cells), floorDiv(z, cells)};
}

VoxelVolume::Key VoxelVolume::pageOf(Vec p) const {
    return pageOfVoxel(int(std::floor(p.x / step_)), int(std::floor(p.y / step_)), int(std::floor(p.z / step_)));
}

bool VoxelVolume::touches(const Box& box) const {
    if (pages_.empty()) return false;
    const Key lo = pageOf(box.lo), hi = pageOf(box.hi);
    // std::map orders keys lexicographically, so only the first entry at or above
    // lo can also be at or below hi.
    const auto it = pages_.lower_bound(lo);
    return it != pages_.end() && !(hi < it->first);
}

std::int16_t VoxelVolume::quantize(double value) const {
    long long q = (long long)std::llround(std::clamp(value / band_ * 32767.0, -32767.0, 32767.0));
    // Keep the sign of a value that rounds to zero: the sign is the topology.
    if (q == 0 && value != 0) q = value < 0 ? -1 : 1;
    return std::int16_t(q);
}

float VoxelVolume::dequantize(std::int16_t value) const {
    return float(double(value) * band_ / 32767.0);
}

bool VoxelVolume::sample(Vec p, float& value) const {
    const Vec lattice{p.x / step_, p.y / step_, p.z / step_};
    const int base[3]{int(std::floor(lattice.x)), int(std::floor(lattice.y)), int(std::floor(lattice.z))};
    float corner[8];
    for (int i = 0; i < 8; ++i) {
        const int x = base[0] + (i & 1), y = base[1] + ((i >> 1) & 1), z = base[2] + ((i >> 2) & 1);
        const Key key = pageOfVoxel(x, y, z);
        const auto it = pages_.find(key);
        if (it == pages_.end() || !it->second.values) return false;
        const int lx = x - key.x * cells, ly = y - key.y * cells, lz = z - key.z * cells;
        corner[i] = dequantize((*it->second.values)[(std::size_t(lz) * corners + ly) * corners + lx]);
    }
    const double fx = lattice.x - base[0], fy = lattice.y - base[1], fz = lattice.z - base[2];
    const double c00 = corner[0] * (1 - fx) + corner[1] * fx;
    const double c10 = corner[2] * (1 - fx) + corner[3] * fx;
    const double c01 = corner[4] * (1 - fx) + corner[5] * fx;
    const double c11 = corner[6] * (1 - fx) + corner[7] * fx;
    const double c0 = c00 * (1 - fy) + c10 * fy;
    const double c1 = c01 * (1 - fy) + c11 * fy;
    value = float(c0 * (1 - fz) + c1 * fz);
    return true;
}

void VoxelVolume::rasterize(const Box& box, const Planet& planet) {
    // A corner one lattice step outside the brush still changes value, because a
    // voxel corner is a point sample of the analytic field.
    const Box grown = box.expanded(splat(step_ * 1.5));
    const Key lo = pageOf(grown.lo), hi = pageOf(grown.hi);
    for (int pz = lo.z; pz <= hi.z; ++pz) for (int py = lo.y; py <= hi.y; ++py)
        for (int px = lo.x; px <= hi.x; ++px) {
            const Key key{px, py, pz};
            Page& page = pages_[key];
            const bool fresh = !page.values;
            std::shared_ptr<PageValues> values;
            if (fresh) {
                values = std::make_shared<PageValues>(PageValues{});
            } else if (page.values.use_count() > 1) {
                // A snapshot still owns the old storage: copy before writing.
                values = std::make_shared<PageValues>(*page.values);
                ++coWrites_;
            } else {
                values = std::const_pointer_cast<PageValues>(page.values);
            }
            for (int lz = 0; lz < corners; ++lz) for (int ly = 0; ly < corners; ++ly)
                for (int lx = 0; lx < corners; ++lx) {
                    const Vec p{(px * cells + lx) * step_, (py * cells + ly) * step_, (pz * cells + lz) * step_};
                    if (!fresh && !grown.contains(p)) continue;
                    (*values)[(std::size_t(lz) * corners + ly) * corners + lx] = quantize(planet.sdf(p));
                    ++samples_;
                }
            page.values = values;
            page.dirty = true;
        }
}

void VoxelVolume::beginEdit(const Box& box, const Planet& planet) {
    rasterize(box, planet);
    // Snapshots of the whole table are cheap: every page is a shared_ptr, so a
    // new entry only costs one pointer per page.
    history_.resize(cursor_);
    history_.push_back(pages_);
    cursor_ = history_.size();
}

bool VoxelVolume::undo() {
    if (cursor_ <= 1) return false;
    --cursor_;
    pages_ = history_[cursor_ - 1];
    return true;
}

bool VoxelVolume::redo() {
    if (cursor_ >= history_.size()) return false;
    ++cursor_;
    pages_ = history_[cursor_ - 1];
    return true;
}

void VoxelVolume::clearHistory() {
    if (cursor_ <= 1 && history_.size() <= 1) return;
    history_.resize(1);
    cursor_ = 1;
    pages_ = history_.front();
}

void VoxelVolume::flush() {
    if (path_.empty()) return;
    std::fstream file(path_, std::ios::in | std::ios::out | std::ios::binary);
    if (!file) {
        std::ofstream create(path_, std::ios::binary | std::ios::trunc);
        if (!create) throw std::runtime_error("Cannot create voxel volume " + path_);
        create.close();
        file.open(path_, std::ios::in | std::ios::out | std::ios::binary);
        if (!file) throw std::runtime_error("Cannot open voxel volume " + path_);
    }
    // Reuse orphan slots left by undo before growing the file.
    std::vector<bool> used(slotCapacity_, false);
    for (const auto& entry : pages_)
        if (entry.second.slot >= 0 && std::size_t(entry.second.slot) < slotCapacity_)
            used[std::size_t(entry.second.slot)] = true;
    std::size_t nextFree = 0;
    for (auto& entry : pages_) {
        Page& page = entry.second;
        if (page.slot < 0) {
            while (nextFree < used.size() && used[nextFree]) ++nextFree;
            if (nextFree < used.size()) {
                used[nextFree] = true;
                page.slot = std::int32_t(nextFree++);
            } else {
                page.slot = std::int32_t(slotCapacity_++);
                used.push_back(true);
            }
            page.dirty = true;
        }
        if (!page.dirty || !page.values) continue;
        const std::size_t offset = headerBytes + std::size_t(page.slot) * slotBytes();
        file.seekp(std::streamoff(offset), std::ios::beg);
        const std::int32_t head[4]{entry.first.x, entry.first.y, entry.first.z, 1};
        file.write(reinterpret_cast<const char*>(head), sizeof head);
        file.write(reinterpret_cast<const char*>(page.values->data()),
                   std::streamsize(page.values->size() * sizeof(std::int16_t)));
        page.dirty = false;
        ++slotWrites_;
    }
    file.seekp(0, std::ios::beg);
    file.write(magic, sizeof magic);
    file.write(reinterpret_cast<const char*>(&step_), sizeof step_);
    const std::int32_t counts[4]{cells, std::int32_t(corners), std::int32_t(slotCapacity_),
                                 std::int32_t(pages_.size())};
    file.write(reinterpret_cast<const char*>(counts), sizeof counts);
    const char padding[headerBytes - sizeof magic - sizeof(double) - sizeof counts]{};
    file.write(padding, sizeof padding);
    file.flush();
}

void VoxelVolume::load() {
    if (path_.empty()) return;
    std::ifstream file(path_, std::ios::binary);
    if (!file) return;
    char stored[8]{};
    file.read(stored, sizeof stored);
    if (!file || std::string(stored, sizeof stored) != std::string(magic, sizeof magic))
        throw std::runtime_error("Not a voxel volume: " + path_);
    double step = 0;
    file.read(reinterpret_cast<char*>(&step), sizeof step);
    std::int32_t counts[4]{};
    file.read(reinterpret_cast<char*>(counts), sizeof counts);
    if (std::abs(step - step_) > 1e-9) throw std::runtime_error("Voxel volume step mismatch: " + path_);
    if (counts[0] != cells || counts[1] != corners) throw std::runtime_error("Voxel volume page mismatch: " + path_);
    slotCapacity_ = std::size_t(std::max(0, counts[2]));
    pages_.clear();
    std::vector<std::int16_t> buffer(cornerCount);
    for (std::size_t slot = 0; slot < slotCapacity_; ++slot) {
        file.seekg(std::streamoff(headerBytes + slot * slotBytes()), std::ios::beg);
        std::int32_t head[4]{};
        file.read(reinterpret_cast<char*>(head), sizeof head);
        if (!file) break;
        if (head[3] == 0) continue;
        file.read(reinterpret_cast<char*>(buffer.data()), std::streamsize(buffer.size() * sizeof(std::int16_t)));
        if (!file) break;
        auto values = std::make_shared<PageValues>();
        std::copy(buffer.begin(), buffer.end(), values->begin());
        pages_[Key{head[0], head[1], head[2]}] = Page{values, std::int32_t(slot), false};
    }
    history_.clear();
    history_.push_back(pages_);
    cursor_ = 1;
}

std::size_t VoxelVolume::collect() {
    const std::size_t before = slotCapacity_;
    if (path_.empty()) {
        std::size_t next = 0;
        for (auto& entry : pages_) { entry.second.slot = std::int32_t(next++); entry.second.dirty = true; }
        slotCapacity_ = next;
        return 0;
    }
    const std::string temp = path_ + ".compact";
    {
        std::ofstream out(temp, std::ios::binary | std::ios::trunc);
        if (!out) throw std::runtime_error("Cannot write " + temp);
        out.write(magic, sizeof magic);
        out.write(reinterpret_cast<const char*>(&step_), sizeof step_);
        const std::int32_t counts[4]{cells, std::int32_t(corners), std::int32_t(pages_.size()),
                                     std::int32_t(pages_.size())};
        out.write(reinterpret_cast<const char*>(counts), sizeof counts);
        const char padding[headerBytes - sizeof magic - sizeof(double) - sizeof counts]{};
        out.write(padding, sizeof padding);
        std::size_t slot = 0;
        for (auto& entry : pages_) {
            const std::int32_t head[4]{entry.first.x, entry.first.y, entry.first.z, 1};
            out.write(reinterpret_cast<const char*>(head), sizeof head);
            const PageValues zeros{};
            const auto& values = entry.second.values ? *entry.second.values : zeros;
            out.write(reinterpret_cast<const char*>(values.data()),
                      std::streamsize(values.size() * sizeof(std::int16_t)));
            entry.second.slot = std::int32_t(slot++);
            entry.second.dirty = false;
        }
    }
    std::error_code ec;
    std::filesystem::remove(path_, ec);
    std::filesystem::rename(temp, path_, ec);
    if (ec) throw std::runtime_error("Cannot replace " + path_ + ": " + ec.message());
    slotCapacity_ = pages_.size();
    return before > slotCapacity_ ? before - slotCapacity_ : 0;
}

VoxelVolume::Stats VoxelVolume::stats() const {
    Stats result;
    result.pages = pages_.size();
    result.snapshots = history_.size();
    std::set<const PageValues*> resident;
    for (const auto& entry : pages_) if (entry.second.values) resident.insert(entry.second.values.get());
    result.residentBytes = resident.size() * sizeof(PageValues);
    result.fileBytes = headerBytes + slotCapacity_ * slotBytes();
    result.coWrites = coWrites_;
    result.slotWrites = slotWrites_;
    result.samples = samples_;
    return result;
}

float Planet::field(Vec p) const {
    if (volume_) {
        float value = 0;
        if (volume_->sample(p, value)) return value;
    }
    return sdf(p);
}

}  // namespace voxel