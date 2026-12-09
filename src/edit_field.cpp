#include "terrain.hpp"

#include <limits>

namespace voxel {

namespace {

double segmentDistance(Vec p, Vec a, Vec b) {
    const Vec ab = b - a;
    const double lengthSquared = dot(ab, ab);
    if (lengthSquared <= 0) return length(p - a);
    const double t = std::clamp(dot(p - a, ab) / lengthSquared, 0.0, 1.0);
    return length(p - (a + ab * t));
}

// Hard CSG keeps the brush terms 1-Lipschitz, so the gradient bound that
// certifyUniform and mayContainSurface assume still holds on the union.
double combine(const EditBrush& brush, Vec p, double value) {
    const double distance = brush.distance(p);
    return brush.op == EditOp::Carve ? std::max(value, -distance) : std::min(value, distance);
}

constexpr std::size_t noCell = std::numeric_limits<std::size_t>::max();
constexpr std::size_t maxGridCells = std::size_t(1) << 20;
constexpr std::size_t maxCellsPerBrush = 4096;

}  // namespace

EditBrush EditBrush::sphere(Vec center, double radius, EditOp op) {
    EditBrush brush;
    brush.op = op;
    brush.a = brush.b = center;
    brush.radius = radius;
    return brush;
}

EditBrush EditBrush::capsule(Vec a, Vec b, double radius, EditOp op) {
    EditBrush brush;
    brush.op = op;
    brush.a = a;
    brush.b = b;
    brush.radius = radius;
    return brush;
}

Box EditBrush::bounds() const {
    const Vec grow = splat(radius);
    return {min(a, b) - grow, max(a, b) + grow};
}

double EditBrush::distance(Vec p) const { return segmentDistance(p, a, b) - radius; }

EditField::EditField(std::vector<EditBrush> brushes) : brushes_(std::move(brushes)) {
    if (brushes_.empty()) {
        bounds_ = {{0, 0, 0}, {0, 0, 0}};
        cell_ = 1;
        offsets_.assign(2, 0);
        return;
    }
    bounds_ = brushes_.front().bounds();
    for (const auto& brush : brushes_) {
        const Box box = brush.bounds();
        bounds_.lo = min(bounds_.lo, box.lo);
        bounds_.hi = max(bounds_.hi, box.hi);
        extent_ = std::max(extent_, brush.extent());
    }
    // A brush touches at most 27 cells when one cell covers its whole extent,
    // so every sample only tests the handful of brushes near it. Extremely
    // wide brushes fall into wide_ instead of inflating the grid.
    cell_ = std::max(extent_, 16.0);
    for (;;) {
        std::size_t cells = 1;
        for (int axis = 0; axis < 3; ++axis) {
            size_[axis] = std::max(1, int(std::ceil((bounds_.hi[axis] - bounds_.lo[axis]) / cell_)));
            cells *= std::size_t(size_[axis]);
        }
        if (cells <= maxGridCells) break;
        cell_ *= 2;
    }
    origin_ = bounds_.lo;
    const std::size_t cells = std::size_t(size_[0]) * size_[1] * size_[2];
    std::vector<std::vector<std::uint32_t>> buckets(cells);
    for (std::uint32_t index = 0; index < std::uint32_t(brushes_.size()); ++index) {
        const Box box = brushes_[index].bounds();
        int lo[3], hi[3];
        for (int axis = 0; axis < 3; ++axis) {
            lo[axis] = std::clamp(int(std::floor((box.lo[axis] - origin_[axis]) / cell_)), 0, size_[axis] - 1);
            hi[axis] = std::clamp(int(std::floor((box.hi[axis] - origin_[axis]) / cell_)), 0, size_[axis] - 1);
        }
        const std::size_t span = std::size_t(hi[0] - lo[0] + 1) * std::size_t(hi[1] - lo[1] + 1)
                               * std::size_t(hi[2] - lo[2] + 1);
        if (span > maxCellsPerBrush) {
            wide_.push_back(index);
            continue;
        }
        for (int z = lo[2]; z <= hi[2]; ++z) for (int y = lo[1]; y <= hi[1]; ++y) for (int x = lo[0]; x <= hi[0]; ++x)
            buckets[(std::size_t(z) * std::size_t(size_[1]) + std::size_t(y)) * std::size_t(size_[0]) + std::size_t(x)]
                .push_back(index);
    }
    offsets_.assign(cells + 1, 0);
    for (std::size_t cell = 0; cell < cells; ++cell) offsets_[cell + 1] = offsets_[cell] + std::uint32_t(buckets[cell].size());
    indices_.reserve(offsets_.back());
    for (const auto& bucket : buckets) indices_.insert(indices_.end(), bucket.begin(), bucket.end());
}

std::size_t EditField::cellOf(Vec p) const {
    // Clamping instead of rejecting points outside the grid keeps this branch
    // free and still exact: a brush that cannot reach p leaves the value alone.
    const int x = std::clamp(int(std::floor((p.x - origin_.x) / cell_)), 0, size_[0] - 1);
    const int y = std::clamp(int(std::floor((p.y - origin_.y) / cell_)), 0, size_[1] - 1);
    const int z = std::clamp(int(std::floor((p.z - origin_.z) / cell_)), 0, size_[2] - 1);
    return (std::size_t(z) * std::size_t(size_[1]) + std::size_t(y)) * std::size_t(size_[0]) + std::size_t(x);
}

bool EditField::touches(const Box& box) const {
    return brushes_.size() && box.lo.x <= bounds_.hi.x && box.hi.x >= bounds_.lo.x &&
           box.lo.y <= bounds_.hi.y && box.hi.y >= bounds_.lo.y &&
           box.lo.z <= bounds_.hi.z && box.hi.z >= bounds_.lo.z;
}

float EditField::apply(Vec p, float base) const {
    if (brushes_.empty()) return base;
    double value = base;
    for (const std::uint32_t index : wide_) value = combine(brushes_[index], p, value);
    const std::size_t cell = cellOf(p);
    if (cell == noCell) return float(value);
    for (std::uint32_t i = offsets_[cell]; i < offsets_[cell + 1]; ++i) value = combine(brushes_[indices_[i]], p, value);
    return float(value);
}

void Planet::applyBrush(const EditBrush& brush) {
    std::vector<EditBrush> brushes;
    if (const auto* field = edits()) brushes = field->brushes();
    brushes.push_back(brush);
    commitEdit(std::move(brushes));
    // The volume rasterises the published field, so it already contains the new
    // brush. Chunk builds read it back instead of re-evaluating the CSG.
    if (volume_) volume_->beginEdit(brush.bounds(), *this);
}

void Planet::commitEdit(std::vector<EditBrush> brushes) {
    auto snapshot = std::make_shared<const EditField>(std::move(brushes));
    // Drop the redo tail from the undo history, but keep the snapshots alive:
    // a worker build may still be sampling one of them.
    for (std::size_t i = editCursor_; i < editStack_.size(); ++i) editRetired_.push_back(editStack_[i]);
    editStack_.resize(editCursor_);
    editStack_.push_back(std::move(snapshot));
    editCursor_ = editStack_.size();
    publishEditStack();
}

bool Planet::undoEdit() {
    if (editCursor_ <= 1) return false;
    --editCursor_;
    // Undo restores the shared page pointers taken before the brush; nothing is
    // re-rasterised, so an undo costs one map copy.
    if (volume_) volume_->undo();
    publishEditStack();
    return true;
}

bool Planet::redoEdit() {
    if (editCursor_ >= editStack_.size()) return false;
    ++editCursor_;
    if (volume_) volume_->redo();
    publishEditStack();
    return true;
}

void Planet::clearEdits() {
    if (editCursor_ <= 1) return;
    for (std::size_t i = 1; i < editStack_.size(); ++i) editRetired_.push_back(editStack_[i]);
    editStack_.resize(1);
    editCursor_ = 1;
    if (volume_) volume_->clearHistory();
    publishEditStack();
}

void Planet::publishEditStack() {
    edit_.store(editStack_[editCursor_ - 1].get(), std::memory_order_release);
    editGeneration_.fetch_add(1, std::memory_order_acq_rel);
}

}  // namespace voxel