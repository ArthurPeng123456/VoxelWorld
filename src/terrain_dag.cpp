#include "terrain_dag.hpp"

#include <unordered_map>

namespace voxel {

Key TerrainDag::rootKey(int octant) const {
    const int level = gridRootLevel(densityShift_), step = 1 << level;
    return {(octant & 1) ? 0 : -step, (octant & 2) ? 0 : -step,
            (octant & 4) ? 0 : -step, level, densityShift_};
}

Key TerrainDag::childKey(Key parent, int octant) {
    const int level = parent.level - 1, step = 1 << level;
    return {parent.x + (octant & 1) * step, parent.y + ((octant >> 1) & 1) * step,
            parent.z + (octant >> 2) * step, level, parent.densityShift};
}

TerrainDag::TerrainDag(const AdaptiveLayout& layout, const Chunks& live, Chunks& staged,
                       std::size_t& stagedFieldBytes, DagEncoding encoding)
    : densityShift_(layout.densityShift_), cube_(encoding == DagEncoding::Scomdag) {
    struct FieldHash {
        std::size_t operator()(const Storage* field) const { return dagFieldHash(*field); }
    };
    struct FieldEqual {
        bool operator()(const Storage* a, const Storage* b) const { return sameDagField(*a, *b); }
    };
    struct BranchHash {
        std::size_t operator()(const Children& children) const {
            std::size_t hash = 0xcbf29ce484222325ULL;
            for (auto child : children) hash = (hash ^ child) * std::size_t(0x100000001b3ULL);
            return hash;
        }
    };
    std::unordered_map<const Storage*, NodeId, FieldHash, FieldEqual> fieldIds;
    std::unordered_map<Children, NodeId, BranchHash> branchIds;
    fieldIds.reserve(layout.leaves_.size());
    branchIds.reserve((layout.firstChild_.size() - roots_.size()) / roots_.size());
    std::vector<NodeId> packed(layout.firstChild_.size());
    const auto internField = [&](const std::shared_ptr<const Storage>& field) {
        ++fieldReferences_;
        const auto [it, inserted] = fieldIds.try_emplace(field.get(), NodeId(fields_.size()));
        if (inserted) {
            if (fields_.size() > (cube_ ? dag::cubeIndexBits : dag::indexBits))
                throw std::length_error("Too many world DAG fields");
            fields_.push_back(field);
            fieldBytes_ += field->bytes();
            if (cube_) relativeTiles_ += field->relativeTileCount();
        }
        return it->second;
    };

    // Prefer fields reachable from the live snapshot so unchanged chunk
    // aliases always refer to the same canonical field as the new root.
    auto liveIt = live.begin();
    auto stagedIt = staged.begin();
    auto leafIndex = layout.leafIndices_.begin();
    std::vector<std::size_t> stagedIndices;
    stagedIndices.reserve(staged.size());
    for (const auto& [key, level] : layout.leaves_) {
        const auto index = *leafIndex++;
        if (stagedIt != staged.end() && stagedIt->first == key) {
            stagedIndices.push_back(index);
            ++stagedIt;
        } else {
            while (liveIt != live.end() && liveIt->first < key) ++liveIt;
            if (liveIt == live.end() || !(liveIt->first == key)) throw std::logic_error("Incomplete adaptive terrain layout");
            packed[index] = leafTag | internField(liveIt->second->field);
        }
    }
    if (stagedIt != staged.end()) throw std::logic_error("Staged chunk outside adaptive terrain layout");
    const auto liveFieldBytes = fieldBytes_;
    auto stagedIndex = stagedIndices.begin();
    for (auto& [key, chunk] : staged) {
        const NodeId id = internField(chunk->field);
        chunk->field = fields_[id];
        packed[*stagedIndex++] = leafTag | id;
    }

    // The planner allocates each group of children after its parent. Pack
    // the existing topology bottom-up so equal branches share an ID.
    std::vector<std::uint8_t> branchSymmetries;
    std::vector<dag::CubeSymmetries> cubeSymmetries;
    const auto reflectChild = [&](NodeId child, unsigned flip) {
        // A world leaf is an opaque field reference. Its samples use the
        // leaf's world coordinates regardless of which index branch led here.
        if (child & leafTag) return child;
        return dag::reflected(child, flip, branchSymmetries[child & dag::indexBits]);
    };
    const auto transformChild = [&](NodeId child, unsigned inverse) {
        if (child & leafTag) return child;
        return dag::reoriented(child, inverse, cubeSymmetries[child & dag::cubeIndexBits]);
    };
    for (std::size_t index = packed.size(); index-- > 0;) {
        const auto first = layout.firstChild_[index];
        if (!first) continue;
        ++branchReferences_;
        Children children{};
        std::copy_n(packed.begin() + first, children.size(), children.begin());
        if (cube_) {
            const auto canonical = dag::canonicalCube(children, transformChild);
            const auto [it, inserted] = branchIds.try_emplace(canonical.children, NodeId(branches_.size()));
            if (inserted) {
                if (branches_.size() > dag::cubeIndexBits) throw std::length_error("Too many world DAG branches");
                branches_.push_back(canonical.children);
                cubeSymmetries.push_back(canonical.symmetries);
            }
            packed[index] = dag::withTransform(it->second, canonical.orientation);
            continue;
        }
        const auto canonical = encoding == DagEncoding::Ssvdag ? dag::canonicalize(children, reflectChild)
                                                               : dag::Canonical{children, 0, 1};
        const auto [it, inserted] = branchIds.try_emplace(canonical.children, NodeId(branches_.size()));
        if (inserted) {
            if (branches_.size() > dag::indexBits) throw std::length_error("Too many world DAG branches");
            branches_.push_back(canonical.children);
            if (encoding == DagEncoding::Ssvdag) branchSymmetries.push_back(canonical.symmetries);
        }
        packed[index] = dag::withMirror(it->second, canonical.flip);
    }
    std::copy_n(packed.begin(), roots_.size(), roots_.begin());
    stagedFieldBytes = fieldBytes_ - liveFieldBytes;
}

std::size_t TerrainDag::indexBytes() const {
    return sizeof(*this) + branches_.capacity() * sizeof(Children)
        + fields_.capacity() * sizeof(decltype(fields_)::value_type);
}

} // namespace voxel
